// Tests for CurrentBasedActuator: position by run time, end positions and obstacles by current, max_duration,
// change of direction, missing and stale readings.
#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "esphome/components/current_based/valve/current_based_actuator.h"

namespace esphome::current_based::testing {

namespace {

constexpr float MOVING = 0.05f;    // A of a running motor is above this
constexpr float OBSTACLE = 0.30f;  // A above this means blocked
constexpr float RUN = 0.10f;       // current of a running motor
constexpr float BLOCK = 0.50f;     // current of a blocked motor
constexpr float OFF = 0.0f;        // current after the end switch cut the motor

CurrentBasedActuator make() {
  CurrentBasedActuator a;
  a.set_open_duration(10000);
  a.set_close_duration(20000);
  a.set_open_moving_current_threshold(MOVING);
  a.set_close_moving_current_threshold(MOVING);
  a.set_open_obstacle_current_threshold(OBSTACLE);
  a.set_close_obstacle_current_threshold(OBSTACLE);
  a.set_start_sensing_delay(500);
  a.set_obstacle_rollback(0.1f);
  a.set_malfunction_detection(true);
  return a;
}

/// One loop() with both readings taken just now.
Step loop_at(CurrentBasedActuator &a, uint32_t now, float open_current, float close_current) {
  return a.loop(now, Reading{open_current, now}, Reading{close_current, now});
}

/// Runs loop() every 10 ms with fixed readings (value and time); returns the first step with an event, or the last.
Step run_with(CurrentBasedActuator &a, uint32_t &now, uint32_t duration, Reading open, Reading close) {
  Step step{a.motion()};
  const uint32_t end = now + duration;
  while (now != end) {
    now += 10;
    step = a.loop(now, open, close);
    if (step.event != Event::EVENT_NONE)
      break;
  }
  return step;
}

/// Runs loop() every 10 ms from `from` to `to` with fixed currents; returns the first step that stopped the motor
/// (event != NONE), or the last step. `now` is advanced to the time of that step.
Step run(CurrentBasedActuator &a, uint32_t &now, uint32_t duration, float open_current, float close_current) {
  Step step{a.motion()};
  const uint32_t end = now + duration;
  while (now != end) {
    now += 10;
    step = loop_at(a, now, open_current, close_current);
    if (step.event != Event::EVENT_NONE)
      break;
  }
  return step;
}

void end_confirm_time_counts_from_the_reading_with_a_slow_sensor() {
  // Readings every 500 ms: the end is confirmed in the loop 1 s after the first low reading, without a third one.
  auto a = make();
  a.set_end_confirm_time(1000);
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  Step s = run_with(a, now, 1000, Reading{RUN, 1000}, Reading{OFF, 1000});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  // First low reading at 1500, the next one at 2000; nothing new after that.
  s = run_with(a, now, 500, Reading{OFF, 1500}, Reading{OFF, 1500});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = run_with(a, now, 500, Reading{OFF, 2000}, Reading{OFF, 2000});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = run_with(a, now, 1000, Reading{OFF, 2000}, Reading{OFF, 2000});
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  EXPECT_EQ(now, 2500u);
}

/// Drives the closing or opening run of a calibration: `ms` of a running motor, then the end switch cuts it.
Step calibration_run(CurrentBasedActuator &a, uint32_t &now, uint32_t ms) {
  const bool opening = a.motion() == Motion::MOTION_OPEN;
  Step s = run(a, now, ms, opening ? RUN : OFF, opening ? OFF : RUN);
  if (s.event != Event::EVENT_NONE)
    return s;
  return run(a, now, 1000, OFF, OFF);
}

/// Runs a started calibration to its end and starts the return, so target() is the position it returns to.
void finish_calibration(CurrentBasedActuator &a, uint32_t &now) {
  calibration_run(a, now, 10000);
  now += 1000;
  a.calibration_next(now);
  calibration_run(a, now, 10000);
  now += 1000;
  a.calibration_next(now);
  calibration_run(a, now, 20000);
  now += 1000;
  a.calibration_next(now);
}

// A second calibration is judged against the configured run times too, as the loading after a restart is: a time
// taken against the measured one could be stored and then dropped at the next start.

}  // namespace

TEST(CurrentBasedActuatorTest, PositionFollowsRunTime) {
  auto a = make();
  a.set_position(0.0f);
  uint32_t now = 1000;
  Step s = a.move_to(now, 0.5f);
  EXPECT_TRUE(s.from == Motion::MOTION_STOP);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  EXPECT_TRUE(s.publish ==
              Publish::PUBLISH_NONE);  // as the cover: first publish after 1 s, so on_open/on_closed do not repeat
  s = run(a, now, 2500, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_NEAR(a.position(), 0.25, 1e-4);
  s = run(a, now, 5000, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_TARGET_REACHED);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_STATE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_NEAR(a.position(), 0.5, 1e-3);
  // Closing uses close_duration (20 s): 0.5 -> 0.25 takes 5 s.
  a.move_to(now, 0.25f);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  uint32_t start = now;
  s = run(a, now, 10000, OFF, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_TARGET_REACHED);
  EXPECT_NEAR(now - start, 5000, 50);  // two runs of 10 ms steps
  EXPECT_NEAR(a.position(), 0.25, 1e-3);
}

TEST(CurrentBasedActuatorTest, EndPositionByCurrent) {
  auto a = make();
  a.set_position(0.2f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  // Run time alone does not end the run at an end position: 12 s exceed the 8 s still to go.
  Step s = run(a, now, 12000, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  EXPECT_NEAR(a.position(), 0.99, 1e-6);  // not reported as open before the current confirms it
  s = run(a, now, 100, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_STATE);
  EXPECT_NEAR(s.run_ms, 12010, 1);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_EQ(a.position(), 1.0f);
}

TEST(CurrentBasedActuatorTest, EndSwitchCorrectsDrift) {
  // Estimated position 0.5, but the valve was really almost closed: the current decides.
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 0.0f);
  Step s = run(a, now, 1000, OFF, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = run(a, now, 100, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_CLOSED_REACHED);
  EXPECT_EQ(a.position(), 0.0f);
}

TEST(CurrentBasedActuatorTest, CurrentIgnoredDuringStartSensingDelay) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  // Stale idle reading (0 A), inrush above the obstacle threshold and current in the other circuit: all ignored.
  Step s = run(a, now, 500, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = loop_at(a, now, BLOCK, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  s = loop_at(a, now + 10, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
}

TEST(CurrentBasedActuatorTest, ObstacleStopsAndRollsBack) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  Step s = run(a, now, 2000, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = loop_at(a, now += 10, BLOCK, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_BLOCKED);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  float blocked_at = a.position();
  EXPECT_NEAR(blocked_at, 0.701, 1e-3);
  s = a.rollback(now += 300);
  EXPECT_TRUE(s.from == Motion::MOTION_STOP);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  EXPECT_NEAR(a.target(), blocked_at - 0.1, 1e-6);
  s = run(a, now, 5000, OFF, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_TARGET_REACHED);
  EXPECT_NEAR(a.position(), blocked_at - 0.1, 1e-3);
}

TEST(CurrentBasedActuatorTest, ObstacleWhileClosingRollsBackOpen) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 0.0f);
  run(a, now, 1000, OFF, RUN);
  Step s = loop_at(a, now += 10, OFF, BLOCK);
  EXPECT_TRUE(s.event == Event::EVENT_BLOCKED);
  a.rollback(now += 300);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  EXPECT_NEAR(a.target(), a.position() + 0.1, 1e-6);
}

TEST(CurrentBasedActuatorTest, RollbackOnlyWhenIdleAndConfigured) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  Step s = a.rollback(now + 10);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  a.stop(now + 20);
  a.set_obstacle_rollback(0.0f);
  s = a.rollback(now + 30);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_NONE);
}

TEST(CurrentBasedActuatorTest, RollbackOnlyOnce) {
  // Seized valve: blocked in both directions. One rollback, then it stays put.
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 1000, RUN, OFF);
  Step s = loop_at(a, now += 10, BLOCK, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_BLOCKED);
  EXPECT_TRUE(a.can_roll_back());
  a.rollback(now += 300);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  run(a, now, 1000, OFF, RUN);
  s = loop_at(a, now += 10, OFF, BLOCK);
  EXPECT_TRUE(s.event == Event::EVENT_BLOCKED);
  EXPECT_TRUE(!a.can_roll_back());
  s = a.rollback(now += 300);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_NONE);
  // A new command allows a rollback again.
  a.move_to(now, 1.0f);
  EXPECT_TRUE(a.can_roll_back());
}

TEST(CurrentBasedActuatorTest, NoObstacleThresholdMeansNoObstacleDetection) {
  auto a = make();
  a.set_open_obstacle_current_threshold(3.4e38f);
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  Step s = run(a, now, 2000, 100.0f, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
}

TEST(CurrentBasedActuatorTest, MalfunctionWhenCurrentInOtherCircuit) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 1000, RUN, OFF);
  Step s = loop_at(a, now += 10, RUN, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_MALFUNCTION);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(a.position() < 1.0f);  // never treated as an end position

  auto b = make();
  b.set_malfunction_detection(false);
  b.set_position(0.5f);
  now = 0;
  b.move_to(now, 1.0f);
  s = run(b, now, 1000, RUN, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
}

TEST(CurrentBasedActuatorTest, MaxDurationStops) {
  auto a = make();
  a.set_max_duration(15000);
  a.set_position(0.0f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  // No end switch: the current never falls.
  Step s = run(a, now, 20000, RUN, OFF);
  // The run time (10 s) is used up: the end counts as reached, with a warning that the current did not show it.
  EXPECT_TRUE(s.event == Event::EVENT_END_NOT_DETECTED);
  EXPECT_NEAR(now, 15010, 1);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_EQ(a.position(), 1.0f);
  // A controller repeating "open" does not run the motor for max_duration again.
  s = a.move_to(now, 1.0f);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_NONE);
}

TEST(CurrentBasedActuatorTest, MaxDurationBeforeTheRunTimeIsUsedUp) {
  // max_duration shorter than the way still to go (e.g. a slow, stiff valve): plain stop, position stays an estimate.
  auto a = make();
  a.set_max_duration(4000);
  a.set_position(0.0f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  Step s = run(a, now, 6000, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_MAX_DURATION);
  EXPECT_NEAR(a.position(), 0.4, 2e-3);
  a.move_to(now, 1.0f);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
}

TEST(CurrentBasedActuatorTest, MaxDurationCountsFromLastChangeOfDirection) {
  auto a = make();
  a.set_max_duration(3000);
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 2000, RUN, OFF);
  a.move_to(now, 0.0f);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  Step s = run(a, now, 2500, OFF, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = run(a, now, 1000, OFF, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_MAX_DURATION);
}

TEST(CurrentBasedActuatorTest, NanReadingStopsWithoutEndPosition) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  // NaN during the start sensing delay is not judged yet.
  Step s = run(a, now, 500, NAN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = loop_at(a, now += 10, NAN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NO_READING);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_STATE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_NEAR(a.position(), 0.551, 1e-3);  // run-time estimate, not the end position

  // NaN in the other circuit is no malfunction; the run goes on.
  a.move_to(now, 0.0f);
  s = run(a, now, 1000, NAN, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
}

TEST(CurrentBasedActuatorTest, ChangeOfDirection) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 2000, RUN, OFF);
  Step s = a.move_to(now, 0.3f);
  EXPECT_TRUE(s.from == Motion::MOTION_OPEN);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  EXPECT_NEAR(a.position(), 0.7, 1e-3);
  // A new target in the same direction keeps the run going.
  s = a.move_to(now + 10, 0.2f);
  EXPECT_TRUE(s.from == Motion::MOTION_CLOSE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  EXPECT_NEAR(a.target(), 0.2, 1e-6);
}

TEST(CurrentBasedActuatorTest, CommandToCurrentPosition) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  Step s = a.move_to(now, 0.505f);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_NONE);
  // While moving it means "stop here".
  a.move_to(now, 1.0f);
  run(a, now, 1000, RUN, OFF);
  s = a.move_to(now, a.position() + 0.005f);
  EXPECT_TRUE(s.from == Motion::MOTION_OPEN);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_STATE);
}

TEST(CurrentBasedActuatorTest, StopAndToggle) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  // Last motion defaults to OPEN, so toggle from the middle closes (as the cover does).
  a.toggle(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  EXPECT_NEAR(a.target(), 0.0, 1e-6);
  run(a, now, 1000, OFF, RUN);
  Step s = a.toggle(now);
  EXPECT_TRUE(s.from == Motion::MOTION_CLOSE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_STATE);
  a.toggle(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  EXPECT_NEAR(a.target(), 1.0, 1e-6);
  s = a.stop(now + 100);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_STATE);
  // From fully closed, toggle opens.
  a.set_position(0.0f);
  a.toggle(now + 200);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
}

TEST(CurrentBasedActuatorTest, IdleLoopDoesNothing) {
  auto a = make();
  a.set_position(0.3f);
  Step s = loop_at(a, 5000, RUN, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_EQ(a.position(), 0.3f);
}

TEST(CurrentBasedActuatorTest, ProgressPublishedEverySecond) {
  auto a = make();
  a.set_position(0.0f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  int progress = 0;
  for (int i = 0; i < 300; i++) {
    Step s = loop_at(a, now += 10, RUN, OFF);
    if (s.publish == Publish::PUBLISH_PROGRESS)
      progress++;
  }
  EXPECT_EQ(progress, 2);  // after 1.01 s and 2.02 s
}

TEST(CurrentBasedActuatorTest, MillisOverflow) {
  auto a = make();
  a.set_max_duration(15000);
  a.set_position(0.0f);
  uint32_t now = UINT32_MAX - 2000;
  a.move_to(now, 0.5f);
  Step s = run(a, now, 6000, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_TARGET_REACHED);
  EXPECT_NEAR(a.position(), 0.5, 1e-3);
}

TEST(CurrentBasedActuatorTest, RestoredPositionIsClamped) {
  auto a = make();
  a.set_position(1.5f);
  EXPECT_EQ(a.position(), 1.0f);
  a.set_position(-0.5f);
  EXPECT_EQ(a.position(), 0.0f);
}

TEST(CurrentBasedActuatorTest, UnconfirmedEndPositionDrivesIntoEndSwitch) {
  // Restored as closed, but the valve may be elsewhere: "close" drives until the current confirms it.
  auto a = make();
  a.set_position(0.0f);
  uint32_t now = 0;
  a.move_to(now, -3.0f);  // clamped to closed
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  Step s = run(a, now, 3000, OFF, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_CLOSED_REACHED);
  // Confirmed now: repeating the command does not start the motor again.
  s = a.move_to(now, 0.0f);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_TRUE(s.publish == Publish::PUBLISH_NONE);
  // After any other run the end position needs confirming again.
  a.move_to(now, 0.004f);  // within tolerance of an intermediate target: no run
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  a.move_to(now, 0.5f);
  run(a, now, 100, RUN, OFF);
  a.stop(now);
  a.set_position(1.0f);  // e.g. restored after a reboot
  a.move_to(now, 1.0f);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
}

TEST(CurrentBasedActuatorTest, CommandToEndWhileEstimateIsThereKeepsRunning) {
  // Opening, estimate clamped at 1.0, end switch not reached yet: "open" again must not stop the motor.
  auto a = make();
  a.set_position(0.9f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 3000, RUN, OFF);
  EXPECT_NEAR(a.position(), 0.99, 1e-6);
  a.move_to(now, 1.0f);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  // "close" while opening near the open end reverses.
  Step s = a.move_to(now, 0.0f);
  EXPECT_TRUE(s.from == Motion::MOTION_OPEN);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
}

TEST(CurrentBasedActuatorTest, StaleReadingFromBeforeTheRunIsNoEndPosition) {
  // A slow sensor: its last reading (0 A, idle) is from before the run. The cover would take it as the end position
  // as soon as start_sensing_delay is over.
  auto a = make();
  a.set_sensor_timeout(2000);
  a.set_position(0.5f);
  uint32_t now = 1000;
  a.move_to(now, 1.0f);
  Step s = run_with(a, now, 1000, Reading{OFF, 900}, Reading{OFF, 900});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  // A reading during start_sensing_delay (inrush) does not count either.
  s = run_with(a, now, 100, Reading{BLOCK, 1400}, Reading{OFF, 1400});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  // The first reading after the delay is judged at once.
  s = loop_at(a, now += 10, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = loop_at(a, now += 10, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
}

TEST(CurrentBasedActuatorTest, NoReadingWithinSensorTimeoutStops) {
  auto a = make();
  a.set_sensor_timeout(2000);
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  // Only a reading during the inrush, then the sensor stays silent: stop 2 s after start_sensing_delay.
  Step s = run_with(a, now, 2500, Reading{RUN, 100}, Reading{OFF, 100});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = a.loop(now += 10, Reading{RUN, 100}, Reading{OFF, 100});
  EXPECT_TRUE(s.event == Event::EVENT_NO_READING);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_NEAR(a.position(), 0.751, 1e-3);  // run-time estimate, not the end position
}

TEST(CurrentBasedActuatorTest, ReadingOlderThanSensorTimeoutStops) {
  auto a = make();
  a.set_sensor_timeout(2000);
  a.set_position(0.0f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  // One reading after the delay, then none: stop when it is older than sensor_timeout.
  Step s = run_with(a, now, 3000, Reading{RUN, 1000}, Reading{OFF, 1000});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = a.loop(now += 10, Reading{RUN, 1000}, Reading{OFF, 1000});
  EXPECT_TRUE(s.event == Event::EVENT_NO_READING);
}

TEST(CurrentBasedActuatorTest, ReadingFromBeforeTheRunIsNoMalfunction) {
  // After a change of direction the other sensor may still hold the current of the run before.
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 1000, RUN, OFF);
  a.move_to(now, 0.0f);
  const Reading old_open{RUN, now};
  Step s = run_with(a, now, 1000, old_open, Reading{OFF, 0});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  now += 10;
  s = a.loop(now, old_open, Reading{RUN, now});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  // A reading of the other circuit taken during this run does count.
  s = loop_at(a, now += 10, RUN, RUN);
  EXPECT_TRUE(s.event == Event::EVENT_MALFUNCTION);
}

TEST(CurrentBasedActuatorTest, CountsReadingsAcrossMillisOverflow) {
  auto a = make();
  a.set_sensor_timeout(2000);
  a.set_position(0.5f);
  uint32_t now = 0xFFFFFF00u;  // 256 ms before millis() overflows
  a.move_to(now, 1.0f);
  // Idle reading from just before the start: never counts, also after the overflow.
  Step s = run_with(a, now, 1000, Reading{OFF, 0xFFFFFE00u}, Reading{OFF, 0xFFFFFE00u});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  s = loop_at(a, now += 10, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = loop_at(a, now += 10, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
}

TEST(CurrentBasedActuatorTest, ReadingInTheSameMsAsTheStartDoesNotCount) {
  auto a = make();
  a.set_start_sensing_delay(0);
  a.set_sensor_timeout(2000);
  a.set_position(0.5f);
  uint32_t now = 1000;
  a.move_to(now, 1.0f);
  // Published while the command was handled: from before the motor ran.
  Step s = run_with(a, now, 100, Reading{OFF, 1000}, Reading{OFF, 1000});
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = loop_at(a, now += 10, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
}

TEST(CurrentBasedActuatorTest, ShortDipIsNoEndPositionWithEndConfirmTime) {
  auto a = make();
  a.set_end_confirm_time(1000);
  a.set_position(0.0f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  Step s = run(a, now, 1000, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  // The current drops for 500 ms, then the motor runs on: no end position.
  s = run(a, now, 500, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = run(a, now, 500, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  // The real end: low for end_confirm_time, counted from the first low reading.
  const uint32_t first_low = now + 10;
  s = run(a, now, 2000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  EXPECT_EQ(now - first_low, 1000u);
  EXPECT_EQ(a.position(), 1.0f);
}

TEST(CurrentBasedActuatorTest, EndConfirmTimeStartsAgainWithEachRun) {
  auto a = make();
  a.set_end_confirm_time(1000);
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 1000, RUN, OFF);
  run(a, now, 500, OFF, OFF);  // low, but stopped before it was confirmed
  a.stop(now);
  a.move_to(now, 1.0f);
  // The low reading of the last run does not count towards this one.
  Step s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
}

TEST(CurrentBasedActuatorTest, FullRunTimeFromEndToEnd) {
  auto a = make();
  a.set_end_confirm_time(300);
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 0.0f);
  run(a, now, 15000, OFF, RUN);  // ends when the current falls: closed, confirmed
  Step s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_CLOSED_REACHED);
  EXPECT_EQ(a.last_run().full_run_ms, 0u);  // started in the middle
  const uint32_t start = now;
  a.move_to(now, 1.0f);
  s = run(a, now, 9500, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  // Up to the first low reading, without end_confirm_time.
  EXPECT_EQ(a.last_run().full_run_ms, now - start - 300);
  EXPECT_EQ(a.last_run().full_run_ms, 9510u);
}

TEST(CurrentBasedActuatorTest, InterruptedRunHasNoFullRunTime) {
  auto a = make();
  a.set_position(0.0f);
  uint32_t now = 0;
  a.move_to(now, 0.0f);  // estimate at the end, not confirmed: drives into the end switch
  Step s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_CLOSED_REACHED);
  a.move_to(now, 1.0f);
  run(a, now, 3000, RUN, OFF);
  a.stop(now);
  EXPECT_EQ(a.last_run().full_run_ms, 0u);
  EXPECT_NEAR(a.last_run().average, RUN, 1e-6);
}

TEST(CurrentBasedActuatorTest, AverageAndPeakOfTheRunningMotor) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  // Inrush during start_sensing_delay and the low readings at the end do not count; a reading judged twice once.
  run(a, now, 500, BLOCK, OFF);
  Step s = loop_at(a, now += 10, 0.10f, OFF);
  now += 10;
  s = a.loop(now, Reading{0.10f, now - 10}, Reading{OFF, now});  // the same reading again
  s = loop_at(a, now += 10, 0.20f, OFF);
  s = loop_at(a, now += 10, 0.15f, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_NONE);
  s = loop_at(a, now += 10, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  EXPECT_NEAR(a.last_run().average, 0.15f, 1e-6);
  EXPECT_NEAR(a.last_run().peak, 0.20f, 1e-6);
}

TEST(CurrentBasedActuatorTest, ChangeOfDirectionKeepsTheFiguresOfTheFirstRun) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 1000, RUN, OFF);
  a.move_to(now, 0.0f);
  EXPECT_NEAR(a.last_run().average, RUN, 1e-6);
  run(a, now, 1000, OFF, BLOCK);  // blocked: the obstacle reading is the peak of this run
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
  EXPECT_NEAR(a.last_run().peak, BLOCK, 1e-6);
}

TEST(CurrentBasedActuatorTest, RunWithoutReadingsHasNoFigures) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  run(a, now, 300, RUN, OFF);
  a.stop(now);
  EXPECT_TRUE(std::isnan(a.last_run().average));
  EXPECT_TRUE(std::isnan(a.last_run().peak));
}

TEST(CurrentBasedActuatorTest, ToggleFromAConfirmedEndIsAFullRun) {
  auto a = make();
  a.set_position(1.0f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);  // the restored end is not confirmed: drive into the end switch
  Step s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  const uint32_t start = now;
  a.toggle(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  run(a, now, 19000, OFF, RUN);
  s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_CLOSED_REACHED);
  EXPECT_EQ(a.last_run().full_run_ms, now - start);
}

TEST(CurrentBasedActuatorTest, EndFoundByRunTimeIsNoStartOfAFullRun) {
  auto a = make();
  a.set_max_duration(21000);  // longer than both run times (10 s open, 20 s close)
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 1.0f);
  Step s = run(a, now, 25000, RUN, OFF);  // the current never falls
  EXPECT_TRUE(s.event == Event::EVENT_END_NOT_DETECTED);
  a.move_to(now, 0.0f);
  run(a, now, 19500, OFF, RUN);
  s = run(a, now, 1000, OFF, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_CLOSED_REACHED);
  EXPECT_EQ(a.last_run().full_run_ms, 0u);
}

TEST(CurrentBasedActuatorTest, CalibrationMeasuresBothRunTimes) {
  auto a = make();
  a.set_position(0.3f);
  uint32_t now = 0;
  Step s = a.calibrate(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  EXPECT_TRUE(a.calibrating());
  s = calibration_run(a, now, 5000);
  EXPECT_TRUE(s.event == Event::EVENT_CLOSED_REACHED);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_NEXT_RUN);
  now += 1000;
  s = a.calibration_next(now);
  EXPECT_TRUE(s.from == Motion::MOTION_STOP);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  uint32_t start = now;
  s = calibration_run(a, now, 12000);
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_NEXT_RUN);
  EXPECT_EQ(now - start, 12010u);            // the first low reading, 10 ms after the last running one
  EXPECT_EQ(a.get_open_duration(), 10000u);  // only replaced when both runs succeeded
  now += 1000;
  a.calibration_next(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  s = calibration_run(a, now, 18000);
  EXPECT_TRUE(s.event == Event::EVENT_CLOSED_REACHED);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_DONE);
  EXPECT_EQ(a.get_open_duration(), 12010u);
  EXPECT_EQ(a.get_close_duration(), 18010u);
  EXPECT_TRUE(!a.calibrating());
  // Back to the position before the calibration, by the measured run time.
  now += 1000;
  a.calibration_next(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_OPEN);
  EXPECT_NEAR(a.target(), 0.3f, 1e-6);
  start = now;
  s = run(a, now, 10000, RUN, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_TARGET_REACHED);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_NONE);
  EXPECT_NEAR(static_cast<double>(now - start), 0.3 * 12010, 20);
  s = a.calibration_next(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
}

TEST(CurrentBasedActuatorTest, CalibrationAlwaysStartsByClosing) {
  auto a = make();
  a.set_max_duration(25000);
  a.set_position(0.5f);
  uint32_t now = 0;
  a.move_to(now, 0.0f);
  Step s = run(a, now, 30000, OFF, RUN);  // the current never falls: the closed end is only assumed
  EXPECT_TRUE(s.event == Event::EVENT_END_NOT_DETECTED);
  a.calibrate(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  EXPECT_TRUE(a.calibrating());
}

TEST(CurrentBasedActuatorTest, CalibrationWhileOpeningReturnsToTheTarget) {
  auto a = make();
  a.set_position(0.2f);
  uint32_t now = 0;
  a.move_to(now, 0.8f);
  run(a, now, 2000, RUN, OFF);
  Step s = a.calibrate(now);
  EXPECT_TRUE(s.from == Motion::MOTION_OPEN);
  EXPECT_TRUE(a.motion() == Motion::MOTION_CLOSE);
  calibration_run(a, now, 10000);
  now += 1000;
  a.calibration_next(now);
  calibration_run(a, now, 10000);
  now += 1000;
  a.calibration_next(now);
  s = calibration_run(a, now, 20000);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_DONE);
  now += 1000;
  a.calibration_next(now);
  EXPECT_NEAR(a.target(), 0.8f, 1e-6);
}

TEST(CurrentBasedActuatorTest, ImplausibleRunTimeLearnsNothing) {
  auto a = make();
  a.set_max_duration(30000);
  a.set_position(0.0f);
  uint32_t now = 0;
  a.calibrate(now);
  calibration_run(a, now, 0);
  now += 1000;
  a.calibration_next(now);
  Step s = calibration_run(a, now, 4000);  // under half of 10 s: e.g. the motor's thermal cut-out
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_OUT_OF_RANGE);
  EXPECT_EQ(s.run_ms, 4010u);  // the time that was judged, for the log
  EXPECT_TRUE(!a.calibrating());
  EXPECT_EQ(a.get_open_duration(), 10000u);
  // Too close to max_duration (30 s / 1.2 = 25 s) is not taken either.
  EXPECT_TRUE(a.accepts_run_time(25000, Motion::MOTION_CLOSE));
  EXPECT_TRUE(!a.accepts_run_time(25010, Motion::MOTION_CLOSE));
}

// A calibration started before setup() returns to the position restored after it, unless a command was running
TEST(CurrentBasedActuatorTest, RestoredPositionOnlyReplacesAnAssumedReturnPosition) {
  // No calibration: nothing to return to, and nothing moves
  auto idle = make();
  uint32_t now = 0;
  idle.set_restored_position(0.2f);
  idle.calibration_next(now);
  EXPECT_TRUE(idle.motion() == Motion::MOTION_STOP);

  // Started at a standstill: NaN is ignored, a value out of range is clamped
  auto standing = make();
  standing.calibrate(now);
  standing.set_restored_position(1.5f);
  standing.set_restored_position(NAN);
  finish_calibration(standing, now);
  EXPECT_NEAR(standing.target(), 1.0f, 1e-6);

  // Started while a command was running: back to that command's target
  auto moving = make();
  moving.set_position(0.2f);
  moving.move_to(now, 0.8f);
  moving.calibrate(now);
  moving.set_restored_position(0.25f);
  finish_calibration(moving, now);
  EXPECT_NEAR(moving.target(), 0.8f, 1e-6);
}

TEST(CurrentBasedActuatorTest, CalibrationIsJudgedAgainstTheConfiguredRunTimes) {
  auto a = make();
  a.set_position(0.0f);
  uint32_t now = 0;
  a.calibrate(now);
  calibration_run(a, now, 0);
  now += 1000;
  a.calibration_next(now);
  calibration_run(a, now, 6000);
  now += 1000;
  a.calibration_next(now);
  Step s = calibration_run(a, now, 12000);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_DONE);
  EXPECT_EQ(a.get_open_duration(), 6010u);
  EXPECT_EQ(a.get_configured_open_duration(), 10000u);
  now += 1000;
  a.calibration_next(now);
  run(a, now, 1000, OFF, OFF);

  a.calibrate(now);
  calibration_run(a, now, 0);
  now += 1000;
  a.calibration_next(now);
  s = calibration_run(a, now, 4000);  // over half of the measured 6 s, under half of the configured 10 s
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_OUT_OF_RANGE);
  EXPECT_EQ(a.get_open_duration(), 6010u);
}

TEST(CurrentBasedActuatorTest, ObstacleAbortsTheCalibration) {
  auto a = make();
  a.set_position(0.0f);
  uint32_t now = 0;
  a.calibrate(now);
  calibration_run(a, now, 0);
  now += 1000;
  a.calibration_next(now);
  Step s = run(a, now, 3000, RUN, OFF);
  s = run(a, now, 1000, BLOCK, OFF);
  EXPECT_TRUE(s.event == Event::EVENT_BLOCKED);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_ABORTED);
  EXPECT_TRUE(!a.calibrating());
  EXPECT_EQ(a.get_open_duration(), 10000u);
  EXPECT_TRUE(a.calibration_next(now).from == Motion::MOTION_STOP);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
}

TEST(CurrentBasedActuatorTest, MotorThatNeverRanLearnsNothing) {
  auto a = make();
  a.set_position(0.0f);
  uint32_t now = 0;
  a.calibrate(now);
  calibration_run(a, now, 0);
  now += 1000;
  a.calibration_next(now);
  Step s = run(a, now, 2000, OFF, OFF);  // relay or motor fault: no current at all
  EXPECT_TRUE(s.event == Event::EVENT_OPEN_REACHED);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_NOT_MOVED);
  EXPECT_EQ(a.get_open_duration(), 10000u);
}

TEST(CurrentBasedActuatorTest, MaxDurationAbortsTheCalibration) {
  auto a = make();
  a.set_max_duration(15000);
  a.set_position(0.0f);
  uint32_t now = 0;
  a.calibrate(now);
  calibration_run(a, now, 0);
  now += 1000;
  a.calibration_next(now);
  Step s = run(a, now, 20000, RUN, OFF);  // the actuator is slower than max_duration allows
  EXPECT_TRUE(s.event == Event::EVENT_END_NOT_DETECTED);
  EXPECT_TRUE(s.calibration == Calibration::CALIBRATION_ABORTED);
  EXPECT_EQ(a.get_open_duration(), 10000u);
}

TEST(CurrentBasedActuatorTest, CancelEndsACalibrationWaitingForItsNextRun) {
  auto a = make();
  a.set_position(0.5f);
  uint32_t now = 0;
  a.calibrate(now);
  calibration_run(a, now, 10000);
  EXPECT_TRUE(a.calibrating());
  EXPECT_TRUE(a.cancel_calibration());
  EXPECT_TRUE(!a.calibrating());
  EXPECT_TRUE(!a.cancel_calibration());
  a.calibration_next(now);
  EXPECT_TRUE(a.motion() == Motion::MOTION_STOP);
}

}  // namespace esphome::current_based::testing
