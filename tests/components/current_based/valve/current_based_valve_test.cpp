#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "esphome/components/current_based/valve/current_based_valve.h"
#include "esphome/core/application.h"
#include "esphome/core/automation.h"

namespace esphome::current_based::testing {

using valve::VALVE_OPERATION_CLOSING;
using valve::VALVE_OPERATION_IDLE;
using valve::VALVE_OPERATION_OPENING;

namespace {

// The two motor relays switched by the valve's actions, and what else the actions saw
struct Relays {
  bool open{false};
  bool close{false};
  bool both_on{false};  // both relays were on at the same time
  int stops{0};
  int malfunctions{0};
};

Relays relays;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
// A command the next stop action sends once, as an automation on the stop action might
float stop_sends_position = NAN;          // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
CurrentBasedValve *stop_valve = nullptr;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

void relay_open(TriggerTargetOp op) {
  if (op == TriggerTargetOp::TRIGGER_TARGET_OP_STOP)
    return;
  relays.open = true;
  relays.both_on |= relays.close;
}

void relay_close(TriggerTargetOp op) {
  if (op == TriggerTargetOp::TRIGGER_TARGET_OP_STOP)
    return;
  relays.close = true;
  relays.both_on |= relays.open;
}

void relay_stop(TriggerTargetOp op) {
  if (op == TriggerTargetOp::TRIGGER_TARGET_OP_STOP)
    return;
  relays.open = false;
  relays.close = false;
  relays.stops++;
  if (!std::isnan(stop_sends_position) && stop_valve != nullptr) {
    const float position = stop_sends_position;
    stop_sends_position = NAN;
    stop_valve->make_call().set_position(position).perform();
  }
}

void malfunction() { relays.malfunctions++; }

}  // namespace

static constexpr float RUNNING = 0.6f;

// The valve takes every time from the loop clock, so these tests set it: commands, readings and loops happen at now_
class CurrentBasedValveTest : public ::testing::Test {
 protected:
  void SetUp() override {
    this->configure_(this->valve_, this->run_time_ms_);
    relays = {};
    stop_sends_position = NAN;
    stop_valve = &this->valve_;
    this->valve_.set_on_malfunction(malfunction);
    this->set_clock_();
    this->valve_.setup();
    this->valve_.position = 0.5f;
    this->valve_.make_call().set_position(0.5f).perform();  // sets the actuator's position, no run
  }

  void configure_(CurrentBasedValve &valve, uint32_t run_time_ms) {
    valve.set_open_sensor(&this->open_sensor_);
    valve.set_close_sensor(&this->close_sensor_);
    valve.set_open_moving_current_threshold(0.5f);
    valve.set_close_moving_current_threshold(0.5f);
    valve.set_open_duration(run_time_ms);
    valve.set_close_duration(run_time_ms);
    valve.set_max_duration(run_time_ms * 3 / 2);
    valve.set_start_sensing_delay(this->start_sensing_delay_ms_);
    valve.set_sensor_timeout(2000);
    valve.set_open_action(TriggerTarget<>(relay_open));
    valve.set_close_action(TriggerTarget<>(relay_close));
    valve.set_stop_action(TriggerTarget<>(relay_stop));
  }

  void set_clock_() { LoopBlockingGuard clock{nullptr, nullptr, this->now_}; }

  // Moves the loop clock on, publishes both readings at the new time and runs one loop of the valve
  void tick_(uint32_t ms, float open, float close) {
    this->now_ += ms;
    this->set_clock_();
    this->open_sensor_.publish_state(open);
    this->close_sensor_.publish_state(close);
    this->valve_.loop();
  }

  // Moves the loop clock on without a reading, as with a sensor that stopped reporting
  void tick_silent_(uint32_t ms) {
    this->now_ += ms;
    this->set_clock_();
    this->valve_.loop();
  }

  // Runs the scheduler until the valve starts a run, or for `ms` and 2 s more. The scheduler reads the real
  // time on the host and sets the loop clock to it, so the clock of the test goes on from there.
  void wait_scheduler_(uint32_t ms) { this->wait_scheduler_of_(this->valve_, ms); }

  void wait_scheduler_of_(CurrentBasedValve &valve, uint32_t ms) {
    const uint32_t start = millis();
    // A generous limit for a busy machine: the loop ends as soon as the run starts
    while (millis() - start < ms + 2000) {
      App.scheduler.call(millis());
      if (valve.current_operation != VALVE_OPERATION_IDLE)
        break;
      delay(1);
    }
    this->now_ = std::max(this->now_, millis());
  }

  // Drives the motor of one run until the end switch cuts it after `ms`: readings above the moving threshold on the
  // running side, then none. The real time catches up with the loop clock first, so a timeout the valve schedules at
  // the end is due after the loop clock of the test, not before.
  void run_to_end_(CurrentBasedValve &valve, uint32_t ms) {
    const bool opening = valve.current_operation == VALVE_OPERATION_OPENING;
    for (uint32_t t = 0; t < ms; t += 10)
      this->tick_of_(valve, 10, opening ? RUNNING : 0.0f, opening ? 0.0f : RUNNING);
    while (static_cast<int32_t>(millis() - (this->now_ + 10)) < 0)
      delay(1);
    this->tick_of_(valve, 10, 0.0f, 0.0f);
  }

  void tick_of_(CurrentBasedValve &valve, uint32_t ms, float open, float close) {
    this->now_ += ms;
    this->set_clock_();
    this->open_sensor_.publish_state(open);
    this->close_sensor_.publish_state(close);
    valve.loop();
  }

  // Sets up another valve like a restart would, closes it fully and returns how long the relay ran to open it to 25 %
  uint32_t quarter_open_ms_(CurrentBasedValve &valve) {
    this->set_clock_();
    valve.setup();
    valve.make_call().set_command_close().perform();
    this->run_to_end_(valve, 100);
    EXPECT_EQ(valve.position, valve::VALVE_CLOSED);
    this->set_clock_();
    valve.make_call().set_position(0.25f).perform();
    uint32_t relay_on_ms = 0;
    while (relays.open && relay_on_ms < 5000) {
      this->tick_of_(valve, 10, RUNNING, 0.0f);
      relay_on_ms += 10;
    }
    return relay_on_ms;
  }

  void command_(float position) {
    this->set_clock_();
    this->valve_.make_call().set_position(position).perform();
  }

  CurrentBasedValve valve_;
  sensor::Sensor open_sensor_;
  sensor::Sensor close_sensor_;
  uint32_t now_{1000};
  uint32_t run_time_ms_{10000};
  uint32_t start_sensing_delay_ms_{500};
};

TEST_F(CurrentBasedValveTest, EndIsReachedWhenTheCurrentDrops) {
  this->command_(1.0f);
  EXPECT_TRUE(relays.open);
  this->tick_(1000, RUNNING, 0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_OPENING);
  this->tick_(1000, 0.0f, 0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_EQ(this->valve_.position, valve::VALVE_OPEN);
  EXPECT_FALSE(relays.open);
}

// A change of direction goes through the stop action, so both relays are never on at once
TEST_F(CurrentBasedValveTest, ReversingRunsTheStopActionFirst) {
  this->command_(1.0f);
  this->tick_(1000, RUNNING, 0.0f);
  this->command_(0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_CLOSING);
  EXPECT_EQ(relays.stops, 1);
  EXPECT_TRUE(relays.close);
  EXPECT_FALSE(relays.both_on);
}

// The stop action of a change of direction sends a command back to the old direction: only that one is driven
TEST_F(CurrentBasedValveTest, CommandFromTheStopActionOfAReversalDrivesOneDirection) {
  this->command_(1.0f);
  this->tick_(1000, RUNNING, 0.0f);
  stop_sends_position = 1.0f;
  this->command_(0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_OPENING);
  EXPECT_TRUE(relays.open);
  EXPECT_FALSE(relays.close);
  EXPECT_FALSE(relays.both_on);
}

TEST_F(CurrentBasedValveTest, StartOfARunIsPublishedAtOnce) {
  int published = 0;
  valve::ValveOperation operation = VALVE_OPERATION_IDLE;
  this->valve_.add_on_state_callback([&]() {
    published++;
    operation = this->valve_.current_operation;
  });
  this->command_(1.0f);
  EXPECT_EQ(published, 1);
  EXPECT_EQ(operation, VALVE_OPERATION_OPENING);
}

// The idle reading from before the start arrives after start_sensing_delay; it must not end the run
TEST_F(CurrentBasedValveTest, ReadingFromBeforeTheStartIsNotTheEnd) {
  this->set_clock_();
  this->open_sensor_.publish_state(0.0f);
  this->close_sensor_.publish_state(0.0f);
  this->command_(1.0f);
  this->tick_silent_(1000);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_OPENING);
  EXPECT_TRUE(relays.open);
}

TEST_F(CurrentBasedValveTest, MissingReadingStopsWithoutReachingTheEnd) {
  this->command_(1.0f);
  this->tick_(1000, RUNNING, 0.0f);
  this->tick_(100, NAN, 0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_FALSE(relays.open);
  EXPECT_NEAR(this->valve_.position, 0.61f, 0.01f);
}

TEST_F(CurrentBasedValveTest, SilentSensorStopsAfterSensorTimeout) {
  this->command_(1.0f);
  this->tick_(1000, RUNNING, 0.0f);
  this->tick_silent_(1900);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_OPENING);
  this->tick_silent_(200);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_FALSE(relays.open);
}

// The stop action of a change of direction sends the new target again: the new direction is still driven
TEST_F(CurrentBasedValveTest, SameCommandFromTheStopActionOfAReversalStillDrives) {
  this->command_(1.0f);
  this->tick_(1000, RUNNING, 0.0f);
  stop_sends_position = 0.0f;
  this->command_(0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_CLOSING);
  EXPECT_TRUE(relays.close);
  EXPECT_FALSE(relays.open);
  EXPECT_FALSE(relays.both_on);
}

// on_closed fires on every publish at the closed position, so leaving it publishes only once the estimate moved
TEST_F(CurrentBasedValveTest, LeavingAnEndPositionIsNotPublishedAsThatEnd) {
  this->command_(0.0f);
  this->tick_(1000, 0.0f, RUNNING);
  this->tick_(1000, 0.0f, 0.0f);
  ASSERT_EQ(this->valve_.position, valve::VALVE_CLOSED);
  int published_closed = 0;
  this->valve_.add_on_state_callback([&]() {
    if (this->valve_.position == valve::VALVE_CLOSED)
      published_closed++;
  });
  this->command_(0.5f);
  EXPECT_TRUE(relays.open);
  this->tick_(1000, RUNNING, 0.0f);
  EXPECT_EQ(published_closed, 0);
  EXPECT_GT(this->valve_.position, valve::VALVE_CLOSED);
}

TEST_F(CurrentBasedValveTest, CurrentInTheOtherCircuitIsAMalfunction) {
  this->command_(1.0f);
  this->tick_(1000, RUNNING, RUNNING);
  EXPECT_EQ(relays.malfunctions, 1);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_FALSE(relays.open);
}

// The rollback timeout runs on the scheduler, which on the host build reads the real time, so the test waits for it
TEST_F(CurrentBasedValveTest, ObstacleRollsBackAndACommandCancelsTheRollback) {
  this->valve_.set_open_obstacle_current_threshold(0.8f);
  this->valve_.set_obstacle_rollback(0.1f);
  this->command_(1.0f);
  this->tick_(1000, 1.0f, 0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_FALSE(relays.open);
  // A command cancels the pending rollback
  this->command_(0.55f);
  EXPECT_FALSE(App.scheduler.cancel_timeout(&this->valve_, static_cast<uint32_t>(0)));
  this->valve_.make_call().set_stop(true).perform();

  // Without a command the valve moves back after the rollback delay
  this->command_(1.0f);
  this->tick_(1000, 1.0f, 0.0f);
  ASSERT_FALSE(relays.open);
  const uint32_t start = millis();
  while (millis() - start < 500) {
    App.scheduler.call(millis());
    delay(5);
  }
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_CLOSING);
  EXPECT_TRUE(relays.close);
  this->valve_.make_call().set_stop(true).perform();
}

// A command before setup() (on_boot with a high priority) neither skips setup() nor the saving of the state
TEST(CurrentBasedValveSetupTest, CommandBeforeSetupKeepsSetup) {
  relays = {};
  stop_valve = nullptr;
  uint32_t now = 1000;
  LoopBlockingGuard clock0{nullptr, nullptr, now};
  sensor::Sensor open_sensor;
  sensor::Sensor close_sensor;
  CurrentBasedValve valve;
  valve.set_open_sensor(&open_sensor);
  valve.set_close_sensor(&close_sensor);
  valve.set_open_moving_current_threshold(0.5f);
  valve.set_close_moving_current_threshold(0.5f);
  valve.set_open_duration(10000);
  valve.set_close_duration(10000);
  valve.set_max_duration(15000);
  valve.set_start_sensing_delay(500);
  valve.set_sensor_timeout(2000);
  valve.set_open_action(TriggerTarget<>(relay_open));
  valve.set_close_action(TriggerTarget<>(relay_close));
  valve.set_stop_action(TriggerTarget<>(relay_stop));
  // valve.stop and then a position, as an on_boot automation might send them
  valve.make_call().set_stop(true).perform();
  valve.make_call().set_position(1.0f).perform();
  EXPECT_TRUE(relays.open);
  valve.call();  // runs setup()
  EXPECT_TRUE(valve.is_ready());
  // setup() registered the sensor callbacks: the end position is seen from the readings
  now += 1000;
  LoopBlockingGuard clock1{nullptr, nullptr, now};
  open_sensor.publish_state(RUNNING);
  close_sensor.publish_state(0.0f);
  now += 1000;
  LoopBlockingGuard clock2{nullptr, nullptr, now};
  open_sensor.publish_state(0.0f);
  close_sensor.publish_state(0.0f);
  EXPECT_EQ(valve.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_EQ(valve.position, valve::VALVE_OPEN);
  EXPECT_FALSE(relays.open);
}

// Short runs, so the pauses of a calibration, which run in real time, take little real time too
class CurrentBasedValveCalibrationTest : public CurrentBasedValveTest {
 protected:
  void SetUp() override {
    // From the real time: the scheduler sets the loop clock to it, and it must not go back
    this->now_ = millis();
    this->run_time_ms_ = 1000;
    this->start_sensing_delay_ms_ = 50;
    CurrentBasedValveTest::SetUp();
  }

  void TearDown() override {
    App.scheduler.cancel_timeout(&this->valve_, ROLLBACK_TIMEOUT_ID);
    App.scheduler.cancel_timeout(&this->valve_, CALIBRATION_TIMEOUT_ID);
  }

  // The ids the valve uses for the rollback and for the pause between the runs of a calibration
  static constexpr uint32_t ROLLBACK_TIMEOUT_ID = 0;
  static constexpr uint32_t CALIBRATION_TIMEOUT_ID = 1;
};

TEST_F(CurrentBasedValveCalibrationTest, CommandDuringThePauseEndsTheCalibration) {
  this->set_clock_();
  this->valve_.calibrate();
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_CLOSING);
  this->run_to_end_(this->valve_, 100);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);

  this->set_clock_();
  this->valve_.make_call().set_command_stop().perform();
  this->wait_scheduler_(1000);  // the next run of the calibration would have started now
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_FALSE(relays.open);
}

TEST_F(CurrentBasedValveCalibrationTest, CommandFromATriggerEndsTheCalibration) {
  // At the closed end of the first run the stop action sends a position, as a controller's automation might
  stop_sends_position = 0.5f;
  this->set_clock_();
  this->valve_.calibrate();
  this->run_to_end_(this->valve_, 100);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_OPENING);
  this->wait_scheduler_(1000);
  // The command runs on to its target: 50 % of the configured 1 s, not a full opening of the calibration
  for (int i = 0; i < 100 && this->valve_.current_operation != VALVE_OPERATION_IDLE; i++)
    this->tick_(10, RUNNING, 0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_NEAR(this->valve_.position, 0.5f, 0.02f);
}

// One test, because the measured run times are only kept in memory while the test runs
TEST_F(CurrentBasedValveCalibrationTest, MeasuredRunTimesApplyOnlyToTheSameConfiguration) {
  this->set_clock_();
  this->valve_.calibrate();
  this->run_to_end_(this->valve_, 100);
  this->wait_scheduler_(1000);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_OPENING);
  this->run_to_end_(this->valve_, 600);
  this->wait_scheduler_(1000);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_CLOSING);
  this->run_to_end_(this->valve_, 600);
  this->wait_scheduler_(1000);  // then back to 50 %
  for (int i = 0; i < 100 && this->valve_.current_operation != VALVE_OPERATION_IDLE; i++)
    this->tick_(10, RUNNING, 0.0f);
  EXPECT_EQ(this->valve_.current_operation, VALVE_OPERATION_IDLE);

  // After a restart with the same configuration, opening to 25 % takes 25 % of the measured 0.61 s
  CurrentBasedValve same;
  this->configure_(same, 1000);
  EXPECT_NEAR(static_cast<float>(this->quarter_open_ms_(same)), 152.0f, 15.0f);

  // With other run times in the configuration the measured ones are not used: 25 % of 1.2 s
  CurrentBasedValve changed;
  this->configure_(changed, 1200);
  EXPECT_NEAR(static_cast<float>(this->quarter_open_ms_(changed)), 300.0f, 15.0f);
}

// A calibration from on_boot starts before setup() has restored the position, and still returns to that position
TEST_F(CurrentBasedValveCalibrationTest, CalibrationBeforeSetupReturnsToTheRestoredPosition) {
  // Run times of their own, so run times measured by another test are not loaded
  CurrentBasedValve before;
  this->configure_(before, 900);
  this->set_clock_();
  before.setup();
  before.make_call().set_command_close().perform();
  this->run_to_end_(before, 100);
  this->set_clock_();
  before.make_call().set_position(0.25f).perform();
  for (int i = 0; i < 100 && before.current_operation != VALVE_OPERATION_IDLE; i++)
    this->tick_of_(before, 10, RUNNING, 0.0f);
  ASSERT_NEAR(before.position, 0.25f, 0.02f);  // saved as the state to restore

  CurrentBasedValve restarted;
  this->configure_(restarted, 900);
  this->set_clock_();
  restarted.calibrate();
  EXPECT_EQ(restarted.current_operation, VALVE_OPERATION_CLOSING);
  restarted.call();  // runs setup()
  EXPECT_TRUE(restarted.is_ready());
  this->run_to_end_(restarted, 100);
  this->wait_scheduler_of_(restarted, 1000);
  EXPECT_EQ(restarted.current_operation, VALVE_OPERATION_OPENING);
  this->run_to_end_(restarted, 500);
  this->wait_scheduler_of_(restarted, 1000);
  EXPECT_EQ(restarted.current_operation, VALVE_OPERATION_CLOSING);
  this->run_to_end_(restarted, 500);
  this->wait_scheduler_of_(restarted, 1000);  // then back to the restored 25 %, not to 50 %
  EXPECT_EQ(restarted.current_operation, VALVE_OPERATION_OPENING);
  for (int i = 0; i < 100 && restarted.current_operation != VALVE_OPERATION_IDLE; i++)
    this->tick_of_(restarted, 10, RUNNING, 0.0f);
  EXPECT_EQ(restarted.current_operation, VALVE_OPERATION_IDLE);
  EXPECT_NEAR(restarted.position, 0.25f, 0.05f);  // a loop of 10 ms is 2 % of the short measured run
  App.scheduler.cancel_timeout(&before, ROLLBACK_TIMEOUT_ID);
  App.scheduler.cancel_timeout(&restarted, ROLLBACK_TIMEOUT_ID);
  App.scheduler.cancel_timeout(&restarted, CALIBRATION_TIMEOUT_ID);
}

}  // namespace esphome::current_based::testing
