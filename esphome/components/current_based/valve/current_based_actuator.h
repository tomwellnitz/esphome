#pragma once

#include <cfloat>
#include <cmath>
#include <cstdint>

#include "esphome/core/defines.h"

namespace esphome::current_based {

/// Direction the motor is driven in.
enum class Motion : uint8_t { MOTION_STOP, MOTION_OPEN, MOTION_CLOSE };

/// Why a call stopped the motor (or NONE if it did not stop it).
enum class Event : uint8_t {
  EVENT_NONE,
  EVENT_OPEN_REACHED,      ///< Current fell below the moving threshold while opening.
  EVENT_CLOSED_REACHED,    ///< Current fell below the moving threshold while closing.
  EVENT_TARGET_REACHED,    ///< The estimated position reached an intermediate target.
  EVENT_BLOCKED,           ///< Current rose above the obstacle threshold.
  EVENT_MALFUNCTION,       ///< Current flows in the circuit of the other direction.
  EVENT_MAX_DURATION,      ///< The run took longer than max_duration.
  EVENT_END_NOT_DETECTED,  ///< Like MAX_DURATION, towards an end position the run time says is reached; taken as
                           ///< reached.
  EVENT_NO_READING,        ///< The active current sensor reads NaN, or gave no reading for sensor_timeout.
};

/// A current reading and the time it was taken (millis()).
struct Reading {
  float value;
  uint32_t time;
};

/// Figures of a finished run, to notice wear or a changed actuator over time.
struct RunStats {
  float average{NAN};       ///< Mean of the readings above the moving threshold; NAN if there were none.
  float peak{NAN};          ///< Highest of those readings; NAN if there were none.
  uint32_t full_run_ms{0};  ///< From a confirmed end position to the first low reading at the other; else 0.
};

/// How the entity state has to be published after a call.
enum class Publish : uint8_t { PUBLISH_NONE, PUBLISH_PROGRESS, PUBLISH_STATE };

/// What a call means for a calibration run (see CurrentBasedActuator::calibrate()).
enum class Calibration : uint8_t {
  CALIBRATION_NONE,
  CALIBRATION_NEXT_RUN,  ///< A run of the calibration ended as expected; call calibration_next() after a pause.
  CALIBRATION_DONE,  ///< Both run times are measured and in use; call calibration_next() to return to the old position.
  CALIBRATION_ABORTED,  ///< Ended by something else (obstacle, malfunction, no reading, max_duration); nothing learned.
  CALIBRATION_NOT_MOVED,     ///< The current never rose above the moving threshold during a timed run; nothing learned.
  CALIBRATION_OUT_OF_RANGE,  ///< A measured run time is implausible (see accepts_run_time()); nothing learned.
};

/// Result of one call into CurrentBasedActuator.
struct Step {
  Motion from;  ///< Motion before the call; compare with motion() to see a change.
  Event event{Event::EVENT_NONE};
  Publish publish{Publish::PUBLISH_NONE};
  /// Length of the run that this call ended, if it ended one. For Calibration::CALIBRATION_OUT_OF_RANGE the measured
  /// run time.
  uint32_t run_ms{0};
  Calibration calibration{Calibration::CALIBRATION_NONE};
};

/** Position by run time and end positions by motor current, for an open/close motor.
 *
 * Holds no ESPHome entity, trigger or sensor: the platform passes in the time and the current readings, then acts on
 * the returned Step (fire triggers, log, publish). The behavior follows the current_based cover.
 */
class CurrentBasedActuator {
 public:
  void set_open_duration(uint32_t ms) {
    this->open_duration_ = ms;
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
    this->configured_open_ms_ = ms;
#endif
  }
  void set_close_duration(uint32_t ms) {
    this->close_duration_ = ms;
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
    this->configured_close_ms_ = ms;
#endif
  }
  void set_open_moving_current_threshold(float a) { this->open_moving_ = a; }
  void set_open_obstacle_current_threshold(float a) { this->open_obstacle_ = a; }
  void set_close_moving_current_threshold(float a) { this->close_moving_ = a; }
  void set_close_obstacle_current_threshold(float a) { this->close_obstacle_ = a; }
  void set_max_duration(uint32_t ms) { this->max_duration_ = ms; }
  void set_start_sensing_delay(uint32_t ms) { this->start_sensing_delay_ = ms; }
  void set_obstacle_rollback(float fraction) { this->obstacle_rollback_ = fraction; }
  void set_malfunction_detection(bool on) { this->malfunction_detection_ = on; }
  void set_sensor_timeout(uint32_t ms) { this->sensor_timeout_ = ms; }
  void set_end_confirm_time(uint32_t ms) { this->end_confirm_time_ = ms; }

  uint32_t get_open_duration() const { return this->open_duration_; }
  uint32_t get_close_duration() const { return this->close_duration_; }
  float get_open_moving_current_threshold() const { return this->open_moving_; }
  float get_open_obstacle_current_threshold() const { return this->open_obstacle_; }
  float get_close_moving_current_threshold() const { return this->close_moving_; }
  float get_close_obstacle_current_threshold() const { return this->close_obstacle_; }
  uint32_t get_max_duration() const { return this->max_duration_; }
  uint32_t get_start_sensing_delay() const { return this->start_sensing_delay_; }
  float get_obstacle_rollback() const { return this->obstacle_rollback_; }
  bool get_malfunction_detection() const { return this->malfunction_detection_; }
  uint32_t get_sensor_timeout() const { return this->sensor_timeout_; }
  uint32_t get_end_confirm_time() const { return this->end_confirm_time_; }

  /// Set the position without moving, e.g. the restored one. 0 = closed, 1 = open. An end position set this way
  /// counts as not confirmed, so the next command to it drives into the end switch.
  void set_position(float position);
  float position() const { return this->position_; }
  Motion motion() const { return this->motion_; }
  Motion last_motion() const { return this->last_motion_; }
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
  /// Figures of the last run that ended (by an event, a stop or a change of direction).
  const RunStats &last_run() const { return this->last_run_; }
#endif
  float target() const { return this->target_; }

  Step stop(uint32_t now);
  Step toggle(uint32_t now);
  Step move_to(uint32_t now, float target);
  /// Whether rollback() would move: obstacle_rollback is set and the last run was not itself a rollback.
  bool can_roll_back() const { return this->obstacle_rollback_ != 0.0f && !this->rolled_back_; }
  /// Move back by obstacle_rollback, away from the last obstacle. Does nothing while moving or if !can_roll_back().
  Step rollback(uint32_t now);
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  /** Measure both run times: drive into the closed end, then open fully and close fully, each timed from the end
   * position found by the current to the first low reading at the other one. When both runs succeed, the measured
   * times replace the run times. The caller starts each next run with calibration_next(), after a pause, and calls
   * cancel_calibration() before any other command.
   */
  Step calibrate(uint32_t now);
  /// Start the next run of the calibration, or the return to the position before it.
  Step calibration_next(uint32_t now);
  /** Whether a measured run time may be used in place of the configured one: at least half of it, and short enough
   * that max_duration still leaves a margin of 20 %, so a slightly slower run is not ended by it. Always against the
   * configured run time, so a time taken now is also taken when loaded after a restart.
   */
  bool accepts_run_time(uint32_t ms, Motion direction) const {
    const uint32_t configured =
        direction == Motion::MOTION_OPEN ? this->configured_open_ms_ : this->configured_close_ms_;
    return ms >= configured / 2 && ms <= this->max_duration_ / 6 * 5;
  }
  /// Use measured run times (loaded from flash); the configured ones stay the reference of accepts_run_time().
  void use_run_times(uint32_t open_ms, uint32_t close_ms) {
    this->open_duration_ = open_ms;
    this->close_duration_ = close_ms;
  }
  uint32_t get_configured_open_duration() const { return this->configured_open_ms_; }
  uint32_t get_configured_close_duration() const { return this->configured_close_ms_; }
  /// The position restored after a calibration started, i.e. one started before setup(). A calibration started at a
  /// standstill returns to it instead of the position assumed then; one started while moving keeps returning to the
  /// target of that run. Does nothing when no calibration runs.
  void set_restored_position(float position);
  /// End a calibration, also one waiting for its next run. Returns whether one was running.
  bool cancel_calibration();
  /// A calibration is running or waiting for its next run (the return to the old position does not count).
  bool calibrating() const {
    return this->calibration_phase_ != Phase::PHASE_IDLE && this->calibration_phase_ != Phase::PHASE_RETURNING;
  }
#endif
  /// Call regularly while the motor runs, and for each new reading, with the latest readings of both current
  /// sensors. Only readings taken after start_sensing_delay count; one older is from before the run or the inrush.
  Step loop(uint32_t now, Reading open, Reading close);

 protected:
  void start_(uint32_t now, Motion motion);
  void recompute_position_(uint32_t now);
  bool is_at_target_() const;
  bool counts_(const Reading &reading, uint32_t now) const;
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  enum class Phase : uint8_t { PHASE_IDLE, PHASE_TO_CLOSED, PHASE_OPENING, PHASE_CLOSING, PHASE_RETURNING };
  void calibration_step_(Step &step, uint32_t end_ms);
#endif
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
  void add_to_stats_(const Reading &reading, float moving);
#endif

  uint32_t open_duration_{0};
  uint32_t close_duration_{0};
  float open_moving_{0.0f};
  float open_obstacle_{FLT_MAX};
  float close_moving_{0.0f};
  float close_obstacle_{FLT_MAX};
  uint32_t max_duration_{UINT32_MAX};
  uint32_t start_sensing_delay_{0};
  uint32_t sensor_timeout_{UINT32_MAX};
  uint32_t end_confirm_time_{0};
  float obstacle_rollback_{0.0f};
  bool malfunction_detection_{true};

  float position_{0.5f};
  float target_{0.0f};
  Motion motion_{Motion::MOTION_STOP};
  Motion last_motion_{Motion::MOTION_OPEN};
  bool rolled_back_{false};    ///< Set by rollback(), cleared by the next command.
  bool end_confirmed_{false};  ///< The position is an end position confirmed by the current since the last run.
  bool current_low_{false};    ///< The current of this run is at or below the moving threshold, since low_since_.
  uint32_t start_time_{0};
  uint32_t last_recompute_time_{0};
  uint32_t last_publish_time_{0};
  uint32_t low_since_{0};
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  float return_position_{0.0f};   ///< Position to return to after the calibration.
  bool return_to_target_{false};  ///< The calibration started while moving and returns to the target of that run.
  uint32_t learned_open_ms_{0};
  uint32_t configured_open_ms_{0};
  uint32_t configured_close_ms_{0};
#endif
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
  // Figures of the current run, and of the last finished one
  RunStats last_run_;
  float stats_sum_{0.0f};
  float stats_peak_{NAN};
  uint32_t stats_count_{0};
  uint32_t stats_last_time_{0};  ///< Time of the last reading added, so a reading judged twice counts once.
  uint32_t full_run_ms_{0};
  bool end_measured_{false};  ///< The confirmed end position was found by the current, not by the run time.
  bool full_run_{false};      ///< This run started at such an end position, towards the other one.
#endif
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  Phase calibration_phase_{Phase::PHASE_IDLE};
  bool motor_ran_{false};  ///< The current of this run rose above the moving threshold.
#endif
};

}  // namespace esphome::current_based
