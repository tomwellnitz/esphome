#include "current_based_valve.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"

#include <cfloat>
#include <cmath>

namespace esphome::current_based {

ESPHOME_LOG_TAG(TAG, "current_based.valve");

static constexpr uint32_t ROLLBACK_TIMEOUT_ID = 0;
/// Pause between stopping at an obstacle and moving back, as in the current_based cover.
static constexpr uint32_t ROLLBACK_DELAY_MS = 300;
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
static constexpr uint32_t CALIBRATION_TIMEOUT_ID = 1;
/// Pause between the runs of a calibration, so the relays switch cleanly and the motor stands still.
static constexpr uint32_t CALIBRATION_PAUSE_MS = 1000;
/// Kept apart from the entity's restored state, which uses version 0.
static constexpr uint32_t CALIBRATION_PREF_VERSION = 0x43425643;

/// Run times measured by a calibration.
struct LearnedRunTimes {
  uint32_t open_ms;
  uint32_t close_ms;
};
#endif

using namespace esphome::valve;

/// Every time (commands, readings, the loop) is the start time of the running loop or scheduler call. It never goes
/// back, so the time of a command or a reading is never later than the time it is judged at.
static uint32_t now() { return App.get_loop_component_start_time(); }

ValveTraits CurrentBasedValve::get_traits() {
  auto traits = ValveTraits();
  traits.set_supports_stop(true);
  traits.set_supports_position(true);
  traits.set_supports_toggle(true);
  traits.set_is_assumed_state(false);
  return traits;
}

void CurrentBasedValve::setup() {
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  this->load_calibration_();
#endif
  // Each reading is judged as it arrives, so an end position or obstacle is seen without waiting for the next loop.
  this->open_sensor_->add_on_state_callback([this](float) {
    this->open_reading_time_ = now();
    this->on_reading_();
  });
  this->close_sensor_->add_on_state_callback([this](float) {
    this->close_reading_time_ = now();
    this->on_reading_();
  });
  // Also sets up saving the state, so it runs even when a command has already arrived.
  auto restore = this->restore_state_();
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  // A calibration from on_boot started before the position was known: it returns to the restored one.
  if (restore.has_value())
    this->actuator_.set_restored_position(restore->position);
#endif
  // A command may already have arrived (on_boot with a high priority); then that run stays as it is.
  if (this->actuator_.motion() != Motion::MOTION_STOP)
    return;
  if (restore.has_value()) {
    restore->apply(this);
  } else {
    this->position = 0.5f;
  }
  this->actuator_.set_position(this->position);
  // No run after a restart without a command.
  this->disable_loop();
}

void CurrentBasedValve::loop() { this->update_(); }

void CurrentBasedValve::update_() {
  const Reading open{this->open_sensor_->get_state(), this->open_reading_time_};
  const Reading close{this->close_sensor_->get_state(), this->close_reading_time_};
  this->apply_(this->actuator_.loop(now(), open, close));
}

void CurrentBasedValve::on_reading_() {
  // While apply_() runs (a trigger's action published a reading), the next loop judges it.
  if (this->apply_depth_ == 0 && this->actuator_.motion() != Motion::MOTION_STOP)
    this->update_();
}

void CurrentBasedValve::control(const ValveCall &call) {
  this->command_count_++;
  // A new command replaces a pending move back from an obstacle.
  this->cancel_timeout(ROLLBACK_TIMEOUT_ID);
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  // and a calibration, also the return to the position before it
  this->cancel_timeout(CALIBRATION_TIMEOUT_ID);
  if (this->actuator_.cancel_calibration()) {
    ESP_LOGW(TAG, "'%s' - Calibration ended by a command, run times unchanged", LOG_STR_ARG(this->get_log_name()));
  }
#endif
  if (call.get_stop()) {
    this->apply_(this->actuator_.stop(now()));
  }
  if (call.get_toggle().has_value()) {
    this->apply_(this->actuator_.toggle(now()));
  }
  auto position = call.get_position();
  if (position.has_value()) {
    this->apply_(this->actuator_.move_to(now(), *position));
  }
}

void CurrentBasedValve::apply_(const Step &step) {
  // Triggers, state callbacks (on_open, on_closed, other listeners) and the malfunction action may issue a new
  // command, which re-enters apply_(). So everything after them reads the actuator afresh, and a rollback is only
  // scheduled if no command came in between.
  this->apply_depth_++;
  const uint8_t command_count = this->command_count_;
  const Motion motion = this->actuator_.motion();
  if (motion != step.from) {
    if (step.from != Motion::MOTION_STOP && motion != Motion::MOTION_STOP) {
      // A change of direction always goes through the stop action, so both directions are never driven at once.
      const uint8_t fire_count = this->fire_count_;
      this->fire_(this->stop_action_);
      // The stop action may have sent a command. If that fired an action, it drives the motor now, and firing the
      // direction from before would drive both. If it fired none (the same target again), the direction the
      // actuator holds now still needs its action.
      if (this->fire_count_ == static_cast<uint8_t>(fire_count + 1))
        this->fire_motion_(this->actuator_.motion());
    } else {
      this->fire_motion_(motion);
    }
  }

  this->log_event_(step);

  this->sync_state_();
  if (step.publish != Publish::PUBLISH_NONE) {
    this->publish_state(step.publish == Publish::PUBLISH_STATE);
  } else if (this->actuator_.motion() != step.from && this->position != VALVE_OPEN && this->position != VALVE_CLOSED) {
    // The start of a run, so it shows as opening or closing at once. Not from an end position: on_open and on_closed
    // fire on every publish at an end position; the first progress publish follows once the estimate has left it.
    this->publish_state(false);
  }
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
  if (step.from != Motion::MOTION_STOP && motion != step.from)
    this->publish_run_stats_(step.from);
#endif

#ifdef USE_CURRENT_BASED_MALFUNCTION_TRIGGER
  if (step.event == Event::EVENT_MALFUNCTION && this->on_malfunction_ != nullptr)
    this->on_malfunction_();
#endif
  if (step.event == Event::EVENT_BLOCKED && command_count == this->command_count_ && this->actuator_.can_roll_back()) {
    this->set_timeout(ROLLBACK_TIMEOUT_ID, ROLLBACK_DELAY_MS, [this]() {
      ESP_LOGD(TAG, "'%s' - Rollback", LOG_STR_ARG(this->get_log_name()));
      this->apply_(this->actuator_.rollback(now()));
    });
  }

#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  if (step.calibration != Calibration::CALIBRATION_NONE)
    this->on_calibration_(step, command_count);
#endif

  // Before setup() (a command from on_boot) the loop stays as it is: disable_loop() would skip setup().
  if (this->is_ready()) {
    if (this->actuator_.motion() == Motion::MOTION_STOP) {
      this->disable_loop();
    } else {
      this->enable_loop();
    }
  }
  this->apply_depth_--;
}

#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
void CurrentBasedValve::publish_run_stats_(Motion direction) {
  // A copy: an automation on one of these sensors may send a command that ends a run and replaces last_run().
  const RunStats run = this->actuator_.last_run();
  const bool opening = direction == Motion::MOTION_OPEN;
  if (run.full_run_ms != 0) {
    sensor::Sensor *run_time = opening ? this->open_run_time_sensor_ : this->close_run_time_sensor_;
    PUBLISH_STATE(run_time, run.full_run_ms / 1e3f);
  }
  if (!std::isnan(run.average)) {
    sensor::Sensor *average = opening ? this->open_average_current_sensor_ : this->close_average_current_sensor_;
    sensor::Sensor *peak = opening ? this->open_peak_current_sensor_ : this->close_peak_current_sensor_;
    PUBLISH_STATE(average, run.average);
    PUBLISH_STATE(peak, run.peak);
  }
}
#endif

void CurrentBasedValve::sync_state_() {
  this->position = this->actuator_.position();
  switch (this->actuator_.motion()) {
    case Motion::MOTION_OPEN:
      this->current_operation = VALVE_OPERATION_OPENING;
      break;
    case Motion::MOTION_CLOSE:
      this->current_operation = VALVE_OPERATION_CLOSING;
      break;
    case Motion::MOTION_STOP:
      this->current_operation = VALVE_OPERATION_IDLE;
      break;
  }
}

void CurrentBasedValve::fire_motion_(Motion motion) {
  switch (motion) {
    case Motion::MOTION_OPEN:
      this->fire_(this->open_action_);
      break;
    case Motion::MOTION_CLOSE:
      this->fire_(this->close_action_);
      break;
    case Motion::MOTION_STOP:
      this->fire_(this->stop_action_);
      break;
  }
}

void CurrentBasedValve::fire_(TriggerTarget<> action) {
  // As in the cover: a new command ends the actions still running from the previous one. Stop actions should
  // therefore switch the relays without delays.
  this->prev_command_action_.stop_action();
  this->prev_command_action_ = action;
  this->fire_count_++;
  action.trigger();
}

void CurrentBasedValve::log_event_(const Step &step) {
  [[maybe_unused]] const bool opening = step.from == Motion::MOTION_OPEN;
  switch (step.event) {
    case Event::EVENT_OPEN_REACHED:
    case Event::EVENT_CLOSED_REACHED:
      ESP_LOGD(TAG, "'%s' - %s position reached after %.1fs", LOG_STR_ARG(this->get_log_name()),
               step.event == Event::EVENT_OPEN_REACHED ? LOG_STR_LITERAL("Open") : LOG_STR_LITERAL("Close"),
               step.run_ms / 1e3f);
      break;
    case Event::EVENT_BLOCKED:
      ESP_LOGD(TAG, "'%s' - Obstacle detected during %s", LOG_STR_ARG(this->get_log_name()),
               opening ? LOG_STR_LITERAL("opening") : LOG_STR_LITERAL("closing"));
      break;
    case Event::EVENT_MALFUNCTION:
      ESP_LOGW(TAG, "'%s' - Malfunction during %s: current flows in the %s circuit", LOG_STR_ARG(this->get_log_name()),
               opening ? LOG_STR_LITERAL("opening") : LOG_STR_LITERAL("closing"),
               opening ? LOG_STR_LITERAL("close") : LOG_STR_LITERAL("open"));
      break;
    case Event::EVENT_MAX_DURATION:
      ESP_LOGD(TAG, "'%s' - Max duration reached", LOG_STR_ARG(this->get_log_name()));
      break;
    case Event::EVENT_END_NOT_DETECTED:
      ESP_LOGW(TAG, "'%s' - Max duration reached, current stayed above the moving threshold",
               LOG_STR_ARG(this->get_log_name()));
      break;
    case Event::EVENT_NO_READING:
      ESP_LOGW(TAG,
               "'%s' - No current reading during %s (missing, or none for %.1fs: is sensor_timeout longer than the "
               "sensor's update interval?), stopped",
               LOG_STR_ARG(this->get_log_name()), opening ? LOG_STR_LITERAL("opening") : LOG_STR_LITERAL("closing"),
               this->actuator_.get_sensor_timeout() / 1e3f);
      break;
    case Event::EVENT_NONE:
    case Event::EVENT_TARGET_REACHED:
      break;
  }
}

#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
void CurrentBasedValve::calibrate() {
  this->command_count_++;
  this->cancel_timeout(ROLLBACK_TIMEOUT_ID);
  this->cancel_timeout(CALIBRATION_TIMEOUT_ID);
  ESP_LOGI(TAG, "'%s' - Calibration started", LOG_STR_ARG(this->get_log_name()));
  this->apply_(this->actuator_.calibrate(now()));
}

void CurrentBasedValve::load_calibration_() {
  auto &a = this->actuator_;
  // The configured run times are part of the key: after a change of them (a changed actuator or setup) the measured
  // ones no longer apply and are not found.
  const uint32_t close_ms = a.get_configured_close_duration();
  const uint32_t key =
      CALIBRATION_PREF_VERSION ^ a.get_configured_open_duration() ^ ((close_ms << 16) | (close_ms >> 16));
  this->calibration_pref_ = this->make_entity_preference<LearnedRunTimes>(key, true);
  LearnedRunTimes learned;
  if (!this->calibration_pref_.load(&learned))
    return;
  if (!a.accepts_run_time(learned.open_ms, Motion::MOTION_OPEN) ||
      !a.accepts_run_time(learned.close_ms, Motion::MOTION_CLOSE)) {
    ESP_LOGW(TAG, "'%s' - Measured run times %.1fs and %.1fs no longer fit max_duration, using the configured ones",
             LOG_STR_ARG(this->get_log_name()), learned.open_ms / 1e3f, learned.close_ms / 1e3f);
    return;
  }
  a.use_run_times(learned.open_ms, learned.close_ms);
  this->calibrated_ = true;
}

void CurrentBasedValve::on_calibration_(const Step &step, uint8_t command_count) {
  switch (step.calibration) {
    case Calibration::CALIBRATION_NONE:
      return;
    case Calibration::CALIBRATION_ABORTED:
      ESP_LOGW(TAG, "'%s' - Calibration aborted by the event above, run times unchanged",
               LOG_STR_ARG(this->get_log_name()));
      return;
    case Calibration::CALIBRATION_NOT_MOVED:
      ESP_LOGW(TAG,
               "'%s' - Calibration aborted: the current never rose above the moving threshold, run times unchanged",
               LOG_STR_ARG(this->get_log_name()));
      return;
    case Calibration::CALIBRATION_OUT_OF_RANGE:
      ESP_LOGW(TAG,
               "'%s' - Calibration aborted: run time of %.1fs is under half the configured one or too close to "
               "max_duration, run times unchanged",
               LOG_STR_ARG(this->get_log_name()), step.run_ms / 1e3f);
      return;
    case Calibration::CALIBRATION_NEXT_RUN:
      break;
    case Calibration::CALIBRATION_DONE: {
      const LearnedRunTimes learned{this->actuator_.get_open_duration(), this->actuator_.get_close_duration()};
      this->calibration_pref_.save(&learned);
      this->calibrated_ = true;
      ESP_LOGI(TAG, "'%s' - Calibrated: open duration %.1fs, close duration %.1fs", LOG_STR_ARG(this->get_log_name()),
               learned.open_ms / 1e3f, learned.close_ms / 1e3f);
      break;
    }
  }
  // A command from a trigger or callback in between has ended the calibration.
  if (command_count == this->command_count_) {
    this->set_timeout(CALIBRATION_TIMEOUT_ID, CALIBRATION_PAUSE_MS,
                      [this]() { this->apply_(this->actuator_.calibration_next(now())); });
  }
}
#endif

void CurrentBasedValve::dump_config() {
  const auto &a = this->actuator_;
  LOG_VALVE("", "Current Based Valve", this);
  LOG_SENSOR("  ", "Open Sensor", this->open_sensor_);
  LOG_SENSOR("  ", "Close Sensor", this->close_sensor_);
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
  LOG_SENSOR("  ", "Open Run Time", this->open_run_time_sensor_);
  LOG_SENSOR("  ", "Close Run Time", this->close_run_time_sensor_);
  LOG_SENSOR("  ", "Open Average Current", this->open_average_current_sensor_);
  LOG_SENSOR("  ", "Open Peak Current", this->open_peak_current_sensor_);
  LOG_SENSOR("  ", "Close Average Current", this->close_average_current_sensor_);
  LOG_SENSOR("  ", "Close Peak Current", this->close_peak_current_sensor_);
#endif
  ESP_LOGCONFIG(TAG,
                "  Open moving current threshold: %.3fA\n"
                "  Close moving current threshold: %.3fA\n"
                "  Open duration: %.1fs\n"
                "  Close duration: %.1fs\n"
                "  Obstacle rollback: %.1f%%\n"
                "  Start sensing delay: %.1fs\n"
                "  Max duration: %.1fs\n"
                "  Sensor timeout: %.1fs\n"
                "  End confirm time: %.1fs\n"
                "  Malfunction detection: %s",
                a.get_open_moving_current_threshold(), a.get_close_moving_current_threshold(),
                a.get_open_duration() / 1e3f, a.get_close_duration() / 1e3f, a.get_obstacle_rollback() * 100,
                a.get_start_sensing_delay() / 1e3f, a.get_max_duration() / 1e3f, a.get_sensor_timeout() / 1e3f,
                a.get_end_confirm_time() / 1e3f, YESNO(a.get_malfunction_detection()));
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
  ESP_LOGCONFIG(TAG, "  Run times: %s",
                this->calibrated_ ? LOG_STR_LITERAL("measured by calibration") : LOG_STR_LITERAL("as configured"));
#endif
  if (a.get_open_obstacle_current_threshold() != FLT_MAX) {
    ESP_LOGCONFIG(TAG, "  Open obstacle current threshold: %.3fA", a.get_open_obstacle_current_threshold());
  }
  if (a.get_close_obstacle_current_threshold() != FLT_MAX) {
    ESP_LOGCONFIG(TAG, "  Close obstacle current threshold: %.3fA", a.get_close_obstacle_current_threshold());
  }
}

}  // namespace esphome::current_based
