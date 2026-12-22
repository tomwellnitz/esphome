#include "current_based_actuator.h"

#include <algorithm>
#include <cmath>

namespace esphome::current_based {

static constexpr float POSITION_OPEN = 1.0f;
static constexpr float POSITION_CLOSED = 0.0f;
/// Commands closer than this to the current position do not start a run.
static constexpr float POSITION_TOLERANCE = 0.01f;
/// Limits of the run-time estimate. Only the current confirms an end position: otherwise the valve would report
/// "open" or "closed" (and fire on_open/on_closed) while the motor still runs towards the end switch.
static constexpr float ESTIMATE_MIN = 0.01f;
static constexpr float ESTIMATE_MAX = 0.99f;
/// Interval for publishing the position while moving.
static constexpr uint32_t PROGRESS_INTERVAL_MS = 1000;

static float clamp_position(float position) { return std::min(std::max(position, POSITION_CLOSED), POSITION_OPEN); }

static bool is_end_position(float position) { return position == POSITION_OPEN || position == POSITION_CLOSED; }

void CurrentBasedActuator::set_position(float position) {
  // A restored state may hold NaN; std::min/std::max would pass it on.
  this->position_ = std::isnan(position) ? 0.5f : clamp_position(position);
  this->end_confirmed_ = false;
}

Step CurrentBasedActuator::stop(uint32_t now) {
  this->rolled_back_ = false;
  Step step{this->motion_};
  step.run_ms = now - this->start_time_;
  this->start_(now, Motion::MOTION_STOP);
  step.publish = Publish::PUBLISH_STATE;
  return step;
}

Step CurrentBasedActuator::toggle(uint32_t now) {
  if (this->motion_ != Motion::MOTION_STOP)
    return this->stop(now);
  this->rolled_back_ = false;
  Step step{this->motion_};
  if (this->position_ == POSITION_CLOSED || this->last_motion_ == Motion::MOTION_CLOSE) {
    this->target_ = POSITION_OPEN;
    this->start_(now, Motion::MOTION_OPEN);
  } else {
    this->target_ = POSITION_CLOSED;
    this->start_(now, Motion::MOTION_CLOSE);
  }
  return step;
}

Step CurrentBasedActuator::move_to(uint32_t now, float target) {
  this->rolled_back_ = false;
  target = clamp_position(target);
  this->recompute_position_(now);
  const bool end = is_end_position(target);
  if (std::fabs(this->position_ - target) < POSITION_TOLERANCE) {
    if (!end) {
      // Already there. While moving, a command to the current position means: stay here.
      if (this->motion_ != Motion::MOTION_STOP)
        return this->stop(now);
      return Step{this->motion_};
    }
    // An end position counts as reached only when the current confirmed it. Otherwise drive into the end switch:
    // that is what corrects a drifted or restored position.
    if (this->motion_ == Motion::MOTION_STOP && this->end_confirmed_)
      return Step{this->motion_};
  }
  Step step{this->motion_};
  this->target_ = target;
  Motion motion;
  if (end) {
    motion = target == POSITION_OPEN ? Motion::MOTION_OPEN : Motion::MOTION_CLOSE;
  } else {
    motion = target < this->position_ ? Motion::MOTION_CLOSE : Motion::MOTION_OPEN;
  }
  this->start_(now, motion);
  return step;
}

Step CurrentBasedActuator::rollback(uint32_t now) {
  if (this->motion_ != Motion::MOTION_STOP || !this->can_roll_back())
    return Step{this->motion_};
  // Only once: if the way back is blocked too, the valve stays where it is instead of reversing again and again.
  this->rolled_back_ = true;
  Step step{this->motion_};
  if (this->last_motion_ == Motion::MOTION_OPEN) {
    this->target_ = clamp_position(this->position_ - this->obstacle_rollback_);
    this->start_(now, Motion::MOTION_CLOSE);
  } else {
    this->target_ = clamp_position(this->position_ + this->obstacle_rollback_);
    this->start_(now, Motion::MOTION_OPEN);
  }
  return step;
}

Step CurrentBasedActuator::loop(uint32_t now, Reading open, Reading close) {
  Step step{this->motion_};
  if (this->motion_ == Motion::MOTION_STOP)
    return step;

  const bool opening = this->motion_ == Motion::MOTION_OPEN;
  const Reading &reading = opening ? open : close;
  const Reading &other = opening ? close : open;
  const float moving = opening ? this->open_moving_ : this->close_moving_;
  const float obstacle = opening ? this->open_obstacle_ : this->close_obstacle_;
  const float other_moving = opening ? this->close_moving_ : this->open_moving_;
  const uint32_t run_ms = now - this->start_time_;

  // The current is only judged after start_sensing_delay, and only by readings taken after it: an older reading may
  // be from before the run (or idle), and the inrush current may exceed the obstacle threshold.
  if (run_ms > this->start_sensing_delay_) {
    if (this->malfunction_detection_ && this->counts_(other, now) && other.value > other_moving) {
      step.event = Event::EVENT_MALFUNCTION;
    } else if (!this->counts_(reading, now)) {
      // No reading since the delay ended: a slow sensor may still deliver one, a stuck one does not.
      if (run_ms - this->start_sensing_delay_ > this->sensor_timeout_)
        step.event = Event::EVENT_NO_READING;
    } else if (std::isnan(reading.value) || now - reading.time > this->sensor_timeout_) {
      step.event = Event::EVENT_NO_READING;
    } else {
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
      this->add_to_stats_(reading, moving);
#endif
      if (reading.value > obstacle) {
        step.event = Event::EVENT_BLOCKED;
      } else if (reading.value > moving) {
        this->current_low_ = false;
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
        this->motor_ran_ = true;
#endif
      } else {
        // The current fell. It has to stay low for end_confirm_time: a short dip is not the end switch.
        if (!this->current_low_) {
          this->current_low_ = true;
          this->low_since_ = reading.time;
        }
        if (now - this->low_since_ >= this->end_confirm_time_) {
          step.event = opening ? Event::EVENT_OPEN_REACHED : Event::EVENT_CLOSED_REACHED;
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
          if (this->full_run_)
            this->full_run_ms_ = this->low_since_ - this->start_time_;
#endif
        }
      }
    }
  }
  if (step.event == Event::EVENT_NONE && run_ms > this->max_duration_) {
    this->recompute_position_(now);
    // Towards an end position the run time is used up but the current never fell (moving threshold too low, or no
    // end switch). The run time says the end is reached; take it as confirmed, so a repeated command to this end
    // does not run the motor for max_duration again and again.
    const bool towards_end = opening ? this->target_ == POSITION_OPEN : this->target_ == POSITION_CLOSED;
    const bool estimate_at_end = opening ? this->position_ >= ESTIMATE_MAX : this->position_ <= ESTIMATE_MIN;
    step.event = towards_end && estimate_at_end ? Event::EVENT_END_NOT_DETECTED : Event::EVENT_MAX_DURATION;
  }

  if (step.event == Event::EVENT_NONE) {
    this->recompute_position_(now);
    if (this->is_at_target_())
      step.event = Event::EVENT_TARGET_REACHED;
  }

  if (step.event != Event::EVENT_NONE) {
    step.run_ms = run_ms;
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
    const uint32_t end_ms = this->low_since_ - this->start_time_;  // only meaningful for an end position reached
#endif
    this->start_(now, Motion::MOTION_STOP);
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
    this->end_measured_ = step.event == Event::EVENT_OPEN_REACHED || step.event == Event::EVENT_CLOSED_REACHED;
#endif
    if (step.event == Event::EVENT_OPEN_REACHED) {
      this->position_ = POSITION_OPEN;
      this->end_confirmed_ = true;
    } else if (step.event == Event::EVENT_CLOSED_REACHED) {
      this->position_ = POSITION_CLOSED;
      this->end_confirmed_ = true;
    } else if (step.event == Event::EVENT_END_NOT_DETECTED) {
      this->position_ = opening ? POSITION_OPEN : POSITION_CLOSED;
      this->end_confirmed_ = true;
    }
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
    this->calibration_step_(step, end_ms);
#endif
    step.publish = Publish::PUBLISH_STATE;
    return step;
  }

  if (now - this->last_publish_time_ > PROGRESS_INTERVAL_MS) {
    this->last_publish_time_ = now;
    step.publish = Publish::PUBLISH_PROGRESS;
  }
  return step;
}

void CurrentBasedActuator::start_(uint32_t now, Motion motion) {
  if (motion == this->motion_)
    return;
  this->recompute_position_(now);
#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
  if (this->motion_ != Motion::MOTION_STOP) {
    const float average = this->stats_count_ > 0 ? this->stats_sum_ / static_cast<float>(this->stats_count_) : NAN;
    this->last_run_ = RunStats{average, this->stats_peak_, this->full_run_ms_};
  }
  if (motion != Motion::MOTION_STOP) {
    const float from_end = motion == Motion::MOTION_OPEN ? POSITION_CLOSED : POSITION_OPEN;
    this->full_run_ = this->end_confirmed_ && this->end_measured_ && this->position_ == from_end;
    this->full_run_ms_ = 0;
    this->stats_sum_ = 0.0f;
    this->stats_peak_ = NAN;
    this->stats_count_ = 0;
    this->stats_last_time_ = now;
  }
#endif
  if (motion != Motion::MOTION_STOP) {
#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
    this->motor_ran_ = false;
#endif
    this->last_motion_ = motion;
    this->end_confirmed_ = false;
  }
  this->motion_ = motion;
  this->current_low_ = false;
  this->start_time_ = now;
  this->last_recompute_time_ = now;
  this->last_publish_time_ = now;
}

void CurrentBasedActuator::recompute_position_(uint32_t now) {
  float direction = 0.0f;
  uint32_t duration = 0;
  switch (this->motion_) {
    case Motion::MOTION_OPEN:
      direction = 1.0f;
      duration = this->open_duration_;
      break;
    case Motion::MOTION_CLOSE:
      direction = -1.0f;
      duration = this->close_duration_;
      break;
    case Motion::MOTION_STOP:
      return;
  }
  const uint32_t elapsed = now - this->last_recompute_time_;
  this->last_recompute_time_ = now;
  if (duration == 0)
    return;
  const float position = this->position_ + direction * static_cast<float>(elapsed) / static_cast<float>(duration);
  // Limit only towards the end the valve moves to; a run from an end position starts exactly there.
  this->position_ = direction > 0.0f ? std::min(clamp_position(position), ESTIMATE_MAX)
                                     : std::max(clamp_position(position), ESTIMATE_MIN);
}

bool CurrentBasedActuator::counts_(const Reading &reading, uint32_t now) const {
  // Taken during this run, after start_sensing_delay. Unsigned differences, so a millis() overflow does not matter;
  // only a reading exactly a multiple of 49.7 days old would look new again.
  const uint32_t taken_at = reading.time - this->start_time_;
  return taken_at <= now - this->start_time_ && taken_at > this->start_sensing_delay_;
}

#ifdef USE_CURRENT_BASED_VALVE_RUN_STATS
void CurrentBasedActuator::add_to_stats_(const Reading &reading, float moving) {
  // Only readings of the running motor, each once: loop() may judge the same reading several times.
  if (!(reading.value > moving) || reading.time == this->stats_last_time_)
    return;
  this->stats_last_time_ = reading.time;
  this->stats_sum_ += reading.value;
  this->stats_count_++;
  if (std::isnan(this->stats_peak_) || reading.value > this->stats_peak_)
    this->stats_peak_ = reading.value;
}
#endif

#ifdef USE_CURRENT_BASED_VALVE_CALIBRATION
Step CurrentBasedActuator::calibrate(uint32_t now) {
  this->recompute_position_(now);
  // While moving, return to where the running command was going.
  this->return_to_target_ = this->motion_ != Motion::MOTION_STOP;
  this->return_position_ = this->return_to_target_ ? this->target_ : this->position_;
  // Always drive into the closed end first, even if it looks reached: an end assumed after max_duration is not one.
  this->calibration_phase_ = Phase::PHASE_TO_CLOSED;
  this->end_confirmed_ = false;
  return this->move_to(now, POSITION_CLOSED);
}

Step CurrentBasedActuator::calibration_next(uint32_t now) {
  if (this->motion_ != Motion::MOTION_STOP)
    return Step{this->motion_};
  switch (this->calibration_phase_) {
    case Phase::PHASE_OPENING:
      return this->move_to(now, POSITION_OPEN);
    case Phase::PHASE_CLOSING:
      return this->move_to(now, POSITION_CLOSED);
    case Phase::PHASE_RETURNING:
      this->calibration_phase_ = Phase::PHASE_IDLE;
      return this->move_to(now, this->return_position_);
    case Phase::PHASE_IDLE:
    case Phase::PHASE_TO_CLOSED:
      break;
  }
  return Step{this->motion_};
}

void CurrentBasedActuator::set_restored_position(float position) {
  if (this->calibrating() && !this->return_to_target_ && !std::isnan(position))
    this->return_position_ = clamp_position(position);
}

bool CurrentBasedActuator::cancel_calibration() {
  const bool running = this->calibrating();
  this->calibration_phase_ = Phase::PHASE_IDLE;
  return running;
}

void CurrentBasedActuator::calibration_step_(Step &step, uint32_t end_ms) {
  if (!this->calibrating())
    return;
  // A timed run must have moved the motor: a current that is low from the start (relay or motor fault) would
  // otherwise look like an end position reached at once. The closing run before them may start at the end.
  const Phase phase = this->calibration_phase_;
  if (phase == Phase::PHASE_TO_CLOSED && step.event == Event::EVENT_CLOSED_REACHED) {
    this->calibration_phase_ = Phase::PHASE_OPENING;
    step.calibration = Calibration::CALIBRATION_NEXT_RUN;
  } else if ((phase == Phase::PHASE_OPENING && step.event == Event::EVENT_OPEN_REACHED) ||
             (phase == Phase::PHASE_CLOSING && step.event == Event::EVENT_CLOSED_REACHED)) {
    const bool opening = phase == Phase::PHASE_OPENING;
    if (!this->motor_ran_) {
      step.calibration = Calibration::CALIBRATION_NOT_MOVED;
    } else if (!this->accepts_run_time(end_ms, opening ? Motion::MOTION_OPEN : Motion::MOTION_CLOSE)) {
      step.calibration = Calibration::CALIBRATION_OUT_OF_RANGE;
      step.run_ms = end_ms;
    } else if (opening) {
      this->learned_open_ms_ = end_ms;
      this->calibration_phase_ = Phase::PHASE_CLOSING;
      step.calibration = Calibration::CALIBRATION_NEXT_RUN;
    } else {
      this->open_duration_ = this->learned_open_ms_;
      this->close_duration_ = end_ms;
      this->calibration_phase_ = Phase::PHASE_RETURNING;
      step.calibration = Calibration::CALIBRATION_DONE;
    }
  } else {
    step.calibration = Calibration::CALIBRATION_ABORTED;
  }
  if (step.calibration != Calibration::CALIBRATION_NEXT_RUN && step.calibration != Calibration::CALIBRATION_DONE)
    this->calibration_phase_ = Phase::PHASE_IDLE;
}
#endif

bool CurrentBasedActuator::is_at_target_() const {
  // End positions are only reached by the current falling (handled in loop()), never by the run time alone.
  switch (this->motion_) {
    case Motion::MOTION_OPEN:
      return this->target_ != POSITION_OPEN && this->position_ >= this->target_;
    case Motion::MOTION_CLOSE:
      return this->target_ != POSITION_CLOSED && this->position_ <= this->target_;
    case Motion::MOTION_STOP:
      return true;
  }
  return true;
}

}  // namespace esphome::current_based
