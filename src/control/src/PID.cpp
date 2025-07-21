#include "control/PID.h"
#include <algorithm>

namespace control {

PID::PID(double kp, double ki, double kd, double min_output, double max_output)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      min_output_(min_output),
      max_output_(max_output),
      prev_error_(0.0),
      integral_(0.0),
      first_run_(true) {}

void PID::setGains(double kp, double ki, double kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

void PID::setOutputLimits(double min_output, double max_output) {
  min_output_ = min_output;
  max_output_ = max_output;
}

void PID::reset() {
  prev_error_ = 0.0;
  integral_ = 0.0;
  first_run_ = true;
}

double PID::compute(double setpoint, double measurement, double dt) {
  double error = setpoint - measurement;
  if (first_run_) {
    prev_error_ = error;
    first_run_ = false;
  }
  // Update integral with safety check
  double integral_candidate = integral_ + error * dt;
  if (std::isnan(integral_candidate) || std::isinf(integral_candidate)) {
    ROS_WARN("PID: Integral term became NaN or Inf! Resetting integral. error=%.3f, dt=%.3f", error, dt);
    integral_ = 0.0;
  } else {
    integral_ = integral_candidate;
  }
  double derivative = (dt > 0.0) ? (error - prev_error_) / dt : 0.0;
  double output = kp_ * error + ki_ * integral_ + kd_ * derivative;
  output = std::max(min_output_, std::min(max_output_, output));
  prev_error_ = error;
  return output;
}

}  // namespace control
