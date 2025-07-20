#ifndef CONTROL_PID_H_
#define CONTROL_PID_H_

#include <ros/ros.h>

namespace control {

class PID {
 public:
  PID(double kp, double ki, double kd, double min_output = -1e9, double max_output = 1e9);
  void setGains(double kp, double ki, double kd);
  void setOutputLimits(double min_output, double max_output);
  void reset();
  double compute(double setpoint, double measurement, double dt);

 private:
  double kp_;
  double ki_;
  double kd_;
  double min_output_;
  double max_output_;
  double prev_error_;
  double integral_;
  bool first_run_;
};

}  // namespace control

#endif  // CONTROL_PID_H_
