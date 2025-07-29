#ifndef PLANNING_PLANNER_MODE_HANDLER_NODE_H
#define PLANNING_PLANNER_MODE_HANDLER_NODE_H

#include <communication/SetPlannerMode.h>
#include <dynamic_reconfigure/Config.h>
#include <dynamic_reconfigure/DoubleParameter.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <yaml-cpp/yaml.h>
#include <map>
#include <string>

// Handles planner mode changes by loading parameters from YAML and calling dynamic_reconfigure services
class PlannerModeHandler {
 public:
  // Constructor sets up service, publisher, and loads initial configuration
  PlannerModeHandler(ros::NodeHandle& nh);

  // Request callback for mode changes
  bool setModeCallback(communication::SetPlannerMode::Request& req, communication::SetPlannerMode::Response& res);

 private:
  // Internal representation of a parameter value
  struct ParamValue {
    enum Type { DOUBLE, BOOL } type;
    double double_value;
    bool bool_value;
    ParamValue() : type(DOUBLE), double_value(0.0), bool_value(false) {}
    ParamValue(double v) : type(DOUBLE), double_value(v), bool_value(false) {}
    ParamValue(bool v) : type(BOOL), double_value(0.0), bool_value(v) {}
  };

  // Recursive helper to parse YAML node into service parameter map
  void parseYamlParams(const YAML::Node& node, const std::string& base_service,
                       std::map<std::string, std::map<std::string, ParamValue>>& service_map);

  // Load planner mode parameters from config file
  void loadParamsFromConfig();

  // Publish current mode string
  void publishMode();

  // Apply parameters for a given mode via dynamic_reconfigure
  bool setPlannerParams(const std::string& mode);

  ros::NodeHandle nh_;
  ros::ServiceServer mode_service_;
  ros::Publisher mode_pub_;
  std::string current_mode_;
  // mode_name -> (service_name -> (param_name -> value))
  std::map<std::string, std::map<std::string, std::map<std::string, ParamValue>>> mode_params_;
};

#endif  // PLANNING_PLANNER_MODE_HANDLER_NODE_H
