

#include <ros/package.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include "trajectory_planner/SetPlannerMode.h"
// YAML config support
#include <dynamic_reconfigure/Config.h>
#include <dynamic_reconfigure/DoubleParameter.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <map>

class PlannerModeHandler {
 public:
  PlannerModeHandler(ros::NodeHandle& nh) : nh_(nh) {
    mode_service_ = nh_.advertiseService("/planner/set_mode", &PlannerModeHandler::setModeCallback, this);
    mode_pub_ = nh_.advertise<std_msgs::String>("/planner/current_mode", 1, true);
    current_mode_ = "strict";
    loadParamsFromConfig();
    publishMode();
  }

  // mode_params_: mode_name -> service_name -> param_name -> value (double or bool)
  struct ParamValue {
    enum Type { DOUBLE, BOOL } type;
    double double_value;
    bool bool_value;
    ParamValue() : type(DOUBLE), double_value(0.0), bool_value(false) {}
    ParamValue(double v) : type(DOUBLE), double_value(v), bool_value(false) {}
    ParamValue(bool v) : type(BOOL), double_value(0.0), bool_value(v) {}
  };
  std::map<std::string, std::map<std::string, std::map<std::string, ParamValue>>> mode_params_;

  // Recursively parse YAML node and fill service_map
  void parseYamlParams(const YAML::Node& node, const std::string& base_service,
                       std::map<std::string, std::map<std::string, ParamValue>>& service_map) {
    std::map<std::string, ParamValue> params;
    for (const auto& param : node) {
      std::string key = param.first.as<std::string>();
      if (param.second.IsScalar()) {
        if (param.second.Tag() == "!!bool" || param.second.as<std::string>() == "true" ||
            param.second.as<std::string>() == "false") {
          params[key] = ParamValue(param.second.as<bool>());
        } else {
          try {
            params[key] = ParamValue(param.second.as<double>());
          } catch (...) {
            // fallback to string, but not used in dynamic_reconfigure here
          }
        }
      } else if (param.second.IsMap()) {
        // Nested group: recurse
        std::string nested_service = base_service.empty() ? key : base_service + "/" + key;
        parseYamlParams(param.second, nested_service, service_map);
      }
    }
    if (!params.empty() && !base_service.empty()) {
      service_map[base_service] = params;
    }
  }

  void loadParamsFromConfig() {
    std::string config_path = ros::package::getPath("trajectory_planner") + "/config/planner_modes.yaml";
    YAML::Node config = YAML::LoadFile(config_path);
    for (const auto& mode : config) {
      std::string mode_name = mode.first.as<std::string>();
      std::map<std::string, std::map<std::string, ParamValue>> service_map;
      for (const auto& service : mode.second) {
        std::string service_name = service.first.as<std::string>();
        parseYamlParams(service.second, service_name, service_map);
      }
      mode_params_[mode_name] = service_map;
    }
  }

 private:
  ros::NodeHandle nh_;
  ros::ServiceServer mode_service_;
  ros::Publisher mode_pub_;
  std::string current_mode_;

  void publishMode() {
    std_msgs::String msg;
    msg.data = current_mode_;
    mode_pub_.publish(msg);
  }

  bool setModeCallback(trajectory_planner::SetPlannerMode::Request& req,
                       trajectory_planner::SetPlannerMode::Response& res) {
    std::string requested_mode = req.mode_name;
    if (mode_params_.count(requested_mode)) {
      current_mode_ = requested_mode;
      bool success = setPlannerParams(requested_mode);
      if (success) {
        publishMode();
        res.success = true;
        res.message = "Mode set to " + requested_mode;
      } else {
        res.success = false;
        res.message = "Failed to set parameters: node/service not found or call failed.";
      }
    } else {
      res.success = false;
      res.message = "Mode not found: " + requested_mode;
    }
    return true;
  }

  bool setPlannerParams(const std::string& mode) {
    for (const auto& service_entry : mode_params_[mode]) {
      const std::string& service_name = service_entry.first;
      const auto& params = service_entry.second;
      dynamic_reconfigure::ReconfigureRequest req;
      dynamic_reconfigure::ReconfigureResponse resp;
      for (const auto& kv : params) {
        if (kv.second.type == ParamValue::DOUBLE) {
          dynamic_reconfigure::DoubleParameter param;
          param.name = kv.first;
          param.value = kv.second.double_value;
          req.config.doubles.push_back(param);
        } else if (kv.second.type == ParamValue::BOOL) {
          dynamic_reconfigure::BoolParameter param;
          param.name = kv.first;
          param.value = kv.second.bool_value;
          req.config.bools.push_back(param);
        }
      }
      std::string full_service = "/" + service_name + "/set_parameters";
      if (!ros::service::exists(full_service, true)) {
        ROS_ERROR_STREAM("Service not available: " << full_service);
        return false;
      }
      if (!ros::service::call(full_service, req, resp)) {
        ROS_ERROR_STREAM("Service call failed: " << full_service);
        return false;
      }
    }
    return true;
  }
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "planner_mode_handler_node");
  ros::NodeHandle nh;
  PlannerModeHandler handler(nh);
  ros::spin();
  return 0;
}
