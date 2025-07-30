// Include the header defining PlannerModeHandler
#include "planning/planner_mode_handler_node.h"
#include <dynamic_reconfigure/Config.h>
#include <dynamic_reconfigure/DoubleParameter.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <yaml-cpp/yaml.h>
#include <fstream>

// Constructor: initialize service and publisher
PlannerModeHandler::PlannerModeHandler(ros::NodeHandle& nh) : nh_(nh) {
  mode_service_ = nh_.advertiseService("/planning/set_mode", &PlannerModeHandler::setModeCallback, this);
  mode_pub_ = nh_.advertise<std_msgs::String>("/planning/current_mode", 1, true);
  current_mode_ = "strict";
  loadParamsFromConfig();
  publishMode();
}

// Recursive YAML parsing
void PlannerModeHandler::parseYamlParams(const YAML::Node& node, const std::string& base_service,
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
          // fallback not used here
        }
      }
    } else if (param.second.IsMap()) {
      std::string nested = base_service.empty() ? key : base_service + "/" + key;
      parseYamlParams(param.second, nested, service_map);
    }
  }
  if (!params.empty() && !base_service.empty()) {
    service_map[base_service] = params;
  }
}

// Load mode parameters from config
void PlannerModeHandler::loadParamsFromConfig() {
  std::string config_path = ros::package::getPath("planning") + "/config/planner_modes.yaml";
  YAML::Node config = YAML::LoadFile(config_path);
  for (const auto& mode : config) {
    std::string mode_name = mode.first.as<std::string>();
    std::map<std::string, std::map<std::string, ParamValue>> service_map;
    for (const auto& svc : mode.second) {
      parseYamlParams(svc.second, svc.first.as<std::string>(), service_map);
    }
    mode_params_[mode_name] = service_map;
  }
}

// Publish current mode
void PlannerModeHandler::publishMode() {
  std_msgs::String msg;
  msg.data = current_mode_;
  mode_pub_.publish(msg);
}

// Service callback
bool PlannerModeHandler::setModeCallback(communication::SetPlannerMode::Request& req,
                                         communication::SetPlannerMode::Response& res) {
  const std::string& requested = req.mode_name;
  if (mode_params_.count(requested)) {
    current_mode_ = requested;
    if (setPlannerParams(requested)) {
      publishMode();
      res.success = true;
      res.message = "Mode set to " + requested;
    } else {
      res.success = false;
      res.message = "Failed to set parameters.";
    }
  } else {
    res.success = false;
    res.message = "Mode not found: " + requested;
  }
  return true;
}

// Apply parameters via dynamic_reconfigure
bool PlannerModeHandler::setPlannerParams(const std::string& mode) {
  for (const auto& entry : mode_params_[mode]) {
    const std::string& service_name = entry.first;
    const auto& params = entry.second;
    dynamic_reconfigure::ReconfigureRequest req;
    dynamic_reconfigure::ReconfigureResponse resp;
    for (const auto& kv : params) {
      if (kv.second.type == ParamValue::DOUBLE) {
        dynamic_reconfigure::DoubleParameter p;
        p.name = kv.first;
        p.value = kv.second.double_value;
        req.config.doubles.push_back(p);
      } else {
        dynamic_reconfigure::BoolParameter p;
        p.name = kv.first;
        p.value = kv.second.bool_value;
        req.config.bools.push_back(p);
      }
    }
    std::string full = "/" + service_name + "/set_parameters";
    if (!ros::service::exists(full, true) || !ros::service::call(full, req, resp)) {
      ROS_ERROR_STREAM("Service failed: " << full);
      return false;
    }
  }
  return true;
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "planner_mode_handler_node");
  ros::NodeHandle nh;
  PlannerModeHandler handler(nh);
  ros::spin();
  return 0;
}
