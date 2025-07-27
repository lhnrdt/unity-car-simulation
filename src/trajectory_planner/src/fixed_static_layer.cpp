#include <costmap_2d/static_layer.h>
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>

namespace trajectory_planner {

class FixedStaticLayer : public costmap_2d::StaticLayer {
public:
  FixedStaticLayer() : costmap_2d::StaticLayer(), initialized_(false) {}

  // Initialize once, setting the initial map size
  virtual void onInitialize() override {
    StaticLayer::onInitialize();
    initialized_ = true;
    ROS_DEBUG("FixedStaticLayer: initial matchSize called in onInitialize");
  }

  // Only match size on first load; skip on subsequent updates
  virtual void matchSize() override {
    if (!initialized_) {
      StaticLayer::matchSize();
    } else {
      ROS_DEBUG("FixedStaticLayer: skipping matchSize on update, keeping fixed dimensions");
    }
  }
private:
  bool initialized_;
};

} // namespace trajectory_planner

// Export as plugin
PLUGINLIB_EXPORT_CLASS(trajectory_planner::FixedStaticLayer, costmap_2d::Layer)
