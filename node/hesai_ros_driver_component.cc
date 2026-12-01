/************************************************************************************************
  Composable ROS 2 node for the Hesai lidar driver. Same config file as hesai_ros_driver_node,
  given by the config_path parameter; the first entry of its "lidar" list is driven, publishing
  on this node so that it can share a container (and intra-process transport) with consumers.
************************************************************************************************/
#include <memory>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "manager/source_driver_ros2.hpp"

namespace hesai_ros_driver
{

class HesaiRosDriverComponent : public rclcpp::Node
{
public:
  explicit HesaiRosDriverComponent(const rclcpp::NodeOptions& options)
  : rclcpp::Node("hesai_ros_driver_node", options)
  {
    const std::string config_path = declare_parameter<std::string>("config_path", "");
    YAML::Node config;
    try {
      config = YAML::LoadFile(config_path);
    } catch (const std::exception& e) {
      throw std::runtime_error("Could not load Hesai config '" + config_path + "': " + e.what());
    }
    const YAML::Node lidars = config["lidar"];
    if (!lidars || lidars.size() == 0) {
      throw std::runtime_error("Hesai config '" + config_path + "' has no lidar entry");
    }

    driver_ = std::make_shared<SourceDriver>(SourceType::DATA_FROM_LIDAR);
    // Non-owning: the driver publishes through this node, which outlives it
    driver_->UseNode(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*) {}));
    driver_->Init(lidars[0]);
    driver_->Start();
  }

  ~HesaiRosDriverComponent() override
  {
    driver_->Stop();
  }

private:
  std::shared_ptr<SourceDriver> driver_;
};

}  // namespace hesai_ros_driver

RCLCPP_COMPONENTS_REGISTER_NODE(hesai_ros_driver::HesaiRosDriverComponent)
