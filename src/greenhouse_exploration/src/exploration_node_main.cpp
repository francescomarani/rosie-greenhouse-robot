#include <memory>

#include "greenhouse_exploration/exploration_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<greenhouse_exploration::ExplorationNode>());
  rclcpp::shutdown();
  return 0;
}
