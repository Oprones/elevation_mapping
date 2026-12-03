/*
 * elevation_mapping_node.cpp
 *
 *  Created on: Oct 3, 2013
 *      Author: Péter Fankhauser
 *   Institute: ETH Zurich, ANYbotics
 */

#include <algorithm>
#include <memory>

#include <message_logger/message_logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include "elevation_mapping/ElevationMapping.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<rclcpp::Node>("elevation_mapping", options);
  message_logger::log::attachToNode(node);

  elevation_mapping::ElevationMapping elevationMap(node);

  int numThreads = 1;
  if (!node->has_parameter("num_callback_threads")) {
    node->declare_parameter<int>("num_callback_threads", 1);
  }
  node->get_parameter("num_callback_threads", numThreads);

  rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(), static_cast<size_t>(std::max(1, numThreads)));
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
