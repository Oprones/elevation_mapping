/*
 *  InputSourcesTest.cpp
 *
 *  Created on: Oct 02, 2020
 *  Author: Magnus Gärtner
 *  Institute: ETH Zurich, ANYbotics
 */

#include "elevation_mapping/ElevationMapping.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace {

std::shared_ptr<rclcpp::Node> makeTestNode(const std::string& name,
                                           const std::vector<rclcpp::Parameter>& overrides = {}) {
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.automatically_declare_parameters_from_overrides(true);
  options.parameter_overrides(overrides);
  return std::make_shared<rclcpp::Node>(name, options);
}

void assertSuccessAndNumberOfSources(const std::string& inputConfiguration,
                                     const std::vector<rclcpp::Parameter>& overrides,
                                     bool successExpected,
                                     int numberOfExpectedInputSources) {
  auto node = makeTestNode("test_input_sources_" + inputConfiguration, overrides);
  elevation_mapping::InputSourceManager inputSourceManager(node);
  const bool success = inputSourceManager.configureFromRos(inputConfiguration);
  ASSERT_EQ(success, successExpected);
  ASSERT_EQ(inputSourceManager.getNumberOfSources(), numberOfExpectedInputSources);
}

}  // namespace

TEST(InputSources, SingleInputValid) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "single_valid",
      {
          {"single_valid.standard_single_input.type", "pointcloud"},
          {"single_valid.standard_single_input.topic", "/lidar/depth/points"},
          {"single_valid.standard_single_input.queue_size", 1},
          {"single_valid.standard_single_input.publish_on_update", true},
          {"single_valid.standard_single_input.sensor_processor.type", "perfect"},
      },
      true, 1);
}

TEST(InputSources, MultipleInputsValid) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "multiple_valid",
      {
          {"multiple_valid.input_1.type", "pointcloud"},
          {"multiple_valid.input_1.topic", "/lidar_1/depth/points"},
          {"multiple_valid.input_1.queue_size", 1},
          {"multiple_valid.input_1.publish_on_update", true},
          {"multiple_valid.input_1.sensor_processor.type", "perfect"},
          {"multiple_valid.input_2.type", "depthimage"},
          {"multiple_valid.input_2.topic", "/image/depth/image_rect_raw"},
          {"multiple_valid.input_2.queue_size", 1},
          {"multiple_valid.input_2.publish_on_update", false},
          {"multiple_valid.input_2.sensor_processor.type", "perfect"},
          {"multiple_valid.input_3.type", "pointcloud"},
          {"multiple_valid.input_3.topic", "/lidar_2/depth/points"},
          {"multiple_valid.input_3.queue_size", 5},
          {"multiple_valid.input_3.publish_on_update", false},
          {"multiple_valid.input_3.sensor_processor.type", "perfect"},
      },
      true, 3);
}

TEST(InputSources, NoType) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "no_type",
      {
          {"no_type.standard_single_input.topic", "/lidar/depth/points"},
          {"no_type.standard_single_input.queue_size", 1},
          {"no_type.standard_single_input.publish_on_update", true},
          {"no_type.standard_single_input.sensor_processor.type", "perfect"},
      },
      false, 0);
}

TEST(InputSources, NoTopic) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "no_topic",
      {
          {"no_topic.standard_single_input.type", "pointcloud"},
          {"no_topic.standard_single_input.queue_size", 1},
          {"no_topic.standard_single_input.publish_on_update", true},
          {"no_topic.standard_single_input.sensor_processor.type", "perfect"},
      },
      false, 0);
}

TEST(InputSources, NoQueueSize) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "no_queue_size",
      {
          {"no_queue_size.standard_single_input.type", "pointcloud"},
          {"no_queue_size.standard_single_input.topic", "/lidar/depth/points"},
          {"no_queue_size.standard_single_input.publish_on_update", true},
          {"no_queue_size.standard_single_input.sensor_processor.type", "perfect"},
      },
      false, 0);
}

TEST(InputSources, NoPublishOnUpdate) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "no_publish_on_update",
      {
          {"no_publish_on_update.standard_single_input.type", "pointcloud"},
          {"no_publish_on_update.standard_single_input.topic", "/lidar/depth/points"},
          {"no_publish_on_update.standard_single_input.queue_size", 1},
          {"no_publish_on_update.standard_single_input.sensor_processor.type", "perfect"},
      },
      false, 0);
}

TEST(InputSources, SubscribingSameTwice) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "subscribing_same_topic_twice",
      {
          {"subscribing_same_topic_twice.input_1.type", "pointcloud"},
          {"subscribing_same_topic_twice.input_1.topic", "/lidar_1/depth/points"},
          {"subscribing_same_topic_twice.input_1.queue_size", 1},
          {"subscribing_same_topic_twice.input_1.publish_on_update", true},
          {"subscribing_same_topic_twice.input_1.sensor_processor.type", "perfect"},
          {"subscribing_same_topic_twice.input_2.type", "pointcloud"},
          {"subscribing_same_topic_twice.input_2.topic", "/lidar_1/depth/points"},
          {"subscribing_same_topic_twice.input_2.queue_size", 1},
          {"subscribing_same_topic_twice.input_2.publish_on_update", false},
          {"subscribing_same_topic_twice.input_2.sensor_processor.type", "perfect"},
      },
      false, 1);
}

TEST(InputSources, ConfigurationNotGiven) {  // NOLINT
  assertSuccessAndNumberOfSources("unset_namespace", {}, false, 0);
}

TEST(InputSources, ConfigurationEmptySources) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "empty_sources_list",
      {
          {"empty_sources_list", std::vector<std::string>{}},
      },
      true, 0);
}

TEST(InputSources, ConfigurationWrongType) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "wrong_type_configuration",
      {
          {"wrong_type_configuration", 42},
      },
      false, 0);
}

TEST(InputSources, ConfigurationNotAStruct) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "not_a_struct",
      {
          {"not_a_struct", "invalid_scalar"},
      },
      false, 0);
}

TEST(InputSources, ConfigurationQueueSizeIsString) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "queue_size_is_string",
      {
          {"queue_size_is_string.standard_single_input.type", "pointcloud"},
          {"queue_size_is_string.standard_single_input.topic", "/lidar/depth/points"},
          {"queue_size_is_string.standard_single_input.queue_size", "1"},
          {"queue_size_is_string.standard_single_input.publish_on_update", true},
          {"queue_size_is_string.standard_single_input.sensor_processor.type", "perfect"},
      },
      false, 0);
}

TEST(InputSources, ConfigurationQueueSizeIsNegative) {  // NOLINT
  assertSuccessAndNumberOfSources(
      "negative_queue_size",
      {
          {"negative_queue_size.standard_single_input.type", "pointcloud"},
          {"negative_queue_size.standard_single_input.topic", "/lidar/depth/points"},
          {"negative_queue_size.standard_single_input.queue_size", -1},
          {"negative_queue_size.standard_single_input.publish_on_update", true},
          {"negative_queue_size.standard_single_input.sensor_processor.type", "perfect"},
      },
      false, 0);
}

TEST(InputSources, UnknownType) {  // NOLINT
  auto node = makeTestNode(
      "test_unknown_type",
      {
          {"unknown_type.unknown_input.type", "sonar"},
          {"unknown_type.unknown_input.topic", "/sonar/ranges"},
          {"unknown_type.unknown_input.queue_size", 1},
          {"unknown_type.unknown_input.publish_on_update", true},
          {"unknown_type.unknown_input.sensor_processor.type", "perfect"},
      });
  elevation_mapping::InputSourceManager inputSourceManager(node);
  inputSourceManager.configureFromRos("unknown_type");

  elevation_mapping::ElevationMapping map{node};

  // Trying to register this misconfigured InputSourceManager to our map should fail.
  const bool success =
      inputSourceManager.registerCallbacks(map, std::make_pair("pointcloud", &elevation_mapping::ElevationMapping::pointCloudCallback));
  ASSERT_FALSE(success);
}

TEST(ElevationMap, Constructor) {  // NOLINT
  auto node = makeTestNode("test_elevation_map_constructor");
  elevation_mapping::ElevationMapping map(node);
}

TEST(InputSources, ListeningToTopicsAfterRegistration) {  // NOLINT
  auto node = makeTestNode(
      "test_listening_to_topics",
      {
          {"input_sources.input_1.type", "pointcloud"},
          {"input_sources.input_1.topic", "/lidar_1/depth/points"},
          {"input_sources.input_1.queue_size", 1},
          {"input_sources.input_1.publish_on_update", true},
          {"input_sources.input_1.sensor_processor.type", "perfect"},
          {"input_sources.input_3.type", "pointcloud"},
          {"input_sources.input_3.topic", "/lidar_2/depth/points"},
          {"input_sources.input_3.queue_size", 5},
          {"input_sources.input_3.publish_on_update", true},
          {"input_sources.input_3.sensor_processor.type", "perfect"},
      });

  class ElevationMappingWithInputSourcesAccessor : public elevation_mapping::ElevationMapping {
   public:
    explicit ElevationMappingWithInputSourcesAccessor(std::shared_ptr<rclcpp::Node>& nodeHandle)
        : elevation_mapping::ElevationMapping(nodeHandle) {}
    ~ElevationMappingWithInputSourcesAccessor() override = default;
    int getNumberOfSources() { return inputSources_.getNumberOfSources(); }
  } map{node};

  auto pubNode = makeTestNode("test_lidar_publishers");
  auto firstLidarPublisher = pubNode->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_1/depth/points", 1);
  auto secondLidarPublisher = pubNode->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_2/depth/points", 1);

  // Wait briefly for DDS discovery.
  for (int i = 0; i < 20; ++i) {
    rclcpp::spin_some(node);
    rclcpp::spin_some(pubNode);
    if (firstLidarPublisher->get_subscription_count() == 1 && secondLidarPublisher->get_subscription_count() == 1) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  ASSERT_EQ(firstLidarPublisher->get_subscription_count(), 1u);
  ASSERT_EQ(secondLidarPublisher->get_subscription_count(), 1u);
  ASSERT_EQ(map.getNumberOfSources(), 2);
}
