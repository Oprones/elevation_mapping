/*!
 * @file    PostprocessorTest.cpp
 * @authors Magnus Gärtner (ANYbotics)
 * @brief   Tests for the PostprocessorPool and the PostprocessingPipelineFunctor.
 */

#include <chrono>
#include <memory>
#include <thread>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "elevation_mapping/postprocessing/PostprocessingPipelineFunctor.hpp"
#include "elevation_mapping/postprocessing/PostprocessorPool.hpp"

class PostprocessorFixture : public ::testing::Test {
 protected:
  static std::shared_ptr<rclcpp::Node> makeNode(const std::string& name,
                                                const std::vector<rclcpp::Parameter>& overrides = {}) {
    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    options.parameter_overrides(overrides);
    return std::make_shared<rclcpp::Node>(name, options);
  }
};

TEST_F(PostprocessorFixture, PassThroughWhenUnconfigured) {  // NOLINT
  auto node = makeNode("postprocessor_passthrough_test");
  elevation_mapping::PostprocessingPipelineFunctor functor(node);

  grid_map::GridMap inputMap({"elevation"});
  inputMap.setGeometry(grid_map::Length(1.0, 1.0), 0.1);
  inputMap["elevation"].setConstant(1.5f);

  grid_map::GridMap outputMap = functor(inputMap);
  ASSERT_TRUE(outputMap.exists("elevation"));
  EXPECT_FLOAT_EQ(outputMap["elevation"](0, 0), 1.5f);
}

TEST_F(PostprocessorFixture, ConfiguredBufferNormalizerFilter) {  // NOLINT
  auto node = makeNode(
      "postprocessor_configured_test",
      {
          {"postprocessor_pipeline_name", "test_pipeline"},
          {"test_pipeline.filter1.name", "buffer_normalizer"},
          {"test_pipeline.filter1.type", "gridMapFilters/BufferNormalizerFilter"},
      });
  elevation_mapping::PostprocessingPipelineFunctor functor(node);

  grid_map::GridMap inputMap({"elevation"});
  inputMap.setGeometry(grid_map::Length(1.0, 1.0), 0.1);
  inputMap["elevation"].setConstant(2.0f);

  grid_map::GridMap outputMap = functor(inputMap);
  ASSERT_TRUE(outputMap.exists("elevation"));
  EXPECT_FLOAT_EQ(outputMap["elevation"](0, 0), 2.0f);
}

TEST_F(PostprocessorFixture, PoolAcceptsAndProcessesTasks) {  // NOLINT
  auto node = makeNode("postprocessor_pool_test");
  elevation_mapping::PostprocessorPool pool(2, node);

  grid_map::GridMap map({"elevation"});
  map.setGeometry(grid_map::Length(1.0, 1.0), 0.1);
  map["elevation"].setConstant(0.5f);

  EXPECT_TRUE(pool.runTask(map));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_TRUE(pool.runTask(map));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
}
