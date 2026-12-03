/*
 * PostprocessingPipelineFunctor.hpp
 *
 *  Created on: Sep. 14, 2020
 *      Author: Magnus Gärtner
 *   Institute: ETH Zurich, ANYbotics
 */

#pragma once

#include <filters/filter_chain.hpp>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>

// Elevation Mapping
#include "elevation_mapping/ThreadSafeDataWrapper.hpp"

namespace elevation_mapping {

/**
 * @brief A configurable postprocessing functor, it applies the configured filter pipeline to the input.
 */
class PostprocessingPipelineFunctor {
 public:
  using GridMap = grid_map::GridMap;

  /**
   * @brief Explicit Constructor.
   * @param nodeHandle The ROS 2 node to read parameters from and to publish output data.
   */
  explicit PostprocessingPipelineFunctor(std::shared_ptr<rclcpp::Node> nodeHandle);

  /**
   * @brief Destructor.
   */
  ~PostprocessingPipelineFunctor();

  /**
   * @brief The operator. It applies this object, e.g a postprocessing pipeline to the given GridMap.
   * @param inputMap The gridMap on which the postprocessing is applied (not inplace).
   * @return The postprocessed gridMap.
   */
  GridMap operator()(GridMap& inputMap);

  /**
   * Publishes a given grid map.
   * @param gridMap   The Grid Map that this functor will publish.
   */
  void publish(const GridMap& gridMap) const;

  /**
   * Checks whether there are any subscribers to the result of this functor.
   *
   * @return True if someone listens to the topic this functor publishes to.
   */
  bool hasSubscribers() const;

 private:
  //! @brief Reads in the parameters from the ROS 2 node.
  void readParameters();

  //! ROS 2 node handle.
  std::shared_ptr<rclcpp::Node> nodeHandle_;

  //! Grid map publisher.
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr publisher_;

  //! Filter chain.
  filters::FilterChain<grid_map::GridMap> filterChain_;

  struct Parameters {
    //! Name of the output grid map topic.
    std::string outputTopic_;

    //! Filter chain parameters name.
    std::string filterChainParametersName_;
  };
  ThreadSafeDataWrapper<Parameters> parameters_;

  //! Flag indicating if the filter chain was successfully configured.
  bool filterChainConfigured_;
};

}  // namespace elevation_mapping
