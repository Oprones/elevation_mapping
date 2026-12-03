/*
 *  InputSourceManager.cpp
 *
 *  Created on: Oct 02, 2020
 *  Author: Magnus Gärtner
 *  Institute: ETH Zurich, ANYbotics
 */

#include <set>
#include <string>
#include <utility>
#include <vector>

#include "elevation_mapping/ElevationMapping.hpp"
#include "elevation_mapping/input_sources/InputSourceManager.hpp"

namespace elevation_mapping {

InputSourceManager::InputSourceManager(const std::shared_ptr<rclcpp::Node>& nodeHandle) : nodeHandle_(nodeHandle) {}

bool InputSourceManager::configureFromRos(const std::string& inputSourcesNamespace) {
  // Check if a direct parameter exists at inputSourcesNamespace (e.g., list of input names or invalid scalar).
  if (nodeHandle_->has_parameter(inputSourcesNamespace)) {
    const auto param = nodeHandle_->get_parameter(inputSourcesNamespace);
    if (param.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
      const auto sourceNames = param.as_string_array();
      if (sourceNames.empty()) {
        // Explicit empty list configures zero inputs.
        return true;
      }
      return configure(sourceNames, inputSourcesNamespace);
    }
    RCLCPP_ERROR(nodeHandle_->get_logger(),
                 "%s: The input sources specification must be a nested parameter map or string array, but has parameter type %d.",
                 inputSourcesNamespace.c_str(), static_cast<int>(param.get_type()));
    return false;
  }

  // Discover child source names under `<inputSourcesNamespace>.<source_name>.*`.
  const auto listed = nodeHandle_->list_parameters({inputSourcesNamespace}, 10);
  const std::string prefix = inputSourcesNamespace + ".";
  std::vector<std::string> sourceNames;
  std::set<std::string> seenNames;
  for (const auto& paramName : listed.names) {
    if (paramName.rfind(prefix, 0) != 0) {
      continue;
    }
    const std::size_t nextDot = paramName.find('.', prefix.size());
    if (nextDot == std::string::npos) {
      continue;
    }
    const std::string childName = paramName.substr(prefix.size(), nextDot - prefix.size());
    if (!childName.empty() && seenNames.insert(childName).second) {
      sourceNames.push_back(childName);
    }
  }

  if (sourceNames.empty()) {
    RCLCPP_WARN(nodeHandle_->get_logger(),
                "Could not load the input sources configuration from parameter %s, are you sure it was loaded? "
                "Assuming that you meant to leave it empty. Not subscribing to any inputs!",
                inputSourcesNamespace.c_str());
    return false;
  }

  return configure(sourceNames, inputSourcesNamespace);
}

bool InputSourceManager::configure(const std::vector<std::string>& sourceNames, const std::string& sourceConfigurationName) {
  if (sourceNames.empty()) {
    return true;
  }

  bool successfulConfiguration = true;
  std::set<std::string> subscribedTopics;

  std::string robotBaseFrameId = "robot";
  if (!nodeHandle_->has_parameter("robot_base_frame_id")) {
    nodeHandle_->declare_parameter<std::string>("robot_base_frame_id", robotBaseFrameId);
  }
  nodeHandle_->get_parameter("robot_base_frame_id", robotBaseFrameId);

  std::string mapFrameId = "map";
  if (!nodeHandle_->has_parameter("map_frame_id")) {
    nodeHandle_->declare_parameter<std::string>("map_frame_id", mapFrameId);
  }
  nodeHandle_->get_parameter("map_frame_id", mapFrameId);

  SensorProcessorBase::GeneralParameters generalSensorProcessorConfig{robotBaseFrameId, mapFrameId};

  // Configure all input sources in the list.
  for (const auto& sourceName : sourceNames) {
    Input source{nodeHandle_};

    const bool configured{source.configure(sourceName, sourceConfigurationName, generalSensorProcessorConfig)};
    if (!configured) {
      successfulConfiguration = false;
      continue;
    }

    if (!source.isEnabled()) {
      continue;
    }

    const std::string subscribedTopic{source.getSubscribedTopic()};
    const bool topicIsUnique{subscribedTopics.insert(subscribedTopic).second};

    if (topicIsUnique) {
      sources_.push_back(std::move(source));
    } else {
      RCLCPP_WARN(nodeHandle_->get_logger(),
                  "The input sources specification tried to subscribe to %s multiple times. Only subscribing once.",
                  subscribedTopic.c_str());
      successfulConfiguration = false;
    }
  }

  return successfulConfiguration;
}

int InputSourceManager::getNumberOfSources() {
  return static_cast<int>(sources_.size());
}

}  // namespace elevation_mapping
