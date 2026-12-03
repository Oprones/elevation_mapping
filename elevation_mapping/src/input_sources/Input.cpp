/*
 *  Input.cpp
 *
 *  Created on: Oct 06, 2020
 *  Author: Magnus Gärtner
 *  Institute: ETH Zurich, ANYbotics
 */

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "elevation_mapping/input_sources/Input.hpp"

#include "elevation_mapping/sensor_processors/LaserSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/PerfectSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/StereoSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/StructuredLightSensorProcessor.hpp"

namespace elevation_mapping {

Input::Input(std::shared_ptr<rclcpp::Node> nh) : nodeHandle_(std::move(nh)) {}

bool Input::configure(std::string name, const std::string& inputSourcesNamespace,
                      const SensorProcessorBase::GeneralParameters& generalSensorProcessorParameters) {
  const std::string prefix = inputSourcesNamespace + "." + name + ".";
  Parameters parameters;

  // Check optional enabled parameter.
  const std::string enabledParam = prefix + "enabled";
  if (nodeHandle_->has_parameter(enabledParam)) {
    const auto param = nodeHandle_->get_parameter(enabledParam);
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
      RCLCPP_ERROR(nodeHandle_->get_logger(),
                   "Could not configure input source %s because parameter 'enabled' has the wrong type.",
                   name.c_str());
      return false;
    }
    parameters.isEnabled_ = param.as_bool();
  }

  // Check that required configuration parameters exist and have appropriate types.
  using NameAndType = std::pair<std::string, rclcpp::ParameterType>;
  for (const NameAndType& member : std::vector<NameAndType>{
           {"type", rclcpp::ParameterType::PARAMETER_STRING},
           {"topic", rclcpp::ParameterType::PARAMETER_STRING},
           {"queue_size", rclcpp::ParameterType::PARAMETER_INTEGER},
           {"publish_on_update", rclcpp::ParameterType::PARAMETER_BOOL},
           {"sensor_processor.type", rclcpp::ParameterType::PARAMETER_STRING}}) {
    const std::string fullKey = prefix + member.first;
    if (!nodeHandle_->has_parameter(fullKey)) {
      RCLCPP_ERROR(nodeHandle_->get_logger(), "Could not configure input source %s because no %s was given.",
                   name.c_str(), member.first.c_str());
      return false;
    }
    if (nodeHandle_->get_parameter(fullKey).get_type() != member.second) {
      RCLCPP_ERROR(nodeHandle_->get_logger(), "Could not configure input source %s because member %s has the wrong type.",
                   name.c_str(), member.first.c_str());
      return false;
    }
  }

  parameters.name_ = name;
  parameters.type_ = nodeHandle_->get_parameter(prefix + "type").as_string();
  parameters.topic_ = nodeHandle_->get_parameter(prefix + "topic").as_string();
  const int64_t queueSize = nodeHandle_->get_parameter(prefix + "queue_size").as_int();
  if (queueSize >= 0) {
    parameters.queueSize_ = static_cast<uint32_t>(queueSize);
  } else {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "The specified queue_size is negative.");
    return false;
  }
  parameters.publishOnUpdate_ = nodeHandle_->get_parameter(prefix + "publish_on_update").as_bool();

  parameters_.setData(parameters);

  // SensorProcessor
  if (!configureSensorProcessor(name, prefix, generalSensorProcessorParameters)) {
    return false;
  }

  RCLCPP_DEBUG(nodeHandle_->get_logger(),
               "Configured %s:%s @ %s (publishing_on_update: %s), using %s to process data.",
               parameters.type_.c_str(), parameters.name_.c_str(), parameters.topic_.c_str(),
               parameters.publishOnUpdate_ ? "true" : "false",
               nodeHandle_->get_parameter(prefix + "sensor_processor.type").as_string().c_str());
  return true;
}

std::string Input::getSubscribedTopic() const {
  if (subscriber_) {
    return subscriber_->get_topic_name();
  }
  const Parameters parameters{parameters_.getData()};
  return parameters.topic_;
}

bool Input::configureSensorProcessor(std::string name, const std::string& parameterPrefix,
                                     const SensorProcessorBase::GeneralParameters& generalSensorProcessorParameters) {
  const std::string sensorTypeKey = parameterPrefix + "sensor_processor.type";
  if (!nodeHandle_->has_parameter(sensorTypeKey)) {
    RCLCPP_ERROR(nodeHandle_->get_logger(),
                 "Could not configure sensor processor of input source %s because no type was given.", name.c_str());
    return false;
  }
  const auto sensorTypeParam = nodeHandle_->get_parameter(sensorTypeKey);
  if (sensorTypeParam.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
    RCLCPP_ERROR(nodeHandle_->get_logger(),
                 "Could not configure sensor processor of input source %s because the member 'type' has the wrong type.",
                 name.c_str());
    return false;
  }
  const std::string sensorType = sensorTypeParam.as_string();
  if (sensorType == "structured_light") {
    sensorProcessor_ = std::make_unique<StructuredLightSensorProcessor>(nodeHandle_, generalSensorProcessorParameters, parameterPrefix);
  } else if (sensorType == "stereo") {
    sensorProcessor_ = std::make_unique<StereoSensorProcessor>(nodeHandle_, generalSensorProcessorParameters, parameterPrefix);
  } else if (sensorType == "laser") {
    sensorProcessor_ = std::make_unique<LaserSensorProcessor>(nodeHandle_, generalSensorProcessorParameters, parameterPrefix);
  } else if (sensorType == "perfect") {
    sensorProcessor_ = std::make_unique<PerfectSensorProcessor>(nodeHandle_, generalSensorProcessorParameters, parameterPrefix);
  } else {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "The sensor type %s is not available.", sensorType.c_str());
    return false;
  }

  return sensorProcessor_->readParameters();
}

}  // namespace elevation_mapping
