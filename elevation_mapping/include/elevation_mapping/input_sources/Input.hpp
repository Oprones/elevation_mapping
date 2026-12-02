/*
 *  Input.hpp
 *
 *  Created on: Oct 06, 2020
 *  Author: Magnus Gärtner
 *  Institute: ETH Zurich, ANYbotics
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <string>

#include "elevation_mapping/ThreadSafeDataWrapper.hpp"
#include "elevation_mapping/sensor_processors/SensorProcessorBase.hpp"

namespace elevation_mapping {
class ElevationMapping;  // Forward declare to avoid cyclic import dependency.

/**
 * @brief An Input feeds data to ElevationMapping callbacks. E.g it holds a subscription to a sensor source and registers an appropriate
 * ElevationMapping callback.
 */
class Input {
 public:
  template <typename MsgT>
  using CallbackT = void (ElevationMapping::*)(const std::shared_ptr<const MsgT>&, bool, const SensorProcessorBase::Ptr&);

  /**
   * @brief Constructor.
   * @param nh Reference to the node of the manager. Used to subscribe to inputs.
   */
  explicit Input(std::shared_ptr<rclcpp::Node> nh);

  /**
   * Whether the input source is enabled or not.
   */
  bool isEnabled() const {
    const Parameters parameters{parameters_.getData()};
    return parameters.isEnabled_;
  }

  /**
   * @brief Configure the input source from ROS 2 parameters under `<inputSourcesNamespace>.<name>.*`.
   * @param name Name of this input source.
   * @param inputSourcesNamespace Parameter namespace prefix containing this input source.
   * @param generalSensorProcessorParameters Parameters shared by all sensor processors.
   * @return True if configuring was successful.
   */
  bool configure(std::string name, const std::string& inputSourcesNamespace,
                 const SensorProcessorBase::GeneralParameters& generalSensorProcessorParameters);

  /**
   * @brief Registers the corresponding callback in the elevationMap.
   * @param map The map we want to link this input source to.
   * @param callback The callback to use for incoming data.
   * @tparam MsgT The message types of the callback.
   */
  template <typename MsgT>
  void registerCallback(ElevationMapping& map, CallbackT<MsgT> callback);

  /**
   * @return The topic that this input subscribes to.
   */
  std::string getSubscribedTopic() const;

  /**
   * @return The type of this input source.
   */
  std::string getType() {
    const Parameters parameters{parameters_.getData()};
    return parameters.type_;
  }

 private:
  /**
   * @brief Configures the used sensor processor from the given parameters.
   * @param name The name of this input source.
   * @param parameterPrefix Parameter prefix for this input source (e.g. "input_sources.lidar.").
   * @param generalSensorProcessorParameters General parameters needed for the sensor processor.
   * @return True if successful.
   */
  bool configureSensorProcessor(std::string name, const std::string& parameterPrefix,
                                const SensorProcessorBase::GeneralParameters& generalSensorProcessorParameters);

  // ROS 2 connection.
  rclcpp::SubscriptionBase::SharedPtr subscriber_;
  std::shared_ptr<rclcpp::Node> nodeHandle_;

  //! Sensor processor
  SensorProcessorBase::Ptr sensorProcessor_;

  // Parameters.
  struct Parameters {
    std::string name_;
    std::string type_;
    bool isEnabled_{true};
    uint32_t queueSize_{0};
    std::string topic_;
    bool publishOnUpdate_{true};
  };
  ThreadSafeDataWrapper<Parameters> parameters_;
};

template <typename MsgT>
void Input::registerCallback(ElevationMapping& map, CallbackT<MsgT> callback) {
  const Parameters parameters{parameters_.getData()};
  const auto publishOnUpdate = parameters.publishOnUpdate_;
  subscriber_ = nodeHandle_->create_subscription<MsgT>(
      parameters.topic_, rclcpp::QoS(rclcpp::KeepLast(parameters.queueSize_ > 0 ? parameters.queueSize_ : 1)),
      [&map, callback, publishOnUpdate, this](const typename MsgT::ConstSharedPtr msg) {
        (map.*callback)(msg, publishOnUpdate, sensorProcessor_);
      });
  RCLCPP_INFO(nodeHandle_->get_logger(), "Subscribing to %s: %s, queue_size: %u.", parameters.type_.c_str(),
              parameters.topic_.c_str(), parameters.queueSize_);
}

}  // namespace elevation_mapping
