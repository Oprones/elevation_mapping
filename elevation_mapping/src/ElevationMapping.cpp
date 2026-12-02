/*
 * ElevationMapping.cpp
 *
 *  Created on: Nov 12, 2013
 *      Author: Péter Fankhauser
 *   Institute: ETH Zurich, ANYbotics
 */

#include <cassert>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <boost/thread/recursive_mutex.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <kindr/Core>
#include <kindr_ros/kindr_ros.hpp>
#include <pcl/PCLPointCloud2.h>
#include <pcl/conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "elevation_mapping/ElevationMap.hpp"
#include "elevation_mapping/ElevationMapping.hpp"
#include "elevation_mapping/PointXYZRGBConfidenceRatio.hpp"
#include "elevation_mapping/sensor_processors/LaserSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/PerfectSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/StereoSensorProcessor.hpp"
#include "elevation_mapping/sensor_processors/StructuredLightSensorProcessor.hpp"

namespace {
template <typename T>
void getOrDeclareParam(const std::shared_ptr<rclcpp::Node>& node, const std::string& name, T& value, const T& defaultValue) {
  if (!node->has_parameter(name)) {
    node->declare_parameter<T>(name, defaultValue);
  }
  node->get_parameter(name, value);
}
}  // namespace

namespace elevation_mapping {

ElevationMapping::ElevationMapping(std::shared_ptr<rclcpp::Node>& nodeHandle)
    : nodeHandle_(nodeHandle),
      inputSources_(nodeHandle_),
      transformBuffer_(std::make_shared<tf2_ros::Buffer>(nodeHandle_->get_clock())),
      transformListener_(std::make_shared<tf2_ros::TransformListener>(*transformBuffer_)),
      map_(nodeHandle_),
      robotMotionMapUpdater_(nodeHandle_),
      lastPointCloudUpdateTime_(0, 0, RCL_ROS_TIME),
      receivedFirstMatchingPointcloudAndPose_(false) {
#ifndef NDEBUG
  // Print a warning if built in debug.
  RCLCPP_WARN(nodeHandle_->get_logger(), "CMake Build Type is 'Debug'. Change to 'Release' for better performance.");
#endif

  RCLCPP_INFO(nodeHandle_->get_logger(), "Elevation mapping node started.");

  fusionServiceGroup_ = nodeHandle_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  visibilityCleanupGroup_ = nodeHandle_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  readParameters();
  setupSubscribers();
  setupServices();
  setupTimers();

  initialize();

  RCLCPP_INFO(nodeHandle_->get_logger(), "Successfully launched node.");
}

void ElevationMapping::setupSubscribers() {
  // Handle deprecated point_cloud_topic and input_sources configuration.
  auto [parameters, parameterGuard]{parameters_.getDataToWrite()};
  const bool configuredInputSources = inputSources_.configureFromRos("input_sources");
  const bool hasDeprecatedPointcloudTopic = nodeHandle_->has_parameter("point_cloud_topic");
  if (hasDeprecatedPointcloudTopic && !configuredInputSources) {
    RCLCPP_WARN(nodeHandle_->get_logger(), "Parameter 'point_cloud_topic' is deprecated, please use 'input_sources' instead.");
    pointCloudSubscriber_ = nodeHandle_->create_subscription<sensor_msgs::msg::PointCloud2>(
        parameters.pointCloudTopic_, 1,
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { pointCloudCallback(msg, true, sensorProcessor_); });
  }
  if (configuredInputSources) {
    inputSources_.registerCallbacks(*this, std::make_pair("pointcloud", &ElevationMapping::pointCloudCallback));
  }

  if (!parameters.robotPoseTopic_.empty()) {
    robotPoseSubscriber_.subscribe(nodeHandle_.get(), parameters.robotPoseTopic_);
    robotPoseCache_.connectInput(robotPoseSubscriber_);
    robotPoseCache_.setCacheSize(parameters.robotPoseCacheSize_);
  } else {
    parameters.ignoreRobotMotionUpdates_ = true;
  }
}

void ElevationMapping::setupServices() {
  // Multi-threading for fusion.
  fusionTriggerService_ = nodeHandle_->create_service<std_srvs::srv::Empty>(
      "trigger_fusion",
      std::bind(&ElevationMapping::fuseEntireMapServiceCallback, this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, fusionServiceGroup_);

  fusedSubmapService_ = nodeHandle_->create_service<grid_map_msgs::srv::GetGridMap>(
      "get_submap",
      std::bind(&ElevationMapping::getFusedSubmapServiceCallback, this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, fusionServiceGroup_);

  rawSubmapService_ = nodeHandle_->create_service<grid_map_msgs::srv::GetGridMap>(
      "get_raw_submap",
      std::bind(&ElevationMapping::getRawSubmapServiceCallback, this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, fusionServiceGroup_);

  clearMapService_ = nodeHandle_->create_service<std_srvs::srv::Empty>(
      "clear_map",
      std::bind(&ElevationMapping::clearMapServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  enableUpdatesService_ = nodeHandle_->create_service<std_srvs::srv::Empty>(
      "enable_updates",
      std::bind(&ElevationMapping::enableUpdatesServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  disableUpdatesService_ = nodeHandle_->create_service<std_srvs::srv::Empty>(
      "disable_updates",
      std::bind(&ElevationMapping::disableUpdatesServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  maskedReplaceService_ = nodeHandle_->create_service<grid_map_msgs::srv::SetGridMap>(
      "masked_replace",
      std::bind(&ElevationMapping::maskedReplaceServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  saveMapService_ = nodeHandle_->create_service<grid_map_msgs::srv::ProcessFile>(
      "save_map",
      std::bind(&ElevationMapping::saveMapServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  loadMapService_ = nodeHandle_->create_service<grid_map_msgs::srv::ProcessFile>(
      "load_map",
      std::bind(&ElevationMapping::loadMapServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
  reloadParametersService_ = nodeHandle_->create_service<std_srvs::srv::Trigger>(
      "reload_parameters",
      std::bind(&ElevationMapping::reloadParametersServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
}

void ElevationMapping::setupTimers() {
  const Parameters parameters{parameters_.getData()};
  ElevationMap::Parameters mapParameters{map_.parameters_.getData()};

  if (parameters.fusedMapPublishTimerDuration_.nanoseconds() > 0) {
    fusedMapPublishTimer_ = nodeHandle_->create_wall_timer(
        std::chrono::nanoseconds(parameters.fusedMapPublishTimerDuration_.nanoseconds()),
        std::bind(&ElevationMapping::publishFusedMapCallback, this), fusionServiceGroup_);
  }

  // Multi-threading for visibility cleanup. Visibility clean-up does not help when continuous clean-up is enabled.
  if (mapParameters.enableVisibilityCleanup_ && parameters.visibilityCleanupTimerDuration_.nanoseconds() > 0 &&
      !mapParameters.enableContinuousCleanup_) {
    visibilityCleanupTimer_ = nodeHandle_->create_wall_timer(
        std::chrono::nanoseconds(parameters.visibilityCleanupTimerDuration_.nanoseconds()),
        std::bind(&ElevationMapping::visibilityCleanupCallback, this), visibilityCleanupGroup_);
  }
}

ElevationMapping::~ElevationMapping() {
  if (mapUpdateTimer_) {
    mapUpdateTimer_->cancel();
  }
  if (fusedMapPublishTimer_) {
    fusedMapPublishTimer_->cancel();
  }
  if (visibilityCleanupTimer_) {
    visibilityCleanupTimer_->cancel();
  }
}

bool ElevationMapping::readParameters(bool reload) {
  auto [parameters, parametersGuard] = parameters_.getDataToWrite();
  auto [mapParameters, mapParametersGuard] = map_.parameters_.getDataToWrite();

  if (nodeHandle_->has_parameter("point_cloud_topic")) {
    nodeHandle_->get_parameter("point_cloud_topic", parameters.pointCloudTopic_);
  } else {
    parameters.pointCloudTopic_ = "/points";
  }

  getOrDeclareParam(nodeHandle_, "robot_pose_with_covariance_topic", parameters.robotPoseTopic_, std::string("/pose"));
  getOrDeclareParam(nodeHandle_, "track_point_frame_id", parameters.trackPointFrameId_, std::string("robot"));
  getOrDeclareParam(nodeHandle_, "track_point_x", parameters.trackPoint_.x(), 0.0);
  getOrDeclareParam(nodeHandle_, "track_point_y", parameters.trackPoint_.y(), 0.0);
  getOrDeclareParam(nodeHandle_, "track_point_z", parameters.trackPoint_.z(), 0.0);

  getOrDeclareParam(nodeHandle_, "robot_pose_cache_size", parameters.robotPoseCacheSize_, 200);
  assert(parameters.robotPoseCacheSize_ >= 0);

  double minUpdateRate{2.0};
  getOrDeclareParam(nodeHandle_, "min_update_rate", minUpdateRate, minUpdateRate);
  if (minUpdateRate == 0.0) {
    parameters.maxNoUpdateDuration_ = rclcpp::Duration::from_seconds(0.0);
    RCLCPP_WARN(nodeHandle_->get_logger(), "Rate for publishing the map is zero.");
  } else {
    parameters.maxNoUpdateDuration_ = rclcpp::Duration::from_seconds(1.0 / minUpdateRate);
  }
  assert(parameters.maxNoUpdateDuration_.nanoseconds() != 0);

  double timeTolerance{0.0};
  getOrDeclareParam(nodeHandle_, "time_tolerance", timeTolerance, timeTolerance);
  parameters.timeTolerance_ = rclcpp::Duration::from_seconds(timeTolerance);

  double fusedMapPublishingRate{1.0};
  getOrDeclareParam(nodeHandle_, "fused_map_publishing_rate", fusedMapPublishingRate, fusedMapPublishingRate);
  if (fusedMapPublishingRate == 0.0) {
    parameters.fusedMapPublishTimerDuration_ = rclcpp::Duration::from_seconds(0.0);
    RCLCPP_WARN(nodeHandle_->get_logger(),
                "Rate for publishing the fused map is zero. The fused elevation map will not be published unless the service "
                "`trigger_fusion` is called.");
  } else if (std::isinf(fusedMapPublishingRate)) {
    parameters.isContinuouslyFusing_ = true;
    parameters.fusedMapPublishTimerDuration_ = rclcpp::Duration::from_seconds(0.0);
  } else {
    parameters.fusedMapPublishTimerDuration_ = rclcpp::Duration::from_seconds(1.0 / fusedMapPublishingRate);
  }

  double visibilityCleanupRate{1.0};
  getOrDeclareParam(nodeHandle_, "visibility_cleanup_rate", visibilityCleanupRate, visibilityCleanupRate);
  if (visibilityCleanupRate == 0.0) {
    parameters.visibilityCleanupTimerDuration_ = rclcpp::Duration::from_seconds(0.0);
    RCLCPP_WARN(nodeHandle_->get_logger(), "Rate for visibility cleanup is zero and therefore disabled.");
  } else {
    parameters.visibilityCleanupTimerDuration_ = rclcpp::Duration::from_seconds(1.0 / visibilityCleanupRate);
    mapParameters.visibilityCleanupDuration_ = 1.0 / visibilityCleanupRate;
  }

  // ElevationMap parameters.
  getOrDeclareParam(nodeHandle_, "map_frame_id", parameters.mapFrameId_, std::string("map"));

  grid_map::Length length;
  grid_map::Position position;
  double resolution{0.01};
  getOrDeclareParam(nodeHandle_, "length_in_x", length(0), 1.5);
  getOrDeclareParam(nodeHandle_, "length_in_y", length(1), 1.5);
  getOrDeclareParam(nodeHandle_, "position_x", position.x(), 0.0);
  getOrDeclareParam(nodeHandle_, "position_y", position.y(), 0.0);
  getOrDeclareParam(nodeHandle_, "resolution", resolution, resolution);

  if (!reload) {
    map_.setFrameId(parameters.mapFrameId_);
    map_.setGeometry(length, resolution, position);
  }

  getOrDeclareParam(nodeHandle_, "min_variance", mapParameters.minVariance_, std::pow(0.003, 2));
  getOrDeclareParam(nodeHandle_, "max_variance", mapParameters.maxVariance_, std::pow(0.03, 2));
  getOrDeclareParam(nodeHandle_, "mahalanobis_distance_threshold", mapParameters.mahalanobisDistanceThreshold_, 2.5);
  getOrDeclareParam(nodeHandle_, "multi_height_noise", mapParameters.multiHeightNoise_, std::pow(0.003, 2));
  getOrDeclareParam(nodeHandle_, "min_horizontal_variance", mapParameters.minHorizontalVariance_,
                    std::pow(resolution / 2.0, 2));  // two-sigma
  getOrDeclareParam(nodeHandle_, "max_horizontal_variance", mapParameters.maxHorizontalVariance_, 0.5);
  getOrDeclareParam(nodeHandle_, "underlying_map_topic", mapParameters.underlyingMapTopic_, std::string());
  getOrDeclareParam(nodeHandle_, "enable_visibility_cleanup", mapParameters.enableVisibilityCleanup_, true);
  getOrDeclareParam(nodeHandle_, "enable_continuous_cleanup", mapParameters.enableContinuousCleanup_, false);
  getOrDeclareParam(nodeHandle_, "scanning_duration", mapParameters.scanningDuration_, 1.0);
  getOrDeclareParam(nodeHandle_, "increase_height_alpha", mapParameters.increaseHeightAlpha_, 0.0);
  getOrDeclareParam(nodeHandle_, "masked_replace_service_mask_layer_name", parameters.maskedReplaceServiceMaskLayerName_,
                    std::string("mask"));

  // Settings for initializing elevation map
  getOrDeclareParam(nodeHandle_, "initialize_elevation_map", parameters.initializeElevationMap_, false);
  getOrDeclareParam(nodeHandle_, "initialization_method", parameters.initializationMethod_, 0);
  getOrDeclareParam(nodeHandle_, "length_in_x_init_submap", parameters.lengthInXInitSubmap_, 1.2);
  getOrDeclareParam(nodeHandle_, "length_in_y_init_submap", parameters.lengthInYInitSubmap_, 1.8);
  getOrDeclareParam(nodeHandle_, "init_submap_height_offset", parameters.initSubmapHeightOffset_, 0.0);
  getOrDeclareParam(nodeHandle_, "init_submap_variance", parameters.initSubmapVariance_, 0.01);
  getOrDeclareParam(nodeHandle_, "target_frame_init_submap", parameters.targetFrameInitSubmap_, std::string("footprint"));

  // SensorProcessor parameters. Deprecated, use the sensorProcessor from within input sources instead!
  std::string sensorType;
  getOrDeclareParam(nodeHandle_, "sensor_processor.type", sensorType, std::string("structured_light"));

  std::string robotBaseFrameId;
  getOrDeclareParam(nodeHandle_, "robot_base_frame_id", robotBaseFrameId, std::string("robot"));
  SensorProcessorBase::GeneralParameters generalSensorProcessorConfig{robotBaseFrameId, parameters.mapFrameId_};

  if (sensorType == "structured_light") {
    sensorProcessor_ = std::make_unique<StructuredLightSensorProcessor>(nodeHandle_, generalSensorProcessorConfig);
  } else if (sensorType == "stereo") {
    sensorProcessor_ = std::make_unique<StereoSensorProcessor>(nodeHandle_, generalSensorProcessorConfig);
  } else if (sensorType == "laser") {
    sensorProcessor_ = std::make_unique<LaserSensorProcessor>(nodeHandle_, generalSensorProcessorConfig);
  } else if (sensorType == "perfect") {
    sensorProcessor_ = std::make_unique<PerfectSensorProcessor>(nodeHandle_, generalSensorProcessorConfig);
  } else {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "The sensor type %s is not available.", sensorType.c_str());
    return false;
  }
  if (!sensorProcessor_->readParameters()) {
    return false;
  }
  if (!robotMotionMapUpdater_.readParameters()) {
    return false;
  }

  return true;
}

bool ElevationMapping::initialize() {
  RCLCPP_INFO(nodeHandle_->get_logger(), "Elevation mapping node initializing ... ");
  std::this_thread::sleep_for(std::chrono::seconds(1));  // Need this to get the TF caches filled up.
  resetMapUpdateTimer();
  initializeElevationMap();
  return true;
}

void ElevationMapping::pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& pointCloudMsg, bool publishPointCloud,
                                          const SensorProcessorBase::Ptr& sensorProcessor_) {
  const Parameters parameters{parameters_.getData()};
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Processing data from: %s", pointCloudMsg->header.frame_id.c_str());
  if (!parameters.updatesEnabled_) {
    RCLCPP_WARN_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 10000,
                         "Updating of elevation map is disabled. (Warning message is throttled, 10s.)");
    if (publishPointCloud) {
      map_.setTimestamp(nodeHandle_->now());
      map_.postprocessAndPublishRawElevationMap();
    }
    return;
  }

  // Check if point cloud has corresponding robot pose at the beginning
  if (!receivedFirstMatchingPointcloudAndPose_) {
    const double oldestPoseTime = robotPoseCache_.getOldestTime().seconds();
    const double currentPointCloudTime = rclcpp::Time(pointCloudMsg->header.stamp, RCL_ROS_TIME).seconds();

    if (currentPointCloudTime < oldestPoseTime) {
      RCLCPP_WARN_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 5000,
                           "No corresponding point cloud and pose are found. Waiting for first match. (Warning message is throttled, 5s.)");
      return;
    } else {
      RCLCPP_INFO(nodeHandle_->get_logger(), "First corresponding point cloud and pose found, elevation mapping started.");
      receivedFirstMatchingPointcloudAndPose_ = true;
    }
  }

  stopMapUpdateTimer();

  // Convert the sensor_msgs/PointCloud2 data to pcl/PointCloud.
  pcl::PCLPointCloud2 pcl_pc;
  pcl_conversions::toPCL(*pointCloudMsg, pcl_pc);

  PointCloudType::Ptr pointCloud(new PointCloudType);
  pcl::fromPCLPointCloud2(pcl_pc, *pointCloud);
  lastPointCloudUpdateTime_ = rclcpp::Time(1000ULL * pointCloud->header.stamp, RCL_ROS_TIME);

  RCLCPP_DEBUG(nodeHandle_->get_logger(), "ElevationMap received a point cloud (%i points) for elevation mapping.",
               static_cast<int>(pointCloud->size()));

  // Get robot pose covariance matrix at timestamp of point cloud.
  Eigen::Matrix<double, 6, 6> robotPoseCovariance;
  robotPoseCovariance.setZero();
  if (!parameters.ignoreRobotMotionUpdates_) {
    std::shared_ptr<const geometry_msgs::msg::PoseWithCovarianceStamped> poseMessage =
        robotPoseCache_.getElemBeforeTime(lastPointCloudUpdateTime_);
    if (!poseMessage) {
      // Tell the user that either for the timestamp no pose is available or that the buffer is possibly empty
      if (robotPoseCache_.getOldestTime().seconds() > lastPointCloudUpdateTime_.seconds()) {
        RCLCPP_ERROR(nodeHandle_->get_logger(), "The oldest pose available is at %f, requested pose at %f",
                     robotPoseCache_.getOldestTime().seconds(), lastPointCloudUpdateTime_.seconds());
      } else {
        RCLCPP_ERROR(nodeHandle_->get_logger(), "Could not get pose information from robot for time %f. Buffer empty?",
                     lastPointCloudUpdateTime_.seconds());
      }
      return;
    }
    robotPoseCovariance = Eigen::Map<const Eigen::MatrixXd>(poseMessage->pose.covariance.data(), 6, 6);
  }

  // Process point cloud.
  PointCloudType::Ptr pointCloudProcessed(new PointCloudType);
  Eigen::VectorXf measurementVariances;
  if (!sensorProcessor_->process(pointCloud, robotPoseCovariance, pointCloudProcessed, measurementVariances,
                                 pointCloudMsg->header.frame_id)) {
    if (!sensorProcessor_->isTfAvailableInBuffer()) {
      RCLCPP_INFO_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 10000,
                           "Waiting for tf transformation to be available. (Message is throttled, 10s.)");
      return;
    }
    RCLCPP_ERROR_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 10000,
                          "Point cloud could not be processed. (Throttled 10s)");
    resetMapUpdateTimer();
    return;
  }

  boost::recursive_mutex::scoped_lock scopedLock(map_.getRawDataMutex());

  // Update map location.
  updateMapLocation();

  // Update map from motion prediction.
  if (!updatePrediction(lastPointCloudUpdateTime_)) {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "Updating process noise failed.");
    resetMapUpdateTimer();
    return;
  }

  ElevationMap::Parameters mapParameters{map_.parameters_.getData()};

  // Clear the map if continuous clean-up was enabled.
  if (mapParameters.enableContinuousCleanup_) {
    RCLCPP_DEBUG(nodeHandle_->get_logger(), "Clearing elevation map before adding new point cloud.");
    map_.clear();
  }

  // Add point cloud to elevation map.
  if (!map_.add(pointCloudProcessed, measurementVariances, lastPointCloudUpdateTime_,
                Eigen::Affine3d(sensorProcessor_->transformationSensorToMap_))) {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "Adding point cloud to elevation map failed.");
    resetMapUpdateTimer();
    return;
  }

  if (publishPointCloud) {
    // Publish elevation map.
    map_.postprocessAndPublishRawElevationMap();
    if (isFusingEnabled()) {
      map_.fuseAll();
      map_.publishFusedElevationMap();
    }
  }

  resetMapUpdateTimer();
}

void ElevationMapping::mapUpdateTimerCallback() {
  const Parameters parameters{parameters_.getData()};
  if (!parameters.updatesEnabled_) {
    RCLCPP_WARN_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 10000,
                         "Updating of elevation map is disabled. (Warning message is throttled, 10s.)");
    map_.setTimestamp(nodeHandle_->now());
    map_.postprocessAndPublishRawElevationMap();
    return;
  }

  const rclcpp::Time time = nodeHandle_->now();
  if ((lastPointCloudUpdateTime_ - time) <=
      parameters.maxNoUpdateDuration_) {  // there were updates from sensordata, no need to force an update.
    return;
  }
  RCLCPP_WARN_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 5000,
                       "Elevation map is updated without data from the sensor. (Warning message is throttled, 5s.)");

  boost::recursive_mutex::scoped_lock scopedLock(map_.getRawDataMutex());

  stopMapUpdateTimer();

  // Update map from motion prediction.
  if (!updatePrediction(time)) {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "Updating process noise failed.");
    resetMapUpdateTimer();
    return;
  }

  // Publish elevation map.
  map_.postprocessAndPublishRawElevationMap();
  if (isFusingEnabled()) {
    map_.fuseAll();
    map_.publishFusedElevationMap();
  }

  resetMapUpdateTimer();
}

void ElevationMapping::publishFusedMapCallback() {
  if (!map_.hasFusedMapSubscribers()) {
    return;
  }
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Elevation map is fused and published from timer.");
  boost::recursive_mutex::scoped_lock scopedLock(map_.getFusedDataMutex());
  map_.fuseAll();
  map_.publishFusedElevationMap();
}

void ElevationMapping::visibilityCleanupCallback() {
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Elevation map is running visibility cleanup.");
  // Copy constructors for thread-safety.
  map_.visibilityCleanup(rclcpp::Time(lastPointCloudUpdateTime_));
}

void ElevationMapping::fuseEntireMapServiceCallback(const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/,
                                                    std::shared_ptr<std_srvs::srv::Empty::Response> /*response*/) {
  boost::recursive_mutex::scoped_lock scopedLock(map_.getFusedDataMutex());
  map_.fuseAll();
  map_.publishFusedElevationMap();
}

bool ElevationMapping::isFusingEnabled() {
  const Parameters parameters{parameters_.getData()};
  return parameters.isContinuouslyFusing_ && map_.hasFusedMapSubscribers();
}

bool ElevationMapping::updatePrediction(const rclcpp::Time& time) {
  const Parameters parameters{parameters_.getData()};
  if (parameters.ignoreRobotMotionUpdates_) {
    return true;
  }

  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Updating map with latest prediction from time %f.",
               robotPoseCache_.getLatestTime().seconds());

  if (time + parameters.timeTolerance_ < map_.getTimeOfLastUpdate()) {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "Requested update with time stamp %f, but time of last update was %f.", time.seconds(),
                 map_.getTimeOfLastUpdate().seconds());
    return false;
  } else if (time < map_.getTimeOfLastUpdate()) {
    RCLCPP_DEBUG(nodeHandle_->get_logger(), "Requested update with time stamp %f, but time of last update was %f. Ignoring update.",
                 time.seconds(), map_.getTimeOfLastUpdate().seconds());
    return true;
  }

  // Get robot pose at requested time.
  std::shared_ptr<const geometry_msgs::msg::PoseWithCovarianceStamped> poseMessage = robotPoseCache_.getElemBeforeTime(time);
  if (!poseMessage) {
    // Tell the user that either for the timestamp no pose is available or that the buffer is possibly empty
    if (robotPoseCache_.getOldestTime().seconds() > lastPointCloudUpdateTime_.seconds()) {
      RCLCPP_ERROR(nodeHandle_->get_logger(), "The oldest pose available is at %f, requested pose at %f",
                   robotPoseCache_.getOldestTime().seconds(), lastPointCloudUpdateTime_.seconds());
    } else {
      RCLCPP_ERROR(nodeHandle_->get_logger(), "Could not get pose information from robot for time %f. Buffer empty?",
                   lastPointCloudUpdateTime_.seconds());
    }
    return false;
  }

  kindr::HomTransformQuatD robotPose;
  kindr_ros::convertFromRosGeometryMsg(poseMessage->pose.pose, robotPose);
  // Covariance is stored in row-major in ROS
  Eigen::Matrix<double, 6, 6> robotPoseCovariance =
      Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(poseMessage->pose.covariance.data(), 6, 6);

  // Compute map variance update from motion prediction.
  robotMotionMapUpdater_.update(map_, robotPose, robotPoseCovariance, time);

  return true;
}

bool ElevationMapping::updateMapLocation() {
  const Parameters parameters{parameters_.getData()};
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Elevation map is checked for relocalization.");

  geometry_msgs::msg::PointStamped trackPoint;
  trackPoint.header.frame_id = parameters.trackPointFrameId_;
  trackPoint.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
  kindr_ros::convertToRosGeometryMsg(parameters.trackPoint_, trackPoint.point);
  geometry_msgs::msg::PointStamped trackPointTransformed;

  try {
    transformBuffer_->transform(trackPoint, trackPointTransformed, map_.getFrameId());
  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "%s", ex.what());
    return false;
  }

  kindr::Position3D position3d;
  kindr_ros::convertFromRosGeometryMsg(trackPointTransformed.point, position3d);
  grid_map::Position position = position3d.vector().head(2);
  map_.move(position);
  return true;
}

void ElevationMapping::getFusedSubmapServiceCallback(const std::shared_ptr<grid_map_msgs::srv::GetGridMap::Request> request,
                                                     std::shared_ptr<grid_map_msgs::srv::GetGridMap::Response> response) {
  grid_map::Position requestedSubmapPosition(request->position_x, request->position_y);
  grid_map::Length requestedSubmapLength(request->length_x, request->length_y);
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Elevation submap request: Position x=%f, y=%f, Length x=%f, y=%f.",
               requestedSubmapPosition.x(), requestedSubmapPosition.y(), requestedSubmapLength(0), requestedSubmapLength(1));
  boost::recursive_mutex::scoped_lock scopedLock(map_.getFusedDataMutex());
  map_.fuseArea(requestedSubmapPosition, requestedSubmapLength);

  bool isSuccess{false};
  grid_map::GridMap subMap = map_.getFusedGridMap().getSubmap(requestedSubmapPosition, requestedSubmapLength, isSuccess);
  scopedLock.unlock();

  if (request->layers.empty()) {
    response->map = *grid_map::GridMapRosConverter::toMessage(subMap);
  } else {
    response->map = *grid_map::GridMapRosConverter::toMessage(subMap, request->layers);
  }

  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Elevation submap responded with timestamp %f.", map_.getTimeOfLastFusion().seconds());
}

void ElevationMapping::getRawSubmapServiceCallback(const std::shared_ptr<grid_map_msgs::srv::GetGridMap::Request> request,
                                                   std::shared_ptr<grid_map_msgs::srv::GetGridMap::Response> response) {
  grid_map::Position requestedSubmapPosition(request->position_x, request->position_y);
  grid_map::Length requestedSubmapLength(request->length_x, request->length_y);
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Elevation raw submap request: Position x=%f, y=%f, Length x=%f, y=%f.",
               requestedSubmapPosition.x(), requestedSubmapPosition.y(), requestedSubmapLength(0), requestedSubmapLength(1));
  boost::recursive_mutex::scoped_lock scopedLock(map_.getRawDataMutex());

  bool isSuccess{false};
  grid_map::GridMap subMap = map_.getRawGridMap().getSubmap(requestedSubmapPosition, requestedSubmapLength, isSuccess);
  scopedLock.unlock();

  if (request->layers.empty()) {
    response->map = *grid_map::GridMapRosConverter::toMessage(subMap);
  } else {
    response->map = *grid_map::GridMapRosConverter::toMessage(subMap, request->layers);
  }
}

void ElevationMapping::disableUpdatesServiceCallback(const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/,
                                                     std::shared_ptr<std_srvs::srv::Empty::Response> /*response*/) {
  RCLCPP_INFO(nodeHandle_->get_logger(), "Disabling updates.");
  auto [parameters, parameterGuard]{parameters_.getDataToWrite()};
  parameters.updatesEnabled_ = false;
}

void ElevationMapping::enableUpdatesServiceCallback(const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/,
                                                    std::shared_ptr<std_srvs::srv::Empty::Response> /*response*/) {
  RCLCPP_INFO(nodeHandle_->get_logger(), "Enabling updates.");
  auto [parameters, parameterGuard]{parameters_.getDataToWrite()};
  parameters.updatesEnabled_ = true;
}

bool ElevationMapping::initializeElevationMap() {
  const Parameters parameters{parameters_.getData()};
  if (parameters.initializeElevationMap_) {
    if (static_cast<elevation_mapping::InitializationMethods>(parameters.initializationMethod_) ==
        elevation_mapping::InitializationMethods::PlanarFloorInitializer) {
      geometry_msgs::msg::TransformStamped transform;

      // Listen to transform between mapFrameId_ and targetFrameInitSubmap_ and use z value for initialization
      try {
        transform = transformBuffer_->lookupTransform(parameters.mapFrameId_, parameters.targetFrameInitSubmap_,
                                                      tf2::TimePointZero, tf2::durationFromSec(5.0));
        RCLCPP_DEBUG_STREAM(nodeHandle_->get_logger(),
                            "Initializing with x: " << transform.transform.translation.x
                                                    << " y: " << transform.transform.translation.y
                                                    << " z: " << transform.transform.translation.z);

        const grid_map::Position positionRobot(transform.transform.translation.x, transform.transform.translation.y);

        // Move map before we apply the height values.
        map_.move(positionRobot);

        map_.setRawSubmapHeight(positionRobot,
                                static_cast<float>(transform.transform.translation.z + parameters.initSubmapHeightOffset_),
                                static_cast<float>(parameters.initSubmapVariance_), parameters.lengthInXInitSubmap_,
                                parameters.lengthInYInitSubmap_);
        return true;
      } catch (const tf2::TransformException& ex) {
        RCLCPP_DEBUG(nodeHandle_->get_logger(), "%s", ex.what());
        RCLCPP_WARN(nodeHandle_->get_logger(),
                    "Could not initialize elevation map with constant height. (This warning can be ignored if TF tree is not available.)");
        return false;
      }
    }
  }
  return true;
}

void ElevationMapping::clearMapServiceCallback(const std::shared_ptr<std_srvs::srv::Empty::Request> /*request*/,
                                               std::shared_ptr<std_srvs::srv::Empty::Response> /*response*/) {
  RCLCPP_INFO(nodeHandle_->get_logger(), "Clearing map...");
  map_.clear();
  initializeElevationMap();
  RCLCPP_INFO(nodeHandle_->get_logger(), "Map cleared.");
}

void ElevationMapping::maskedReplaceServiceCallback(const std::shared_ptr<grid_map_msgs::srv::SetGridMap::Request> request,
                                                    std::shared_ptr<grid_map_msgs::srv::SetGridMap::Response> /*response*/) {
  const Parameters parameters{parameters_.getData()};
  RCLCPP_INFO(nodeHandle_->get_logger(), "Masked replacing of map.");
  grid_map::GridMap sourceMap;
  grid_map::GridMapRosConverter::fromMessage(request->map, sourceMap);

  // Use the supplied mask or do not use a mask
  grid_map::Matrix mask;
  if (sourceMap.exists(parameters.maskedReplaceServiceMaskLayerName_)) {
    mask = sourceMap[parameters.maskedReplaceServiceMaskLayerName_];
  } else {
    mask = Eigen::MatrixXf::Ones(sourceMap.getSize()(0), sourceMap.getSize()(1));
  }

  boost::recursive_mutex::scoped_lock scopedLockRawData(map_.getRawDataMutex());

  // Loop over all layers that should be set
  for (auto sourceLayerIterator = sourceMap.getLayers().begin(); sourceLayerIterator != sourceMap.getLayers().end();
       sourceLayerIterator++) {
    // skip "mask" layer
    if (*sourceLayerIterator == parameters.maskedReplaceServiceMaskLayerName_) {
      continue;
    }
    grid_map::Matrix& sourceLayer = sourceMap[*sourceLayerIterator];
    // Check if the layer exists in the elevation map
    if (map_.getRawGridMap().exists(*sourceLayerIterator)) {
      grid_map::Matrix& destinationLayer = map_.getRawGridMap()[*sourceLayerIterator];
      for (grid_map::GridMapIterator destinationIterator(map_.getRawGridMap()); !destinationIterator.isPastEnd(); ++destinationIterator) {
        const grid_map::Index destinationIndex(*destinationIterator);
        grid_map::Position position;
        map_.getRawGridMap().getPosition(*destinationIterator, position);

        if (!sourceMap.isInside(position)) {
          continue;
        }

        grid_map::Index sourceIndex;
        sourceMap.getIndex(position, sourceIndex);
        if (!std::isnan(mask(sourceIndex(0), sourceIndex(1)))) {
          destinationLayer(destinationIndex(0), destinationIndex(1)) = sourceLayer(sourceIndex(0), sourceIndex(1));
        }
      }
    } else {
      RCLCPP_ERROR(nodeHandle_->get_logger(), "Masked replace service: Layer %s does not exist!", sourceLayerIterator->c_str());
    }
  }
}

void ElevationMapping::saveMapServiceCallback(const std::shared_ptr<grid_map_msgs::srv::ProcessFile::Request> request,
                                              std::shared_ptr<grid_map_msgs::srv::ProcessFile::Response> response) {
  RCLCPP_INFO(nodeHandle_->get_logger(), "Saving map to file.");
  boost::recursive_mutex::scoped_lock scopedLock(map_.getFusedDataMutex());
  map_.fuseAll();
  const std::string ns = nodeHandle_->get_namespace();
  const std::string prefix = (ns == "/") ? "" : ns;
  std::string topic = prefix + "/elevation_map";
  if (!request->topic_name.empty()) {
    topic = prefix + "/" + request->topic_name;
  }
  response->success = grid_map::GridMapRosConverter::saveToBag(map_.getFusedGridMap(), request->file_path, topic);
  response->success =
      grid_map::GridMapRosConverter::saveToBag(map_.getRawGridMap(), request->file_path + "_raw", topic + "_raw") &&
      response->success;
}

void ElevationMapping::loadMapServiceCallback(const std::shared_ptr<grid_map_msgs::srv::ProcessFile::Request> request,
                                              std::shared_ptr<grid_map_msgs::srv::ProcessFile::Response> response) {
  RCLCPP_WARN(nodeHandle_->get_logger(), "Loading from bag file.");
  boost::recursive_mutex::scoped_lock scopedLockFused(map_.getFusedDataMutex());
  boost::recursive_mutex::scoped_lock scopedLockRaw(map_.getRawDataMutex());

  const std::string ns = nodeHandle_->get_namespace();
  const std::string prefix = (ns == "/") ? "" : ns;
  std::string topic = prefix;
  if (!request->topic_name.empty()) {
    topic += "/" + request->topic_name;
  } else {
    topic += "/elevation_map";
  }

  response->success = grid_map::GridMapRosConverter::loadFromBag(request->file_path, topic, map_.getFusedGridMap());
  response->success =
      grid_map::GridMapRosConverter::loadFromBag(request->file_path + "_raw", topic + "_raw", map_.getRawGridMap()) &&
      response->success;

  // Update timestamp for visualization in ROS
  map_.setTimestamp(nodeHandle_->now());
  map_.postprocessAndPublishRawElevationMap();
}

void ElevationMapping::reloadParametersServiceCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                                                       std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
  Parameters fallbackParameters{parameters_.getData()};

  const bool success{readParameters(true)};
  response->success = success;

  if (success) {
    response->message = "Successfully reloaded parameters!";
  } else {
    parameters_.setData(fallbackParameters);
    response->message = "Reloading parameters failed, reverted parameters to previous state!";
  }
}

void ElevationMapping::resetMapUpdateTimer() {
  const Parameters parameters{parameters_.getData()};
  stopMapUpdateTimer();
  rclcpp::Duration periodSinceLastUpdate = nodeHandle_->now() - map_.getTimeOfLastUpdate();
  if (periodSinceLastUpdate > parameters.maxNoUpdateDuration_ || periodSinceLastUpdate < rclcpp::Duration(0, 0)) {
    periodSinceLastUpdate = rclcpp::Duration::from_seconds(0.0);
  }
  rclcpp::Duration remaining = parameters.maxNoUpdateDuration_ - periodSinceLastUpdate;
  if (remaining <= rclcpp::Duration(0, 0)) {
    remaining = parameters.maxNoUpdateDuration_;
  }
  if (remaining.nanoseconds() > 0) {
    mapUpdateTimer_ = nodeHandle_->create_wall_timer(
        std::chrono::nanoseconds(remaining.nanoseconds()),
        std::bind(&ElevationMapping::mapUpdateTimerCallback, this));
  }
}

void ElevationMapping::stopMapUpdateTimer() {
  if (mapUpdateTimer_) {
    mapUpdateTimer_->cancel();
  }
}

}  // namespace elevation_mapping
