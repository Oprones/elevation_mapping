/*
 * SensorProcessorBase.cpp
 *
 *  Created on: Jun 6, 2014
 *      Author: Péter Fankhauser, Hannes Keller
 *   Institute: ETH Zurich, ANYbotics
 */

#include "elevation_mapping/sensor_processors/SensorProcessorBase.hpp"

// PCL
#include <pcl/common/io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/pcl_base.h>

// TF2
#include <tf2_eigen/tf2_eigen.hpp>

// STL
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "elevation_mapping/PointXYZRGBConfidenceRatio.hpp"

namespace elevation_mapping {

SensorProcessorBase::SensorProcessorBase(std::shared_ptr<rclcpp::Node>& nodeHandle, const GeneralParameters& generalConfig,
                                         std::string parameterPrefix)
    : nodeHandle_(nodeHandle),
      parameterPrefix_(std::move(parameterPrefix)),
      transformBuffer_(std::make_shared<tf2_ros::Buffer>(nodeHandle_->get_clock())),
      transformListener_(std::make_shared<tf2_ros::TransformListener>(*transformBuffer_)),
      firstTfAvailable_(false) {
  pcl::console::setVerbosityLevel(pcl::console::L_ERROR);
  transformationSensorToMap_.setIdentity();
  generalParameters_ = generalConfig;
  RCLCPP_DEBUG(nodeHandle_->get_logger(),
               "Sensor processor general parameters are:\n\t- robot_base_frame_id: %s\n\t- map_frame_id: %s",
               generalConfig.robotBaseFrameId_.c_str(), generalConfig.mapFrameId_.c_str());
}

SensorProcessorBase::~SensorProcessorBase() = default;

bool SensorProcessorBase::readParameters() {
  Parameters parameters;
  getOrDeclareParam("sensor_processor.ignore_points_above", parameters.ignorePointsUpperThreshold_,
                    std::numeric_limits<double>::infinity());
  getOrDeclareParam("sensor_processor.ignore_points_below", parameters.ignorePointsLowerThreshold_,
                    -std::numeric_limits<double>::infinity());

  getOrDeclareParam("sensor_processor.apply_voxelgrid_filter", parameters.applyVoxelGridFilter_, false);
  double voxelgridFilterSize = 0.0;
  getOrDeclareParam("sensor_processor.voxelgrid_filter_size", voxelgridFilterSize, 0.0);
  parameters.sensorParameters_["voxelgrid_filter_size"] = voxelgridFilterSize;
  parameters_.setData(parameters);
  return true;
}

bool SensorProcessorBase::process(const PointCloudType::ConstPtr pointCloudInput, const Eigen::Matrix<double, 6, 6>& robotPoseCovariance,
                                  const PointCloudType::Ptr pointCloudMapFrame, Eigen::VectorXf& variances, std::string sensorFrame) {
  sensorFrameId_ = std::move(sensorFrame);
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Sensor Processor processing for frame %s", sensorFrameId_.c_str());

  // Update transformation at timestamp of pointcloud
  const rclcpp::Time timeStamp(1000ULL * pointCloudInput->header.stamp, RCL_ROS_TIME);
  if (!updateTransformations(timeStamp)) {
    return false;
  }

  // Transform into sensor frame.
  PointCloudType::Ptr pointCloudSensorFrame(new PointCloudType);
  transformPointCloud(pointCloudInput, pointCloudSensorFrame, sensorFrameId_);

  // Remove Nans (optional voxel grid filter)
  filterPointCloud(pointCloudSensorFrame);

  // Specific filtering per sensor type
  filterPointCloudSensorType(pointCloudSensorFrame);

  // Remove outside limits in map frame
  if (!transformPointCloud(pointCloudSensorFrame, pointCloudMapFrame, generalParameters_.mapFrameId_)) {
    return false;
  }
  std::vector<PointCloudType::Ptr> pointClouds({pointCloudMapFrame, pointCloudSensorFrame});
  removePointsOutsideLimits(pointCloudMapFrame, pointClouds);

  // Compute variances
  return computeVariances(pointCloudSensorFrame, robotPoseCovariance, variances);
}

bool SensorProcessorBase::updateTransformations(const rclcpp::Time& timeStamp) {
  const tf2::TimePoint tfTime(std::chrono::nanoseconds(timeStamp.nanoseconds()));
  const tf2::Duration timeout = tf2::durationFromSec(1.0);
  try {
    geometry_msgs::msg::TransformStamped transformTf =
        transformBuffer_->lookupTransform(generalParameters_.mapFrameId_, sensorFrameId_, tfTime, timeout);
    Eigen::Isometry3d transform = tf2::transformToEigen(transformTf);
    transformationSensorToMap_ = Eigen::Affine3d(transform.matrix());

    transformTf = transformBuffer_->lookupTransform(generalParameters_.robotBaseFrameId_, sensorFrameId_, tfTime, timeout);
    transform = tf2::transformToEigen(transformTf);
    rotationBaseToSensor_.setMatrix(transform.rotation().matrix());
    translationBaseToSensorInBaseFrame_.toImplementation() = transform.translation();

    transformTf = transformBuffer_->lookupTransform(generalParameters_.mapFrameId_, generalParameters_.robotBaseFrameId_, tfTime, timeout);
    transform = tf2::transformToEigen(transformTf);
    rotationMapToBase_.setMatrix(transform.rotation().matrix());
    translationMapToBaseInMapFrame_.toImplementation() = transform.translation();

    if (!firstTfAvailable_) {
      firstTfAvailable_ = true;
    }

    return true;
  } catch (const tf2::TransformException& ex) {
    if (!firstTfAvailable_) {
      return false;
    }
    RCLCPP_ERROR(nodeHandle_->get_logger(), "%s", ex.what());
    return false;
  }
}

bool SensorProcessorBase::transformPointCloud(PointCloudType::ConstPtr pointCloud, PointCloudType::Ptr pointCloudTransformed,
                                              const std::string& targetFrame) {
  const rclcpp::Time timeStamp(1000ULL * pointCloud->header.stamp, RCL_ROS_TIME);
  const tf2::TimePoint tfTime(std::chrono::nanoseconds(timeStamp.nanoseconds()));
  const std::string inputFrameId(pointCloud->header.frame_id);

  geometry_msgs::msg::TransformStamped transformTf;
  try {
    transformTf = transformBuffer_->lookupTransform(targetFrame, inputFrameId, tfTime, tf2::durationFromSec(1.0));
  } catch (const tf2::TransformException& ex) {
    RCLCPP_ERROR(nodeHandle_->get_logger(), "%s", ex.what());
    return false;
  }

  Eigen::Affine3d transform(tf2::transformToEigen(transformTf).matrix());
  pcl::transformPointCloud(*pointCloud, *pointCloudTransformed, transform.cast<float>());
  pointCloudTransformed->header.frame_id = targetFrame;

  RCLCPP_DEBUG_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 5000,
                        "Point cloud transformed to frame %s for time stamp %f.", targetFrame.c_str(),
                        pointCloudTransformed->header.stamp / 1000.0);
  return true;
}

void SensorProcessorBase::removePointsOutsideLimits(PointCloudType::ConstPtr reference, std::vector<PointCloudType::Ptr>& pointClouds) {
  const Parameters parameters{parameters_.getData()};
  if (!std::isfinite(parameters.ignorePointsLowerThreshold_) && !std::isfinite(parameters.ignorePointsUpperThreshold_)) {
    return;
  }
  RCLCPP_DEBUG(nodeHandle_->get_logger(), "Limiting point cloud to the height interval of [%f, %f] relative to the robot base.",
               parameters.ignorePointsLowerThreshold_, parameters.ignorePointsUpperThreshold_);

  pcl::PassThrough<pcl::PointXYZRGBConfidenceRatio> passThroughFilter(true);
  passThroughFilter.setInputCloud(reference);
  passThroughFilter.setFilterFieldName("z");
  double relativeLowerThreshold = translationMapToBaseInMapFrame_.z() + parameters.ignorePointsLowerThreshold_;
  double relativeUpperThreshold = translationMapToBaseInMapFrame_.z() + parameters.ignorePointsUpperThreshold_;
  passThroughFilter.setFilterLimits(relativeLowerThreshold, relativeUpperThreshold);
  pcl::IndicesPtr insideIndeces(new std::vector<int>);
  passThroughFilter.filter(*insideIndeces);

  for (auto& pointCloud : pointClouds) {
    pcl::ExtractIndices<pcl::PointXYZRGBConfidenceRatio> extractIndicesFilter;
    extractIndicesFilter.setInputCloud(pointCloud);
    extractIndicesFilter.setIndices(insideIndeces);
    PointCloudType tempPointCloud;
    extractIndicesFilter.filter(tempPointCloud);
    pointCloud->swap(tempPointCloud);
  }

  RCLCPP_DEBUG(nodeHandle_->get_logger(), "removePointsOutsideLimits() reduced point cloud to %i points.",
               static_cast<int>(pointClouds[0]->size()));
}

bool SensorProcessorBase::filterPointCloud(const PointCloudType::Ptr pointCloud) {
  const Parameters parameters{parameters_.getData()};
  PointCloudType tempPointCloud;

  // Remove nan points.
  std::vector<int> indices;
  if (!pointCloud->is_dense) {
    pcl::removeNaNFromPointCloud(*pointCloud, tempPointCloud, indices);
    tempPointCloud.is_dense = true;
    pointCloud->swap(tempPointCloud);
  }

  // Reduce points using VoxelGrid filter.
  if (parameters.applyVoxelGridFilter_) {
    pcl::VoxelGrid<pcl::PointXYZRGBConfidenceRatio> voxelGridFilter;
    voxelGridFilter.setInputCloud(pointCloud);
    double filter_size = parameters.sensorParameters_.at("voxelgrid_filter_size");
    voxelGridFilter.setLeafSize(filter_size, filter_size, filter_size);
    voxelGridFilter.filter(tempPointCloud);
    pointCloud->swap(tempPointCloud);
  }
  RCLCPP_DEBUG_THROTTLE(nodeHandle_->get_logger(), *nodeHandle_->get_clock(), 2000,
                        "cleanPointCloud() reduced point cloud to %i points.", static_cast<int>(pointCloud->size()));
  return true;
}

bool SensorProcessorBase::filterPointCloudSensorType(const PointCloudType::Ptr /*pointCloud*/) {
  return true;
}

} /* namespace elevation_mapping */
