/*
 * SensorProcessorBase.hpp
 *
 *  Created on: Jun 6, 2014
 *      Author: Péter Fankhauser, Hannes Keller
 *   Institute: ETH Zurich, ANYbotics
 */

#pragma once

// ROS 2
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// Eigen
#include <Eigen/Core>
#include <Eigen/Geometry>

// Kindr
#include <kindr/Core>

// STL
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

// Elevation Mapping
#include "elevation_mapping/PointXYZRGBConfidenceRatio.hpp"
#include "elevation_mapping/ThreadSafeDataWrapper.hpp"

namespace elevation_mapping {

/*!
 * Generic Sensor processor base class. Provides functionalities
 * common to all sensors and defines the interface for specialized
 * sensor processor classes.
 */
class SensorProcessorBase {
 public:
  using Ptr = std::unique_ptr<SensorProcessorBase>;
  friend class ElevationMapping;
  friend class Input;

  struct GeneralParameters {
    std::string robotBaseFrameId_;
    std::string mapFrameId_;

    explicit GeneralParameters(std::string robotBaseFrameId = "robot", std::string mapFrameId = "map")
        : robotBaseFrameId_(std::move(robotBaseFrameId)), mapFrameId_(std::move(mapFrameId)) {}
  };

  /*!
   * Constructor.
   * @param nodeHandle the ROS 2 node.
   * @param generalConfig General parameters that the sensor processor must know in order to work.
   * @param parameterPrefix Optional dot-terminated prefix for parameter lookup (e.g., "input_sources.lidar.").
   */
  SensorProcessorBase(std::shared_ptr<rclcpp::Node>& nodeHandle, const GeneralParameters& generalConfig,
                      std::string parameterPrefix = "");

  /*!
   * Destructor.
   */
  virtual ~SensorProcessorBase();

  /*!
   * Processes the point cloud.
   * @param[in] pointCloudInput the input point cloud.
   * @param[in] robotPoseCovariance the robot pose covariance matrix.
   * @param[out] pointCloudMapFrame the processed point cloud in map frame.
   * @param[out] variances the measurement variances expressed in the target frame.
   * @param[in] sensorFrame the frame of the sensor.
   * @return true if successful.
   */
  bool process(PointCloudType::ConstPtr pointCloudInput, const Eigen::Matrix<double, 6, 6>& robotPoseCovariance,
               PointCloudType::Ptr pointCloudMapFrame, Eigen::VectorXf& variances, std::string sensorFrame);

  /*!
   * Checks if a valid tf transformation was received since startup.
   * @return True if there was one valid tf transformation.
   */
  bool isTfAvailableInBuffer() const { return firstTfAvailable_; }

 protected:
  /*!
   * Reads and verifies the parameters.
   * @return true if successful.
   */
  virtual bool readParameters();

  /*!
   * Filters the point cloud regardless of the sensor type. Removes NaN values.
   * Optionally, applies voxelGridFilter to reduce number of points in
   * the point cloud.
   * @param pointCloud the point cloud to clean.
   * @return true if successful.
   */
  bool filterPointCloud(PointCloudType::Ptr pointCloud);

  /*!
   * Sensor specific point cloud cleaning.
   * @param pointCloud the point cloud to clean.
   * @return true if successful.
   */
  virtual bool filterPointCloudSensorType(PointCloudType::Ptr pointCloud);

  /*!
   * Computes the elevation map height variances for each point in a point cloud with the
   * sensor model and the robot pose covariance.
   * @param[in] pointCloud the point cloud for which the variances are computed.
   * @param[in] robotPoseCovariance the robot pose covariance matrix.
   * @param[out] variances the elevation map height variances.
   * @return true if successful.
   */
  virtual bool computeVariances(PointCloudType::ConstPtr pointCloud, const Eigen::Matrix<double, 6, 6>& robotPoseCovariance,
                                Eigen::VectorXf& variances) = 0;

  /*!
   * Update the transformations for a given time stamp.
   * @param timeStamp the time stamp for the transformation.
   * @return true if successful.
   */
  bool updateTransformations(const rclcpp::Time& timeStamp);

  /*!
   * Transforms the point cloud to a target frame.
   * @param[in] pointCloud the point cloud to be transformed.
   * @param[out] pointCloudTransformed the resulting point cloud after transformation.
   * @param[in] targetFrame the desired target frame.
   * @return true if successful.
   */
  bool transformPointCloud(PointCloudType::ConstPtr pointCloud, PointCloudType::Ptr pointCloudTransformed, const std::string& targetFrame);

  /*!
   * Removes points with z-coordinate above a limit in map frame.
   * @param[in] reference reference point cloud in map frame.
   * @param[in/out] pointClouds the point clouds to be cropped.
   */
  void removePointsOutsideLimits(PointCloudType::ConstPtr reference, std::vector<PointCloudType::Ptr>& pointClouds);

  template <typename T>
  void getOrDeclareParam(const std::string& name, T& value, const T& defaultValue) {
    const std::string fullName = parameterPrefix_ + name;
    if (!nodeHandle_->has_parameter(fullName)) {
      nodeHandle_->declare_parameter<T>(fullName, defaultValue);
    }
    nodeHandle_->get_parameter(fullName, value);
  }

  //! ROS 2 node handle.
  std::shared_ptr<rclcpp::Node> nodeHandle_;

  //! Parameter namespace prefix (e.g. "" or "input_sources.lidar.").
  std::string parameterPrefix_;

  //! TF2 buffer and transform listener.
  std::shared_ptr<tf2_ros::Buffer> transformBuffer_;
  std::shared_ptr<tf2_ros::TransformListener> transformListener_;

  //! Rotation from Base to Sensor frame (C_SB)
  kindr::RotationMatrixD rotationBaseToSensor_;

  //! Translation from Base to Sensor in Base frame (B_r_BS)
  kindr::Position3D translationBaseToSensorInBaseFrame_;

  //! Rotation from (elevation) Map to Base frame (C_BM)
  kindr::RotationMatrixD rotationMapToBase_;

  //! Translation from Map to Base in Map frame (M_r_MB)
  kindr::Position3D translationMapToBaseInMapFrame_;

  //! Transformation from Sensor to Map frame
  Eigen::Affine3d transformationSensorToMap_;

  GeneralParameters generalParameters_;

  struct Parameters {
    //! Ignore points above this height in map frame.
    double ignorePointsUpperThreshold_{std::numeric_limits<double>::infinity()};

    //! Ignore points below this height in map frame.
    double ignorePointsLowerThreshold_{-std::numeric_limits<double>::infinity()};

    //! Use VoxelGrid filter to cleanup pointcloud if true.
    bool applyVoxelGridFilter_{false};

    //! Sensor parameters.
    std::unordered_map<std::string, double> sensorParameters_;
  };
  ThreadSafeDataWrapper<Parameters> parameters_;

  //! TF frame id of the range sensor for the point clouds.
  std::string sensorFrameId_;

  //! Indicates if the requested tf transformation was available.
  bool firstTfAvailable_;
};

} /* namespace elevation_mapping */
