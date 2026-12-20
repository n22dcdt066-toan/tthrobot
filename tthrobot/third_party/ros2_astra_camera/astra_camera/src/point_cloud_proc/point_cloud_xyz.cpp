// Copyright (c) 2008, Willow Garage, Inc.
// All rights reserved.
//
// Software License Agreement (BSD License 2.0)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided
//    with the distribution.
//  * Neither the name of the Willow Garage nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cstring>
#include <memory>
#include <vector>

#include <image_transport/image_transport.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <image_geometry/pinhole_camera_model.hpp>
#include "astra_camera/point_cloud_proc/point_cloud_xyz.h"

namespace astra_camera {

PointCloudXyzNode::PointCloudXyzNode(rclcpp::Node *const node,
                                     std::shared_ptr<Parameters> parameters)
    : node_(node), parameters_(std::move(parameters)) {
  // Read parameters
  setAndGetNodeParameter<int>(parameters_, queue_size_, "queue_size", 5);
  std::string point_cloud_qos;
  std::string depth_qos;
  setAndGetNodeParameter<std::string>(parameters_, point_cloud_qos, "point_cloud_qos",
                                      "default");
  setAndGetNodeParameter<std::string>(parameters_, depth_qos, "depth_qos", "default");
  depth_qos_profile_ = getRMWQosProfileFromString(depth_qos);
  // Monitor whether anyone is subscribed to the output
  // TODO(ros2) Implement when SubscriberStatusCallback is available
  // ros::SubscriberStatusCallback connect_cb = boost::bind(&PointCloudXyzNode::connectCb, this);
  connectCb();

  // Make sure we don't enter connectCb() between advertising and assigning to pub_point_cloud_
  std::scoped_lock<decltype(connect_mutex_)> lock(connect_mutex_);
  // TODO(ros2) Implement when SubscriberStatusCallback is available
  point_cloud_qos_profile_ = getRMWQosProfileFromString(point_cloud_qos);
  pub_point_cloud_ = node_->create_publisher<PointCloud2>(
      "depth/points", rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(point_cloud_qos_profile_),
                                  point_cloud_qos_profile_));
}

template <typename T>
void PointCloudXyzNode::convertDepth(const sensor_msgs::msg::Image::ConstSharedPtr &depth_msg,
                                     sensor_msgs::msg::PointCloud2::SharedPtr &cloud_msg,
                                     const image_geometry::PinholeCameraModel &model,
                                     double range_max) {
  // Use correct principal point from calibration
  auto center_x = static_cast<float>(model.cx());
  auto center_y = static_cast<float>(model.cy());

  // Combine unit conversion (if necessary) with scaling by focal length for computing (X,Y)
  double unit_scaling = DepthTraits<T>::toMeters(T(1));
  auto constant_x = static_cast<float>(unit_scaling / model.fx());
  auto constant_y = static_cast<float>(unit_scaling / model.fy());

  constexpr int kStride = 2;
  const int height = static_cast<int>(depth_msg->height);
  const int width = static_cast<int>(depth_msg->width);
  std::vector<float> valid_xyz;
  valid_xyz.reserve(((height + kStride - 1) / kStride) * ((width + kStride - 1) / kStride) * 3);

  const T *depth_row = reinterpret_cast<const T *>(&depth_msg->data[0]);
  const int row_step = static_cast<int>(depth_msg->step / sizeof(T));
  for (int v = 0; v < height; v += kStride, depth_row += row_step * kStride) {
    for (int u = 0; u < width; u += kStride) {
      T depth = depth_row[u];

      // Skip invalid depth pixels to keep the cloud dense and compact for SHM transport.
      if (!DepthTraits<T>::valid(depth)) {
        if (range_max != 0.0) {
          depth = DepthTraits<T>::fromMeters(range_max);
        } else {
          continue;
        }
      }

      valid_xyz.push_back((static_cast<float>(u) - center_x) * depth * constant_x);
      valid_xyz.push_back((static_cast<float>(v) - center_y) * depth * constant_y);
      valid_xyz.push_back(DepthTraits<T>::toMeters(depth));
    }
  }

  const uint32_t num_pts = static_cast<uint32_t>(valid_xyz.size() / 3);
  cloud_msg->height = 1;
  cloud_msg->width = num_pts;
  cloud_msg->is_dense = true;
  cloud_msg->is_bigendian = false;
  cloud_msg->point_step = 12;
  cloud_msg->row_step = 12 * num_pts;
  cloud_msg->data.resize(valid_xyz.size() * sizeof(float));
  if (!valid_xyz.empty()) {
    std::memcpy(cloud_msg->data.data(), valid_xyz.data(), cloud_msg->data.size());
  }
}

// Handles (un)subscribing when clients (un)subscribe
void PointCloudXyzNode::connectCb() {
  std::scoped_lock<decltype(connect_mutex_)> lock(connect_mutex_);
  if (!sub_depth_) {
    auto custom_qos = depth_qos_profile_;
    custom_qos.depth = queue_size_;

    sub_depth_ = image_transport::create_camera_subscription(
        node_, "depth/image_raw",
        [this](const sensor_msgs::msg::Image::ConstSharedPtr &msg,
               const sensor_msgs::msg::CameraInfo::ConstSharedPtr &info) { depthCb(msg, info); },
        "raw", custom_qos);
  }
}

void PointCloudXyzNode::depthCb(const Image::ConstSharedPtr &depth_msg,
                                const CameraInfo::ConstSharedPtr &info_msg) {
  // Throttle 30 Hz camera stream to ~10 Hz so PointCloud2 stays well within SHM/UDP limits.
  if ((frame_count_++ % 3) != 0) {
    return;
  }

  auto cloud_msg = std::make_shared<PointCloud2>();
  cloud_msg->header = depth_msg->header;
  cloud_msg->fields.resize(3);
  cloud_msg->fields[0].name = "x";
  cloud_msg->fields[0].offset = 0;
  cloud_msg->fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
  cloud_msg->fields[0].count = 1;
  cloud_msg->fields[1].name = "y";
  cloud_msg->fields[1].offset = 4;
  cloud_msg->fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
  cloud_msg->fields[1].count = 1;
  cloud_msg->fields[2].name = "z";
  cloud_msg->fields[2].offset = 8;
  cloud_msg->fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
  cloud_msg->fields[2].count = 1;

  // Update camera model
  model_.fromCameraInfo(info_msg);

  // Convert Depth Image to Pointcloud
  if (depth_msg->encoding == enc::TYPE_16UC1) {
    convertDepth<uint16_t>(depth_msg, cloud_msg, model_);
  } else if (depth_msg->encoding == enc::TYPE_32FC1) {
    convertDepth<float>(depth_msg, cloud_msg, model_);
  } else {
    RCLCPP_ERROR(logger_, "Depth image has unsupported encoding [%s]", depth_msg->encoding.c_str());
    return;
  }

  pub_point_cloud_->publish(*cloud_msg);
}

}  // namespace astra_camera
