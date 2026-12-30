#pragma once

#include <cstdint>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <libobsensor/h/ObTypes.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace gemini
{
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;
using geometry_msgs::msg::TransformStamped;

constexpr char kDepthFrame[] = "camera_depth_optical_frame";
constexpr char kColorFrame[] = "camera_color_optical_frame";

CameraInfo camera_info(const OBCameraIntrinsic & k, const OBCameraDistortion & d, const char * frame);
std::vector<TransformStamped> static_transforms(const OBD2CTransform & d2c, bool color);
Image depth_image(const CameraInfo & info, const uint16_t * pixels, float mm_per_unit);
PointCloud2 point_cloud(const Image & depth, const CameraInfo & info);
}  // namespace gemini
