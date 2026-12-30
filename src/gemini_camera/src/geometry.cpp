#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace gemini
{
CameraInfo camera_info(const OBCameraIntrinsic & k, const OBCameraDistortion & d, const char * frame)
{
  if (k.width <= 0 || k.height <= 0 || !(k.fx > 0 && k.fy > 0) ||
    !std::isfinite(k.fx + k.fy + k.cx + k.cy))
  {
    throw std::runtime_error("Invalid factory intrinsics");
  }
  CameraInfo info;
  info.header.frame_id = frame;
  info.width = k.width;
  info.height = k.height;
  info.distortion_model = "plumb_bob";
  info.d = {d.k1, d.k2, d.p1, d.p2, d.k3};
  if (d.k4 != 0 || d.k5 != 0 || d.k6 != 0) {
    info.distortion_model = "rational_polynomial";
    info.d.insert(info.d.end(), {d.k4, d.k5, d.k6});
  }
  info.k = {k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1};
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {k.fx, 0, k.cx, 0, 0, k.fy, k.cy, 0, 0, 0, 1, 0};
  return info;
}

std::vector<TransformStamped> static_transforms(const OBD2CTransform & d2c, bool color)
{
  TransformStamped depth;
  depth.header.frame_id = "camera_link";
  depth.child_frame_id = kDepthFrame;
  // Optical axes (right, down, forward) expressed in link axes (forward, left, up).
  depth.transform.rotation = tf2::toMsg(tf2::Quaternion(-0.5, 0.5, -0.5, 0.5));
  if (!color) {
    return {depth};
  }

  const auto & r = d2c.rot;
  const auto & t = d2c.trans;
  tf2::Matrix3x3 rotation(r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]);
  if (!(std::abs(rotation.determinant() - 1.0) < 0.01) ||
    !std::isfinite(t[0] + t[1] + t[2]))
  {
    throw std::runtime_error("Invalid depth-to-color calibration");
  }
  // SDK gives p_color = R * p_depth + t (mm). TF needs the pose of color in depth.
  tf2::Transform depth_to_color(rotation, tf2::Vector3(t[0], t[1], t[2]) * 0.001);
  TransformStamped rgb;
  rgb.header.frame_id = kDepthFrame;
  rgb.child_frame_id = kColorFrame;
  rgb.transform = tf2::toMsg(depth_to_color.inverse());
  return {depth, rgb};
}

Image depth_image(const CameraInfo & info, const uint16_t * pixels, float mm_per_unit)
{
  if (!std::isfinite(mm_per_unit) || mm_per_unit <= 0) {
    throw std::runtime_error("Invalid depth unit");
  }
  Image image;
  image.header = info.header;
  image.width = info.width;
  image.height = info.height;
  image.encoding = "16UC1";
  image.step = 2 * image.width;
  image.data.resize(image.step * image.height);
  if (mm_per_unit == 1.0f) {
    std::memcpy(image.data.data(), pixels, image.data.size());
  } else {
    for (size_t i = 0; i < image.data.size() / 2; ++i) {
      const float value = std::round(pixels[i] * mm_per_unit);
      const uint16_t mm = value > 65535 ? 0 : static_cast<uint16_t>(value);
      std::memcpy(&image.data[2 * i], &mm, sizeof(mm));
    }
  }
  return image;
}

PointCloud2 point_cloud(const Image & depth, const CameraInfo & info)
{
  // Gemini delivers rectified depth. Keep its pixel grid and mark missing samples as NaN.
  PointCloud2 cloud;
  cloud.header = depth.header;
  cloud.height = depth.height;
  cloud.width = depth.width;
  cloud.is_dense = false;
  using Field = sensor_msgs::msg::PointField;
  sensor_msgs::PointCloud2Modifier(cloud).setPointCloud2Fields(
    3, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1, Field::FLOAT32);
  const float inv_fx = 1.0 / info.k[0], inv_fy = 1.0 / info.k[4];
  const float cx = info.k[2], cy = info.k[5];
  auto * output = cloud.data.data();
  for (uint32_t v = 0; v < depth.height; ++v) {
    const float y = (v - cy) * inv_fy;
    for (uint32_t u = 0; u < depth.width; ++u) {
      uint16_t mm;
      std::memcpy(&mm, &depth.data[v * depth.step + 2 * u], sizeof(mm));
      const float z = mm ? mm * 0.001f : std::numeric_limits<float>::quiet_NaN();
      const float xyz[3] = {(u - cx) * inv_fx * z, y * z, z};
      std::memcpy(output, xyz, sizeof(xyz));
      output += sizeof(xyz);
    }
  }
  return cloud;
}
}  // namespace gemini
