#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "geometry.hpp"

namespace gemini
{
TEST(Gemini, OrganizedCloudUsesMetresAndPreservesInvalidSamples)
{
  auto info = camera_info({2, 4, 1, 1, 3, 2}, {}, kDepthFrame);
  info.header.stamp.sec = 45;
  const uint16_t pixels[] = {2000, 0, 1000, 500, 1000, 3000};
  const auto image = depth_image(info, pixels, 1);
  const auto cloud = point_cloud(image, info);
  EXPECT_EQ(cloud.width, 3u);
  EXPECT_EQ(cloud.height, 2u);
  EXPECT_EQ(cloud.row_step, 36u);
  EXPECT_EQ(cloud.data.size(), 72u);
  EXPECT_EQ(cloud.header, info.header);
  EXPECT_FALSE(cloud.is_dense);
  sensor_msgs::PointCloud2ConstIterator<float> xyz(cloud, "x");
  EXPECT_FLOAT_EQ(xyz[0], -1);
  EXPECT_FLOAT_EQ(xyz[1], -0.5);
  EXPECT_FLOAT_EQ(xyz[2], 2);
  ++xyz;
  for (int i = 0; i < 3; ++i) {EXPECT_TRUE(std::isnan(xyz[i]));}
  xyz += 3;
  EXPECT_FLOAT_EQ(xyz[0], 0);
  EXPECT_FLOAT_EQ(xyz[1], 0);
  EXPECT_FLOAT_EQ(xyz[2], 1);
}

TEST(Gemini, UnitAndCalibration)
{
  const OBCameraDistortion d{1, 2, 3, 0, 0, 0, 4, 5};
  auto info = camera_info({10, 11, 1, 1, 2, 1}, d, kColorFrame);
  EXPECT_EQ(info.d, (std::vector<double>{1, 2, 4, 5, 3}));
  EXPECT_DOUBLE_EQ(info.p[5], 11);
  const uint16_t pixels[] = {2500, 0};
  const auto image = depth_image(info, pixels, 0.1f);
  uint16_t mm;
  std::memcpy(&mm, image.data.data(), sizeof(mm));
  EXPECT_EQ(mm, 250u);
  EXPECT_THROW(depth_image(info, pixels, 0), std::runtime_error);
  EXPECT_THROW(camera_info({}, {}, kDepthFrame), std::runtime_error);
}

TEST(Gemini, OpticalAxesAndInverseExtrinsics)
{
  OBD2CTransform d2c{{0,-1,0, 1,0,0, 0,0,1}, {10,20,30}};
  auto transforms = static_transforms(d2c, true);
  ASSERT_EQ(transforms.size(), 2u);
  tf2::Transform depth, color;
  tf2::fromMsg(transforms[0].transform, depth);
  tf2::fromMsg(transforms[1].transform, color);
  EXPECT_NEAR((depth * tf2::Vector3(1, 2, 3) - tf2::Vector3(3, -1, -2)).length(), 0, 1e-6);
  EXPECT_NEAR((color * tf2::Vector3(0.01, 1.02, 0.03) - tf2::Vector3(1, 0, 0)).length(), 0, 1e-6);
  EXPECT_EQ(static_transforms({}, false).size(), 1u);
  EXPECT_THROW(static_transforms({}, true), std::runtime_error);
}
}  // namespace gemini
