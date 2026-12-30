#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>

#include <libobsensor/ObSensor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include "geometry.hpp"

namespace gemini
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class Gemini : public rclcpp::Node
{
public:
  Gemini() : Node("gemini"), tf_(this)
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    fps_ = declare_parameter<int>("fps", 30, startup);
    const auto qos = rclcpp::QoS(2).reliable();
    depth_ = create_publisher<Image>("depth/image_raw", qos);
    depth_info_ = create_publisher<CameraInfo>("depth/camera_info", qos);
    if (declare_parameter<bool>("enable_color", true, startup)) {
      color_ = create_publisher<Image>("color/image_raw", qos);
      color_info_ = create_publisher<CameraInfo>("color/camera_info", qos);
    }
    if (declare_parameter<bool>("enable_point_cloud", true, startup)) {
      points_ = create_publisher<PointCloud2>("depth/points", qos);
    }
  }

  void run(rclcpp::Executor & executor)
  {
    ob::Context::setLoggerSeverity(OB_LOG_SEVERITY_ERROR);
    ob::Context::setLoggerToFile(OB_LOG_SEVERITY_OFF, "");
    ob::Context context;
    auto devices = context.queryDeviceList();
    std::shared_ptr<ob::Device> device;
    for (uint32_t i = 0; i < devices->deviceCount(); ++i) {
      if (devices->vid(i) == 0x2bc5 && devices->pid(i) == 0x0614) {
        device = devices->getDevice(i);
        break;
      }
    }
    if (!device) {
      throw std::runtime_error("未找到 Gemini 一代 (2bc5:0614)，请检查 USB 连接与权限");
    }
    const auto info = device->getDeviceInfo();
    RCLCPP_INFO(get_logger(), "Gemini %s, firmware %s", info->name(), info->firmwareVersion());
    ob::Pipeline pipeline(device);
    auto config = std::make_shared<ob::Config>();
    // The camera advertises Y11 on USB. SDK v1 unpacks it to 16 bits per pixel.
    config->enableStream(pipeline.getStreamProfileList(OB_SENSOR_DEPTH)->
      getVideoStreamProfile(640, 400, OB_FORMAT_Y11, fps_));
    if (color_) {
      config->enableStream(pipeline.getStreamProfileList(OB_SENSOR_COLOR)->
        getVideoStreamProfile(640, 480, OB_FORMAT_RGB, fps_));
    }
    config->setFrameAggregateOutputMode(OB_FRAME_AGGREGATE_OUTPUT_DISABLE);
    pipeline.start(config);
    // getCameraParamWithProfile returns zero dimensions on RD3013. Use active calibration.
    const auto calibration = pipeline.getCameraParam();
    auto depth_info = camera_info(
      calibration.depthIntrinsic, calibration.depthDistortion, kDepthFrame);
    CameraInfo color_info;
    if (color_) {
      color_info = camera_info(calibration.rgbIntrinsic, calibration.rgbDistortion, kColorFrame);
    }
    auto transforms = static_transforms(calibration.transform, color_ != nullptr);
    for (auto & transform : transforms) {
      transform.header.stamp = now();
    }
    tf_.sendTransform(transforms);

    auto last_depth = Clock::now(), last_color = last_depth;
    bool first_depth = true, first_color = true;
    while (rclcpp::ok()) {
      executor.spin_some();
      auto frames = pipeline.waitForFrames(100);
      if (!rclcpp::ok()) {break;}
      if (auto depth = frames ? frames->depthFrame() : nullptr) {
        publish_depth(*depth, depth_info);
        last_depth = Clock::now();
        if (first_depth) {
          RCLCPP_INFO(get_logger(), "Depth %ux%u 16UC1 (mm) @ %d fps, fx=%.2f, fy=%.2f",
            depth_info.width, depth_info.height, fps_, depth_info.k[0], depth_info.k[4]);
          first_depth = false;
        }
      }
      if (auto rgb = (frames && color_) ? frames->colorFrame() : nullptr) {
        publish_color(*rgb, color_info);
        last_color = Clock::now();
        if (first_color) {
          RCLCPP_INFO(get_logger(), "Color %ux%u rgb8 @ %d fps", color_info.width,
            color_info.height, fps_);
          first_color = false;
        }
      }
      if (Clock::now() - last_depth > 4s) {
        throw std::runtime_error("深度流超过 4 秒无数据，请检查 USB 连接和相机占用");
      }
      if (color_ && Clock::now() - last_color > 4s) {
        throw std::runtime_error("彩色流超过 4 秒无数据，可用 enable_color:=false 仅开深度");
      }
    }
    pipeline.stop();
  }

private:
  // These OpenNI devices lack hardware frame sync. Expose each host acquisition timestamp.
  rclcpp::Time stamp(ob::Frame & frame)
  {
    const auto us = frame.systemTimeStampUs();
    if (!us || get_clock()->ros_time_is_active()) {return now();}
    return rclcpp::Time(static_cast<int64_t>(us) * 1000, RCL_ROS_TIME);
  }

  void publish_depth(ob::DepthFrame & frame, CameraInfo & info)
  {
    if (frame.width() != info.width || frame.height() != info.height ||
      frame.format() != OB_FORMAT_Y16 || frame.dataSize() != info.width * info.height * 2)
    {
      throw std::runtime_error("Depth format or dimensions do not match calibration");
    }
    info.header.stamp = stamp(frame);
    const auto image = depth_image(
      info, static_cast<const uint16_t *>(frame.data()), frame.getValueScale());
    depth_->publish(image);
    depth_info_->publish(info);
    if (points_ && points_->get_subscription_count() > 0) {
      points_->publish(point_cloud(image, info));
    }
  }

  void publish_color(ob::ColorFrame & frame, CameraInfo & info)
  {
    if (frame.width() != info.width || frame.height() != info.height ||
      frame.format() != OB_FORMAT_RGB || frame.dataSize() != info.width * info.height * 3)
    {
      throw std::runtime_error("Color format or dimensions do not match calibration");
    }
    info.header.stamp = stamp(frame);
    Image image;
    image.header = info.header;
    image.height = info.height;
    image.width = info.width;
    image.encoding = "rgb8";
    image.step = image.width * 3;
    const auto * pixels = static_cast<const uint8_t *>(frame.data());
    image.data.assign(pixels, pixels + frame.dataSize());
    color_->publish(image);
    color_info_->publish(info);
  }

  int fps_;
  tf2_ros::StaticTransformBroadcaster tf_;
  rclcpp::Publisher<Image>::SharedPtr depth_, color_;
  rclcpp::Publisher<CameraInfo>::SharedPtr depth_info_, color_info_;
  rclcpp::Publisher<PointCloud2>::SharedPtr points_;
};
}  // namespace gemini

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<gemini::Gemini>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    node->run(executor);
  } catch (const ob::Error & error) {
    RCLCPP_ERROR(rclcpp::get_logger("gemini"), "Orbbec %s: %s",
      error.getName(), error.getMessage());
    result = 1;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("gemini"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
