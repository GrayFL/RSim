#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"

using Cloud = sensor_msgs::msg::PointCloud2;
using Imu = sensor_msgs::msg::Imu;
using Custom = livox_ros_driver2::msg::CustomMsg;
using Field = sensor_msgs::msg::PointField;

template<typename T>
static T read_value(const uint8_t * data) {
  T value;
  std::memcpy(&value, data, sizeof(value));
  return value;
}

static size_t field_offset(const Cloud & cloud, const char * name, uint8_t type, size_t size) {
  for (const auto & field : cloud.fields) {
    if (field.name == name && field.datatype == type && field.count == 1 &&
        field.offset + size <= cloud.point_step) return field.offset;
  }
  throw std::runtime_error(std::string("unexpected Livox field: ") + name);
}

class Mid360Inputs : public rclcpp::Node {
 public:
  Mid360Inputs() : Node("mid360_inputs") {
    shift_ = std::llround(declare_parameter<double>("stamp_offset_s", 0.) * 1e9);
    max_age_ = declare_parameter<double>("max_stamp_error_s", 0.);
    imu_frame_ = declare_parameter<std::string>("imu_frame", "livox_imu");
    const auto input = rclcpp::SensorDataQoS().keep_last(64);
    points_ = create_publisher<Cloud>("points", 5);
    custom_ = create_publisher<Custom>("custom", 5);
    imu_ = create_publisher<Imu>("imu", 64);
    pcl_sub_ = create_subscription<Cloud>("raw_points", input, [this](Cloud::UniquePtr msg) {
      try { convert(*msg); }
      catch (const std::exception & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", error.what());
      }
    });
    imu_sub_ = create_subscription<Imu>("raw_imu", input, [this](Imu::UniquePtr msg) {
      const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds() + shift_;
      if (!valid_stamp(stamp)) return;
      msg->header.stamp = rclcpp::Time(stamp);
      msg->header.frame_id = imu_frame_;
      // The native driver copies Livox acceleration in g and angular velocity in rad/s.
      msg->linear_acceleration.x *= 9.80665;
      msg->linear_acceleration.y *= 9.80665;
      msg->linear_acceleration.z *= 9.80665;
      msg->orientation_covariance[0] = -1.;
      imu_->publish(std::move(msg));
    });
  }

 private:
  bool valid_stamp(int64_t stamp) {
    if (stamp >= 0 && (max_age_ <= 0. ||
        std::abs((now().nanoseconds() - stamp) * 1e-9) <= max_age_)) return true;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "Livox stamp outside configured ROS clock window; check PTP lock and stamp_offset_s");
    return false;
  }

  void convert(Cloud & cloud) {
    const int64_t raw_start = rclcpp::Time(cloud.header.stamp).nanoseconds();
    if (!valid_stamp(raw_start + shift_)) return;
    if (cloud.is_bigendian || cloud.height != 1 || !cloud.width ||
        uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
        cloud.row_step > cloud.data.size()) throw std::runtime_error("invalid native Livox cloud layout");
    const auto x = field_offset(cloud, "x", Field::FLOAT32, 4);
    const auto y = field_offset(cloud, "y", Field::FLOAT32, 4);
    const auto z = field_offset(cloud, "z", Field::FLOAT32, 4);
    const auto intensity = field_offset(cloud, "intensity", Field::FLOAT32, 4);
    const auto tag = field_offset(cloud, "tag", Field::UINT8, 1);
    const auto line = field_offset(cloud, "line", Field::UINT8, 1);
    const auto time = field_offset(cloud, "timestamp", Field::FLOAT64, 8);
    cloud.header.stamp = rclcpp::Time(raw_start + shift_);
    Custom native;
    native.header = cloud.header;
    native.timebase = raw_start + shift_;
    native.point_num = cloud.width;
    native.points.resize(cloud.width);
    for (size_t i = 0; i < native.points.size(); ++i) {
      auto * p = cloud.data.data() + i * cloud.point_step;
      const double raw_ns = read_value<double>(p + time);
      if (!std::isfinite(raw_ns) || std::abs(raw_ns - double(raw_start)) > 1e9)
        throw std::runtime_error("expected absolute nanoseconds in Livox timestamp field");
      // FLOAT64 epoch nanoseconds can round the first point slightly below the integer header.
      const auto dt = std::llround(raw_ns) - raw_start;
      if (dt < -256) throw std::runtime_error("Livox point precedes its scan header");
      auto & point = native.points[i];
      point.offset_time = uint32_t(std::max<int64_t>(0, dt));
      point.x = read_value<float>(p + x);
      point.y = read_value<float>(p + y);
      point.z = read_value<float>(p + z);
      point.reflectivity = uint8_t(std::clamp(read_value<float>(p + intensity), 0.f, 255.f));
      point.tag = p[tag];
      point.line = p[line];
      const double seconds = (native.timebase + point.offset_time) * 1e-9;
      std::memcpy(p + time, &seconds, sizeof(seconds));
    }
    custom_->publish(native);
    points_->publish(cloud);
  }

  int64_t shift_;
  double max_age_;
  std::string imu_frame_;
  rclcpp::Publisher<Cloud>::SharedPtr points_;
  rclcpp::Publisher<Custom>::SharedPtr custom_;
  rclcpp::Publisher<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Cloud>::SharedPtr pcl_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Mid360Inputs>());
  rclcpp::shutdown();
  return 0;
}
