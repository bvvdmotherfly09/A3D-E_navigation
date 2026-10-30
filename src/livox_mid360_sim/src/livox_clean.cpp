// Removes invalid (non-finite) and out-of-range points from the simulated
// Livox Mid-360 cloud.
//
// gz-sim's GPU lidar reports "no return" rays as +inf, and a few rays graze the
// robot's own chassis.  Real Livox drivers drop such returns before publishing,
// so this node mirrors that behaviour and keeps downstream LIO/obstacle code
// free of inf/NaN points.

#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace livox_mid360_sim
{

class LivoxClean : public rclcpp::Node
{
public:
  LivoxClean()
  : rclcpp::Node("livox_clean")
  {
    input_topic_ = declare_parameter<std::string>(
      "input_topic", "/livox/lidar/points_raw");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/livox/lidar/points");
    min_range_ = declare_parameter<double>("min_range", 0.3);
    max_range_ = declare_parameter<double>("max_range", 40.0);
    frame_id_ = declare_parameter<std::string>("frame_id", "");

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, rclcpp::QoS(5));
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LivoxClean::onCloud, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "livox_clean: %s -> %s (range %.2f..%.1f m)",
      input_topic_.c_str(), output_topic_.c_str(), min_range_, max_range_);
  }

private:
  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    int x_off = -1, y_off = -1, z_off = -1;
    for (const auto & f : msg->fields) {
      if (f.name == "x") {x_off = static_cast<int>(f.offset);}
      if (f.name == "y") {y_off = static_cast<int>(f.offset);}
      if (f.name == "z") {z_off = static_cast<int>(f.offset);}
    }
    if (x_off < 0 || y_off < 0 || z_off < 0) {
      RCLCPP_ERROR_ONCE(get_logger(), "input cloud has no x/y/z fields");
      return;
    }

    const size_t n = static_cast<size_t>(msg->width) * msg->height;
    const size_t step = msg->point_step;
    if (n == 0 || step == 0 || msg->data.size() < n * step) {
      return;
    }

    std::vector<uint8_t> out;
    out.reserve(msg->data.size());
    const uint8_t * base = msg->data.data();

    for (size_t i = 0; i < n; ++i) {
      const uint8_t * p = base + i * step;
      float x, y, z;
      std::memcpy(&x, p + x_off, sizeof(float));
      std::memcpy(&y, p + y_off, sizeof(float));
      std::memcpy(&z, p + z_off, sizeof(float));
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const double r = std::sqrt(x * x + y * y + z * z);
      if (r < min_range_ || r > max_range_) {
        continue;
      }
      out.insert(out.end(), p, p + step);
    }

    sensor_msgs::msg::PointCloud2 clean;
    clean.header = msg->header;
    if (!frame_id_.empty()) {
      clean.header.frame_id = frame_id_;
    }
    clean.height = 1;
    clean.width = static_cast<uint32_t>(out.size() / step);
    clean.fields = msg->fields;
    clean.is_bigendian = msg->is_bigendian;
    clean.point_step = msg->point_step;
    clean.row_step = clean.width * msg->point_step;
    clean.is_dense = true;
    clean.data = std::move(out);
    pub_->publish(clean);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string frame_id_;
  double min_range_{0.3};
  double max_range_{40.0};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

}  // namespace livox_mid360_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<livox_mid360_sim::LivoxClean>());
  rclcpp::shutdown();
  return 0;
}
