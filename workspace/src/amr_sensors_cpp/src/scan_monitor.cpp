// scan_monitor: /scan 을 받아 전방·좌·우 최소 거리를 계산하고 근접 장애물을 알린다.
//
// 구독  scan            sensor_msgs/LaserScan  (센서 QoS: BEST_EFFORT)
// 발행  front_distance  std_msgs/Float32       전방 구간 최소 거리 (m). 측정 없으면 range_max
//       obstacle_near   std_msgs/Bool          전방 최소 거리 < stop_distance
// 파라미터 (실행 중 변경 가능)
//       front_half_angle_deg  전방 구간 반폭 (도), 기본 30
//       side_half_angle_deg   좌우 구간 반폭 (도), 기본 30
//       stop_distance         근접 판정 거리 (m), 기본 0.35
#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "amr_sensors_cpp/scan_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

using std::placeholders::_1;

class ScanMonitor : public rclcpp::Node
{
public:
  ScanMonitor()
  : Node("scan_monitor")
  {
    front_half_deg_ = declare_parameter<double>("front_half_angle_deg", 30.0);
    side_half_deg_ = declare_parameter<double>("side_half_angle_deg", 30.0);
    stop_distance_ = declare_parameter<double>("stop_distance", 0.35);

    param_cb_ = add_on_set_parameters_callback(
      std::bind(&ScanMonitor::on_set_parameters, this, _1));

    front_pub_ = create_publisher<std_msgs::msg::Float32>("front_distance", 10);
    near_pub_ = create_publisher<std_msgs::msg::Bool>("obstacle_near", 10);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(), std::bind(&ScanMonitor::on_scan, this, _1));

    RCLCPP_INFO(get_logger(), "scan_monitor 시작 (front +-%.0f deg, stop %.2f m)",
      front_half_deg_, stop_distance_);
  }

private:
  static double deg2rad(double d) {return d * M_PI / 180.0;}

  rcl_interfaces::msg::SetParametersResult on_set_parameters(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & p : params) {
      if (p.get_name() == "front_half_angle_deg" || p.get_name() == "side_half_angle_deg") {
        const double v = p.as_double();
        if (v <= 0.0 || v > 90.0) {
          result.successful = false;
          result.reason = p.get_name() + " 는 0 초과 90 이하";
          return result;
        }
      } else if (p.get_name() == "stop_distance") {
        if (p.as_double() <= 0.0) {
          result.successful = false;
          result.reason = "stop_distance 는 0 초과";
          return result;
        }
      }
    }
    // 검증을 통과한 값만 반영한다
    for (const auto & p : params) {
      if (p.get_name() == "front_half_angle_deg") {front_half_deg_ = p.as_double();}
      if (p.get_name() == "side_half_angle_deg") {side_half_deg_ = p.as_double();}
      if (p.get_name() == "stop_distance") {stop_distance_ = p.as_double();}
    }
    RCLCPP_INFO(get_logger(), "파라미터 변경: front +-%.0f deg, side +-%.0f deg, stop %.2f m",
      front_half_deg_, side_half_deg_, stop_distance_);
    return result;
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    using amr_sensors::sector_min;
    const auto front = sector_min(msg->ranges, msg->angle_min, msg->angle_increment,
        0.0, deg2rad(front_half_deg_), msg->range_min, msg->range_max);
    const auto left = sector_min(msg->ranges, msg->angle_min, msg->angle_increment,
        M_PI / 2.0, deg2rad(side_half_deg_), msg->range_min, msg->range_max);
    const auto right = sector_min(msg->ranges, msg->angle_min, msg->angle_increment,
        -M_PI / 2.0, deg2rad(side_half_deg_), msg->range_min, msg->range_max);

    const float front_m = front.valid_count > 0 ? front.min_range : msg->range_max;
    std_msgs::msg::Float32 dist;
    dist.data = front_m;
    front_pub_->publish(dist);

    std_msgs::msg::Bool near;
    near.data = front_m < stop_distance_;
    near_pub_->publish(near);

    if (near.data != last_near_) {
      if (near.data) {
        RCLCPP_WARN(get_logger(), "전방 장애물 %.2f m (기준 %.2f m)", front_m, stop_distance_);
      } else {
        RCLCPP_INFO(get_logger(), "전방 확보 %.2f m", front_m);
      }
      last_near_ = near.data;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "front %.2f m | left %.2f m | right %.2f m (유효 %d/%d/%d)",
      front_m, left.min_range, right.min_range,
      front.valid_count, left.valid_count, right.valid_count);
  }

  double front_half_deg_;
  double side_half_deg_;
  double stop_distance_;
  bool last_near_ = false;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr front_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr near_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanMonitor>());
  rclcpp::shutdown();
  return 0;
}
