// Copyright 2026 Harshavardhan Sekar. Apache-2.0
//
// Crop-row perception for the agricultural profile. Publishes cross-track and
// heading error relative to the row centreline, which is the metric the
// benchmark reports and the signal that lets the robot keep working through a
// GNSS outage.

#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"

#include "ira_core/row_navigation.hpp"
#include "ira_interfaces/msg/row_status.hpp"

using ira_core::CropRowDetector;
using ira_core::LaserScan2D;

class RowNavigationNode : public rclcpp::Node
{
public:
  RowNavigationNode()
  : Node("row_navigation")
  {
    CropRowDetector::Config cfg;
    cfg.max_range = declare_parameter<double>("max_range", cfg.max_range);
    cfg.lateral_window = declare_parameter<double>("lateral_window", cfg.lateral_window);
    cfg.forward_window = declare_parameter<double>("forward_window", cfg.forward_window);
    cfg.bin_width = declare_parameter<double>("bin_width", cfg.bin_width);
    cfg.expected_row_spacing =
      declare_parameter<double>("expected_row_spacing", cfg.expected_row_spacing);
    rows_total_ = declare_parameter<int>("rows_total", 0);
    detector_.setConfig(cfg);

    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {onScan(msg);});
    pub_ = create_publisher<ira_interfaces::msg::RowStatus>("row_navigation/status", 10);

    RCLCPP_INFO(get_logger(), "row_navigation up | expected spacing %.2f m",
      cfg.expected_row_spacing);
  }

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    LaserScan2D scan;
    scan.angle_min = msg->angle_min;
    scan.angle_increment = msg->angle_increment;
    scan.range_min = msg->range_min;
    scan.range_max = msg->range_max;
    scan.ranges.assign(msg->ranges.begin(), msg->ranges.end());

    const auto est = detector_.detect(scan);

    ira_interfaces::msg::RowStatus out;
    out.header = msg->header;
    out.valid = est.valid;
    out.left_offset = static_cast<float>(est.left_offset);
    out.right_offset = static_cast<float>(est.right_offset);
    out.cross_track_error = static_cast<float>(est.cross_track_error);
    out.heading_error = static_cast<float>(est.heading_error);
    out.confidence = static_cast<float>(est.confidence);
    out.rows_total = rows_total_;
    pub_->publish(out);
  }

  CropRowDetector detector_;
  int rows_total_{0};
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::Publisher<ira_interfaces::msg::RowStatus>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RowNavigationNode>());
  rclcpp::shutdown();
  return 0;
}
