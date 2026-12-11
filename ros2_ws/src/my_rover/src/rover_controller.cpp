#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

class RoverController : public rclcpp::Node {
  public:
  RoverController()
      : Node("rover_controller"),
        front_dist_(2.0),
        rear_dist_(2.0),
        smooth_lin_(0.0),
        smooth_ang_(0.0) {
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    front_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/front_sensor/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          front_dist_ = get_min_range(msg);
        });

    rear_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/rear_sensor/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          rear_dist_ = get_min_range(msg);
        });

    timer_ = this->create_wall_timer(
        50ms, std::bind(&RoverController::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "Controller Braitenberg attivo!");
  }

  private:
  double get_min_range(const sensor_msgs::msg::LaserScan::SharedPtr &msg) {
    double min_val = msg->range_max;
    for (float r : msg->ranges) {
      if (std::isfinite(r) && r >= msg->range_min && r < min_val) {
        min_val = r;
      }
    }
    return min_val;
  }

  double compute_stimulus(double distance, double threshold) {
    if (distance >= threshold) {
      return 0.0;
    }
    return std::clamp(1.0 - (distance / threshold), 0.0, 1.0);
  }

  void set_velocity(double linear_x, double angular_z) {
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = linear_x;
    msg.angular.z = angular_z;
    cmd_pub_->publish(msg);
  }

  void control_loop() {
    const double v_base = 0.35;      // Velocità di crociera in campo libero (m/s)
    const double threshold = 0.80;   // Distanza di attivazione sensori (m)
    const double k_front = 0.75;     // Guadagno repulsione anteriore
    const double k_rear = 0.60;      // Guadagno repulsione posteriore
    const double k_turn = 1.40;      // Guadagno rotazione
    const double alpha = 0.25;       // Fattore smoothing [0..1]: più basso = più fluido

    double s_front = compute_stimulus(front_dist_, threshold);
    double s_rear  = compute_stimulus(rear_dist_, threshold);

    double target_lin = v_base - (k_front * s_front) + (k_rear * s_rear);
    double target_ang = k_turn * (s_front + s_rear);

    target_lin = std::clamp(target_lin, -0.5, 0.5);
    target_ang = std::clamp(target_ang, -1.5, 1.5);

    // Filtro passa-basso per smorzare i cambi bruschi di comando
    smooth_lin_ = alpha * target_lin + (1.0 - alpha) * smooth_lin_;
    smooth_ang_ = alpha * target_ang + (1.0 - alpha) * smooth_ang_;

    set_velocity(smooth_lin_, smooth_ang_);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr front_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr rear_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double front_dist_;
  double rear_dist_;
  double smooth_lin_;
  double smooth_ang_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RoverController>());
  rclcpp::shutdown();
  return 0;
}