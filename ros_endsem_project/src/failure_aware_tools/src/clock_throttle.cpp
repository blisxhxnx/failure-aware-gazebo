// Republish the simulator clock at a bounded rate.
//
// Gazebo publishes /clock once per physics step (2 ms -> 500 Hz of SIM time). Every node with
// use_sim_time subscribes to /clock; with ~12 Python nodes this alone consumed most of the 2-CPU VM
// (measured RTF drop 0.5 -> 0.03). This C++ relay forwards a clock message only when at least
// `period_s` of sim time has elapsed since the last forwarded one (default 10 ms -> 100 Hz).
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

class ClockThrottle : public rclcpp::Node {
public:
  ClockThrottle() : Node("clock_throttle") {
    period_ns_ = static_cast<int64_t>(declare_parameter("period_s", 0.01) * 1e9);
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(rclcpp::KeepLast(10)));
    sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/sim/clock_raw", rclcpp::QoS(rclcpp::KeepLast(10)),
      [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
        const int64_t t = static_cast<int64_t>(m->clock.sec) * 1000000000LL + m->clock.nanosec;
        if (t < last_ns_) last_ns_ = -1;               // simulation reset: time went backwards
        if (last_ns_ < 0 || t - last_ns_ >= period_ns_) {
          last_ns_ = t;
          pub_->publish(*m);
        }
      });
    RCLCPP_INFO(get_logger(), "relaying /sim/clock_raw -> /clock every %.3f s of sim time", period_ns_ * 1e-9);
  }

private:
  int64_t period_ns_{10000000};
  int64_t last_ns_{-1};
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockThrottle>());
  rclcpp::shutdown();
  return 0;
}
