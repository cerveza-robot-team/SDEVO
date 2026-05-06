#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <builtin_interfaces/msg/time.hpp>

class GlobalTimer : public rclcpp::Node
{
public:
  GlobalTimer()
      : rclcpp::Node("global_timer")
  {
    rate_hz_ = this->declare_parameter<double>("rate_hz", 10.0);
    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / rate_hz_));

    pub_ = this->create_publisher<builtin_interfaces::msg::Time>(
        "sync", rclcpp::QoS(1));

    timer_ = this->create_wall_timer(period, [this]() {
      builtin_interfaces::msg::Time msg;
      auto now = this->get_clock()->now();
      msg.sec = static_cast<int32_t>(now.nanoseconds() / 1000000000LL);
      msg.nanosec = static_cast<uint32_t>(now.nanoseconds() % 1000000000LL);
      pub_->publish(msg);
    });

    RCLCPP_INFO(this->get_logger(), "global_timer publishing /sync at %.2f Hz", rate_hz_);
  }

private:
  double rate_hz_;
  rclcpp::Publisher<builtin_interfaces::msg::Time>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalTimer>());
  rclcpp::shutdown();
  return 0;
}
