// Measures how much later GL-V reports a hand than GL-R, with CSV logs. NON-SAFETY.
// Publish std_msgs/Empty on /latency/reset to start again with a new file.
#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>

#include "light_curtain/latency_core.hpp"
#include "light_curtain/msg/axis_timing.hpp"
#include "light_curtain/msg/curtain_status.hpp"
#include "light_curtain/msg/latency_stats.hpp"

using namespace std::chrono_literals;
using light_curtain::LatencyMeter;
using light_curtain::msg::AxisTiming;
using light_curtain::msg::CurtainStatus;
using light_curtain::msg::LatencyStats;

class LatencyProbe : public rclcpp::Node
{
public:
  LatencyProbe()
  : Node("latency_probe")
  {
    window_ = declare_parameter<double>("match_window_s", 0.5);
    directory_ = declare_parameter<std::string>("log_dir", "");
    if (directory_.empty()) {throw std::invalid_argument("Set log_dir");}
    meter_ = LatencyMeter(window_);
    open_log();
    for (int axis : {LatencyMeter::X, LatencyMeter::Y}) {
      const std::string base = axis == LatencyMeter::X ? "/gl_r" : "/gl_v";
      subscriptions_.push_back(create_subscription<CurtainStatus>(
          base + "/status", rclcpp::SensorDataQoS(),
          [this, axis](CurtainStatus::ConstSharedPtr m) {on_status(axis, *m);}));
      subscriptions_.push_back(create_subscription<AxisTiming>(
          base + "/timing", 10, [this, axis](AxisTiming::ConstSharedPtr m) {
            meter_.add_timing(axis, m->period_ms, m->read_ms, m->transport_ms);
          }));
    }
    subscriptions_.push_back(create_subscription<std_msgs::msg::Empty>(
        "/latency/reset", 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {
          meter_ = LatencyMeter(window_);
          detail_ = "reset";
          open_log();
        }));
    publisher_ = create_publisher<LatencyStats>("/latency/stats", 10);
    timer_ = create_wall_timer(500ms, [this] {publish();});
  }

private:
  void open_log()
  {
    std::filesystem::create_directories(directory_);
    const std::time_t time = std::time(nullptr);
    std::tm local{};
    localtime_r(&time, &local);
    char tag[32];
    std::strftime(tag, sizeof(tag), "%Y%m%d_%H%M%S", &local);
    path_ = (std::filesystem::path(directory_) / ("latency_" + std::string(tag) + "_events.csv")).string();
    file_ = std::ofstream(path_);
    if (!file_) {throw std::runtime_error("Could not create " + path_);}
    file_ << "kind,x_time_s,y_time_s,y_minus_x_ms" << std::endl;
    RCLCPP_INFO(get_logger(), "Logging to %s", path_.c_str());
  }

  void on_status(int axis, const CurtainStatus & msg)
  {
    const bool healthy = std::all_of(msg.beams.begin(), msg.beams.end(),
        [](const auto & beam) {return beam.health == 0;});
    if (!healthy) {return;}
    const auto event = meter_.update(axis, msg.any_blocked, rclcpp::Time(msg.header.stamp).seconds());
    if (!event) {return;}
    const char * kind = event->entry ? "entry" : "exit";
    file_ << kind << std::fixed << std::setprecision(6) << ',' << event->x_time << ',' <<
      event->y_time << ',' << std::setprecision(2) << event->delta_ms() << std::endl;
    detail_ = std::string("last ") + kind + ": GL-V minus GL-R " +
      std::to_string(static_cast<int>(event->delta_ms())) + " ms";
  }

  void publish()
  {
    LatencyStats out;
    out.header.stamp = now();
    const auto f = [](double v) {return static_cast<float>(v);};
    const auto entry = meter_.entry.stats(), exit = meter_.exit.stats();
    out.entry_count = static_cast<uint32_t>(entry.count);
    out.entry_median_ms = f(entry.median);
    out.entry_p95_ms = f(entry.p95);
    out.entry_min_ms = f(entry.min);
    out.entry_max_ms = f(entry.max);
    out.entry_last_ms = f(entry.last);
    out.exit_count = static_cast<uint32_t>(exit.count);
    out.exit_median_ms = f(exit.median);
    out.exit_p95_ms = f(exit.p95);
    out.exit_min_ms = f(exit.min);
    out.exit_max_ms = f(exit.max);
    out.exit_last_ms = f(exit.last);
    const auto & x = meter_.timing[LatencyMeter::X];
    const auto & y = meter_.timing[LatencyMeter::Y];
    out.x_period_ms = f(x.period.stats().median);
    out.x_period_p95_ms = f(x.period.stats().p95);
    out.x_read_ms = f(x.read.stats().median);
    out.x_read_p95_ms = f(x.read.stats().p95);
    out.y_period_ms = f(y.period.stats().median);
    out.y_period_p95_ms = f(y.period.stats().p95);
    out.y_read_ms = f(y.read.stats().median);
    out.y_read_p95_ms = f(y.read.stats().p95);
    out.y_transport_ms = f(y.transport.stats().median);
    out.x_pipeline_ms = f(meter_.pipeline_ms(LatencyMeter::X));
    out.y_pipeline_ms = f(meter_.pipeline_ms(LatencyMeter::Y));
    out.csv_path = path_;
    out.detail = detail_;
    publisher_->publish(out);
  }

  double window_{0.5};
  LatencyMeter meter_;
  std::string directory_, path_;
  std::string detail_{"waiting: put one hand in and take it out"};
  std::ofstream file_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Publisher<LatencyStats>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<LatencyProbe>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("latency_probe"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
