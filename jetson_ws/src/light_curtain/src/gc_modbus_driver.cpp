// GL-R beams from a GC-Link controller (GC-1000) over Modbus/TCP. NON-SAFETY.
//
// Word 970 holds beams 1..16 with bit 0 = beam 1, and so on (GC Series manual, 19-4).
// The controller uses 1 = clear. CurtainStatus uses blocked = true.
#include <modbus.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "light_curtain/curtain_message.hpp"
#include "light_curtain/msg/axis_timing.hpp"

using Steady = std::chrono::steady_clock;
using light_curtain::BeamStatus;
using light_curtain::CurtainStatus;
using light_curtain::msg::AxisTiming;

namespace
{
double seconds(Steady::duration d) {return std::chrono::duration<double>(d).count();}
Steady::duration steady(double s)
{
  return std::chrono::duration_cast<Steady::duration>(std::chrono::duration<double>(s));
}
}  // namespace

class GcModbusDriver : public rclcpp::Node
{
public:
  GcModbusDriver()
  : Node("keyence_glr_driver")
  {
    ip_ = declare_parameter<std::string>("ip_address", "192.168.0.10");
    port_ = static_cast<int>(declare_parameter<int>("port", 502));
    unit_ = static_cast<int>(declare_parameter<int>("unit_id", 1));
    const auto type = declare_parameter<std::string>("register_type", "holding");
    address_ = static_cast<int>(declare_parameter<int>("start_address", 970));
    beams_ = static_cast<int>(declare_parameter<int>("beam_count", 52));
    const double rate = declare_parameter<double>("poll_hz", 20.0);
    frame_ = declare_parameter<std::string>("frame_id", "gl_r");
    stale_ = declare_parameter<double>("stale_timeout_s", 0.5);
    timeout_ = declare_parameter<double>("timeout_s", 0.2);
    reconnect_ = declare_parameter<double>("reconnect_delay_s", 1.0);
    if (type != "holding" && type != "input") {
      throw std::invalid_argument("register_type must be holding or input");
    }
    holding_ = type == "holding";
    for (double v : {rate, stale_, timeout_, reconnect_}) {
      if (!std::isfinite(v) || v <= 0) {throw std::invalid_argument("Rates and timeouts must be positive");}
    }
    words_.resize(static_cast<size_t>(std::max(0, beams_) + 15) / 16);
    if (ip_.empty() || port_ < 1 || port_ > 65535 || unit_ < 0 || unit_ > 255 || beams_ < 1 ||
      beams_ > 240 || address_ < 0 || address_ + static_cast<int>(words_.size()) > 65536)
    {
      throw std::invalid_argument("Invalid Modbus address, unit or beam count");
    }
    period_ = steady(1.0 / rate);
    status_pub_ = create_publisher<CurtainStatus>("/gl_r/status", rclcpp::SensorDataQoS());
    timing_pub_ = create_publisher<AxisTiming>("/gl_r/timing", 10);
    reader_ = std::thread(&GcModbusDriver::read_loop, this);
    RCLCPP_INFO(get_logger(), "Polling %s:%d unit %d, %zu %s registers from %d (%d beams, %.0f Hz)",
      ip_.c_str(), port_, unit_, words_.size(), type.c_str(), address_, beams_, rate);
  }

  ~GcModbusDriver() override
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_all();
    reader_.join();
  }

private:
  using Modbus = std::unique_ptr<modbus_t, void (*)(modbus_t *)>;
  static void close(modbus_t * context)
  {
    modbus_close(context);
    modbus_free(context);
  }

  // Only the reader thread touches the connection, so a slow controller cannot
  // block ROS callbacks.
  void read_loop()
  {
    auto next = Steady::now();
    while (true) {
      try {
        poll();
      } catch (const std::exception & error) {
        if (rclcpp::ok()) {RCLCPP_ERROR(get_logger(), "%s", error.what());}
      }
      next = std::max(next + period_, Steady::now());
      std::unique_lock<std::mutex> lock(mutex_);
      if (wake_.wait_until(lock, next, [this] {return stopping_;})) {return;}
    }
  }

  void drop(const char * action)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Modbus %s failed: %s", action,
      modbus_strerror(errno));
    client_.reset();
    next_connect_ = Steady::now() + steady(reconnect_);
  }

  bool connect()
  {
    if (client_) {return true;}
    if (Steady::now() < next_connect_) {return false;}
    client_ = Modbus(modbus_new_tcp(ip_.c_str(), port_), &GcModbusDriver::close);
    const auto us = static_cast<uint32_t>(std::lround(timeout_ * 1e6));
    if (!client_ || modbus_set_slave(client_.get(), unit_) != 0 ||
      modbus_set_response_timeout(client_.get(), us / 1000000, us % 1000000) != 0 ||
      modbus_connect(client_.get()) != 0)
    {
      drop("connection");
      return false;
    }
    RCLCPP_INFO(get_logger(), "Connected to the GL-R controller");
    return true;
  }

  bool read()
  {
    if (!connect()) {return false;}
    const int count = static_cast<int>(words_.size());
    const int got = holding_ ?
      modbus_read_registers(client_.get(), address_, count, words_.data()) :
      modbus_read_input_registers(client_.get(), address_, count, words_.data());
    if (got == count) {return true;}
    drop("read");
    return false;
  }

  void poll()
  {
    const auto begin = Steady::now();
    const bool good = read();
    const auto end = Steady::now();
    const auto stamp = now();
    if (!good) {
      const bool stale = !last_read_ || seconds(end - *last_read_) > stale_;
      auto out = light_curtain::unavailable_status(
        frame_, beams_, stale ? BeamStatus::HEALTH_STALE : BeamStatus::HEALTH_FAULT);
      out.header.stamp = stamp;
      status_pub_->publish(out);
      return;
    }
    std::vector<bool> blocked(static_cast<size_t>(beams_));
    for (size_t i = 0; i < blocked.size(); ++i) {
      blocked[i] = ((words_[i / 16] >> (i % 16)) & 1) == 0;
    }
    // An unused GC-Link port reads as all zeros, which looks the same as every beam blocked.
    if (std::none_of(blocked.begin(), blocked.end(), [](bool b) {return !b;})) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "All %d beams read as blocked. Check start_address (GC-Link port) and the curtain's power",
        beams_);
    }
    auto out = light_curtain::healthy_status(frame_, blocked);
    out.header.stamp = stamp;
    status_pub_->publish(out);

    AxisTiming timing;
    timing.header = out.header;
    timing.period_ms = last_read_ ? static_cast<float>(seconds(end - *last_read_) * 1000) : 0.0F;
    timing.read_ms = static_cast<float>(seconds(end - begin) * 1000);
    timing_pub_->publish(timing);
    last_read_ = end;
  }

  std::string ip_, frame_;
  int port_{0}, unit_{0}, address_{0}, beams_{0};
  bool holding_{true};
  double stale_{0}, timeout_{0}, reconnect_{0};
  Steady::duration period_{};
  std::vector<uint16_t> words_;
  Modbus client_{nullptr, &GcModbusDriver::close};
  Steady::time_point next_connect_{};
  std::optional<Steady::time_point> last_read_;
  rclcpp::Publisher<CurtainStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<AxisTiming>::SharedPtr timing_pub_;
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stopping_{false};
  std::thread reader_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<GcModbusDriver>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("gc_modbus_driver"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
