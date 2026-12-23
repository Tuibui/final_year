// GL-V beams from the ESP8266 IO-Link master over USB serial. NON-SAFETY.
//
// The ESP sends a line on every change and at least once per second. Bytes are taken
// as they arrive, so a line is stamped within a millisecond of its last byte.
// "[OP] STOP ..." means the IO-Link connection failed.
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "light_curtain/curtain_message.hpp"
#include "light_curtain/glv_parser.hpp"
#include "light_curtain/msg/axis_timing.hpp"

using namespace std::chrono_literals;
using Steady = std::chrono::steady_clock;
using light_curtain::BeamStatus;
using light_curtain::CurtainStatus;
using light_curtain::msg::AxisTiming;

namespace
{
speed_t speed_of(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::invalid_argument("Unsupported baud rate");
  }
}

class SerialPort
{
public:
  SerialPort(const std::string & path, speed_t speed)
  : fd_(::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC))
  {
    if (fd_ < 0) {fail("open");}
    termios options{};
    if (tcgetattr(fd_, &options) != 0) {close_and_fail("configure");}
    cfmakeraw(&options);
    options.c_cflag |= CLOCAL | CREAD;
    options.c_cflag &= ~static_cast<tcflag_t>(CSTOPB | CRTSCTS);
    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);
    if (tcsetattr(fd_, TCSANOW, &options) != 0) {close_and_fail("configure");}
    // DTR and RTS drive the ESP reset circuit. A pseudoterminal has neither.
    int lines = TIOCM_DTR | TIOCM_RTS;
    ioctl(fd_, TIOCMBIC, &lines);
    tcflush(fd_, TCIFLUSH);
  }
  ~SerialPort() {::close(fd_);}
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  // Appends whatever has arrived. Returns after the timeout if there is nothing.
  void read(std::string & buffer, int timeout_ms)
  {
    pollfd item{fd_, POLLIN, 0};
    const int ready = ::poll(&item, 1, timeout_ms);
    if (ready == 0 || (ready < 0 && errno == EINTR)) {return;}
    if (ready < 0) {fail("poll");}
    char bytes[512];
    const ssize_t count = ::read(fd_, bytes, sizeof(bytes));
    if (count > 0) {
      buffer.append(bytes, static_cast<size_t>(count));
    } else if (count == 0) {
      throw std::runtime_error("Serial device disconnected");
    } else if (errno != EAGAIN && errno != EINTR) {
      fail("read");
    }
  }

private:
  [[noreturn]] static void fail(const char * action)
  {
    throw std::runtime_error(std::string("Serial ") + action + " failed: " + std::strerror(errno));
  }
  [[noreturn]] void close_and_fail(const char * action)
  {
    const int saved = errno;
    ::close(fd_);
    errno = saved;
    fail(action);
  }
  int fd_;
};
}  // namespace

class GlvSerialDriver : public rclcpp::Node
{
public:
  GlvSerialDriver()
  : Node("keyence_glv_driver")
  {
    path_ = declare_parameter<std::string>("serial_port", "");
    baud_ = static_cast<int>(declare_parameter<int>("baud", 115200));
    beams_ = static_cast<int>(declare_parameter<int>("beam_count", 40));
    const double rate = declare_parameter<double>("publish_hz", 20.0);
    frame_ = declare_parameter<std::string>("frame_id", "gl_v");
    stale_ = declare_parameter<double>("stale_timeout_s", 1.5);
    reconnect_ = declare_parameter<double>("reconnect_delay_s", 1.0);
    for (double v : {rate, stale_, reconnect_}) {
      if (!std::isfinite(v) || v <= 0) {throw std::invalid_argument("Rates and timeouts must be positive");}
    }
    if (path_.empty() || beams_ < 1 || beams_ > 240) {
      throw std::invalid_argument("Set serial_port and a beam_count of 1 to 240");
    }
    speed_ = speed_of(baud_);
    status_pub_ = create_publisher<CurtainStatus>("/gl_v/status", rclcpp::SensorDataQoS());
    timing_pub_ = create_publisher<AxisTiming>("/gl_v/timing", 10);
    reader_ = std::thread(&GlvSerialDriver::read_loop, this);
    // Changes are published at once by the reader. The timer repeats the last state.
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this] {publish();});
    RCLCPP_INFO(get_logger(), "Reading %d beams from %s at %d baud", beams_, path_.c_str(), baud_);
  }

  ~GlvSerialDriver() override
  {
    stopping_ = true;
    reader_.join();
  }

private:
  void read_loop()
  {
    while (!stopping_) {
      try {
        SerialPort port(path_, speed_);
        RCLCPP_INFO(get_logger(), "Serial port open");
        std::string buffer;
        while (!stopping_) {
          port.read(buffer, 100);
          size_t end;
          while ((end = buffer.find('\n')) != std::string::npos) {
            handle(buffer.substr(0, end));
            buffer.erase(0, end + 1);
          }
          if (buffer.size() > 4096) {buffer.clear();}
        }
      } catch (const std::exception & error) {
        set_fault(error.what());
      }
      const auto until = Steady::now() + std::chrono::duration<double>(reconnect_);
      while (!stopping_ && Steady::now() < until) {std::this_thread::sleep_for(50ms);}
    }
  }

  void set_fault(const std::string & reason)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (fault_ == reason) {return;}
      fault_ = reason;
    }
    RCLCPP_WARN(get_logger(), "%s", reason.c_str());
  }

  void handle(const std::string & line)
  {
    auto parsed = light_curtain::parse_beam_line(line);
    if (!parsed) {
      if (line.find("[OP] STOP") != std::string::npos) {set_fault("GL-V: " + line);}
      return;
    }
    if (parsed->blocked.size() != static_cast<size_t>(beams_)) {
      set_fault("ESP sent " + std::to_string(parsed->blocked.size()) + " beams, expected " +
        std::to_string(beams_));
      return;
    }
    const auto stamp = now();
    bool changed, recovered;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      changed = !latest_ || latest_->blocked != parsed->blocked || latest_->ossd != parsed->ossd;
      recovered = !fault_.empty();
      latest_ = std::move(parsed);
      stamp_ = stamp;
      received_ = Steady::now();
      fault_.clear();
    }
    if (recovered) {RCLCPP_INFO(get_logger(), "GL-V beam data live");}
    if (changed || recovered) {publish();}
    if (const auto timing = light_curtain::parse_timing(line)) {
      AxisTiming out;
      out.header.stamp = stamp;
      out.header.frame_id = frame_;
      out.period_ms = static_cast<float>(timing->period_ms);
      out.read_ms = static_cast<float>(timing->age_ms);
      // Ten bits per byte, with the newline.
      out.transport_ms = static_cast<float>((line.size() + 1) * 10 * 1000.0 / baud_);
      timing_pub_->publish(out);
    }
  }

  // Stamped with the arrival of the line, so the mapper can compare both curtains.
  void publish()
  {
    std::lock_guard<std::mutex> lock(mutex_);  // keeps samples in order across threads
    const bool stale = !latest_ ||
      Steady::now() - received_ > std::chrono::duration<double>(stale_);
    CurtainStatus out;
    if (stale || !fault_.empty()) {
      out = light_curtain::unavailable_status(
        frame_, beams_, fault_.empty() ? BeamStatus::HEALTH_STALE : BeamStatus::HEALTH_FAULT);
    } else {
      out = light_curtain::healthy_status(frame_, latest_->blocked);
      out.ossd_a = out.ossd_b = latest_->ossd;
    }
    out.header.stamp = latest_ ? stamp_ : now();
    status_pub_->publish(out);
  }

  std::string path_, frame_;
  int baud_{0}, beams_{0};
  speed_t speed_{};
  double stale_{0}, reconnect_{0};
  std::mutex mutex_;
  std::optional<light_curtain::GlvLine> latest_;
  rclcpp::Time stamp_;
  Steady::time_point received_{};
  std::string fault_;
  std::atomic<bool> stopping_{false};
  rclcpp::Publisher<CurtainStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<AxisTiming>::SharedPtr timing_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread reader_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<GlvSerialDriver>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("glv_serial_driver"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
