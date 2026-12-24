// Stands in for both curtains and the camera when no hardware is connected.
// One second after each /fusion/request it plays the reach chosen by "scenario":
//   correct     a hand enters the requested cell
//   wrong_cell  a hand enters another cell
//   object      something blocks the requested cell and the camera sees no hand
//   flash       the same, but something looks like a hand in that cell for 0.15 s
//   hover       the same, while a hand is held still in front of that cell, before and after
//   elsewhere   the same, while a hand is visible far from the cell
// /mock/reach plays one reach at once: "R2C3" or "R2C3 object".
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <hand_detect/msg/inspection.hpp>
#include <light_curtain/msg/curtain_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "pick_fusion/fusion_core.hpp"

using namespace std::chrono_literals;
using hand_detect::msg::Inspection;
using light_curtain::msg::CurtainStatus;
using pick_fusion::Cell;

class MockSensors : public rclcpp::Node
{
public:
  MockSensors()
  : Node("mock_sensors")
  {
    declare_parameter<std::string>("scenario", "correct");
    rows_ = static_cast<int>(declare_parameter<int>("rows", 5));
    cols_ = static_cast<int>(declare_parameter<int>("cols", 4));
    if (rows_ < 1 || cols_ < 1) {throw std::invalid_argument("rows and cols must be positive");}
    for (int row = 1; row <= rows_; ++row) {
      for (int col = 1; col <= cols_; ++col) {
        const auto name = "zones." + pick_fusion::cell_name({row, col});
        const auto v = declare_parameter<std::vector<double>>(name, std::vector<double>{});
        if (v.size() < 6 || v.size() % 2) {throw std::invalid_argument(name + " needs x,y pairs");}
        pick_fusion::Point centre;
        for (size_t i = 0; i < v.size(); i += 2) {
          centre.x += v[i] * 2 / v.size();
          centre.y += v[i + 1] * 2 / v.size();
        }
        centres_.push_back(centre);
      }
    }
    x_pub_ = create_publisher<CurtainStatus>("/gl_r/status", rclcpp::SensorDataQoS());
    y_pub_ = create_publisher<CurtainStatus>("/gl_v/status", rclcpp::SensorDataQoS());
    camera_pub_ = create_publisher<Inspection>("/deepstream/detections", rclcpp::SensorDataQoS());
    request_ = create_subscription<std_msgs::msg::String>("/fusion/request", 10,
        [this](std_msgs::msg::String::ConstSharedPtr m) {on_request(m->data);});
    reach_ = create_subscription<std_msgs::msg::String>("/mock/reach", 10,
        [this](std_msgs::msg::String::ConstSharedPtr m) {on_reach(m->data);});
    curtain_timer_ = create_wall_timer(50ms, [this] {publish_curtains();});
    camera_timer_ = create_wall_timer(66ms, [this] {publish_camera();});
    RCLCPP_WARN(get_logger(), "MOCK DATA: no real sensor is being read");
  }

private:
  void on_request(const std::string & text)
  {
    const auto target = pick_fusion::parse_cell(text);
    if (!target || target->row < 1 || target->row > rows_ || target->col < 1 || target->col > cols_) {
      return;
    }
    scenario_ = get_parameter("scenario").as_string();
    cell_ = *target;
    if (scenario_ == "wrong_cell") {cell_.col = cell_.col % cols_ + 1;}
    started_ = now().seconds() + 1.0;
  }

  // "R2C3" or "R2C3 object": one reach now, for trying a pick list.
  void on_reach(const std::string & text)
  {
    const auto space = text.find(' ');
    const auto cell = pick_fusion::parse_cell(text.substr(0, space));
    if (!cell || cell->row < 1 || cell->row > rows_ || cell->col < 1 || cell->col > cols_) {return;}
    scenario_ = space == std::string::npos ? "correct" : text.substr(space + 1);
    cell_ = *cell;
    started_ = now().seconds();
  }

  bool reaching() const
  {
    const double t = now().seconds() - started_;
    return started_ > 0 && t >= 0 && t < 1.0;
  }

  static CurtainStatus curtain(const std::string & frame, int beams, int cells, int cell, bool reverse)
  {
    CurtainStatus out;
    out.header.frame_id = frame;
    out.beam_count = static_cast<uint16_t>(beams);
    out.beams.resize(static_cast<size_t>(beams));
    for (int i = 0; i < beams; ++i) {out.beams[static_cast<size_t>(i)].index = static_cast<uint16_t>(i);}
    if (cell > 0) {
      const int middle = (2 * cell - 1) * beams / (2 * cells);
      for (int i = middle - 1; i <= middle + 1; ++i) {
        const int raw = reverse ? beams - 1 - i : i;
        if (raw < 0 || raw >= beams) {continue;}
        out.beams[static_cast<size_t>(raw)].blocked = true;
        ++out.blocked_count;
      }
    }
    out.any_blocked = out.blocked_count > 0;
    return out;
  }

  void publish_curtains()
  {
    const bool in = reaching();
    auto x = curtain("gl_r", 52, rows_, in ? cell_.row : 0, true);
    auto y = curtain("gl_v", 40, cols_, in ? cell_.col : 0, false);
    x.header.stamp = y.header.stamp = now();
    x_pub_->publish(x);
    y_pub_->publish(y);
  }

  void publish_camera()
  {
    Inspection out;
    out.header.stamp = now();
    out.inference_done = true;
    out.pipeline_age_ms = 0;
    const bool visible = scenario_ != "flash" || now().seconds() - started_ < 0.15;
    const double t = now().seconds() - started_;
    const bool hover = scenario_ == "hover" && started_ > 0 && t > -1.0 && t < 2.5;
    if (hover || (reaching() && scenario_ != "object" && visible)) {
      hand_detect::msg::HandBox box;
      const auto i = static_cast<size_t>((cell_.row - 1) * cols_ + cell_.col - 1);
      box.x = static_cast<float>(centres_[i].x);
      box.y = static_cast<float>(scenario_ == "elsewhere" ? centres_[i].y + 0.4 : centres_[i].y);
      box.width = box.height = 0.05F;
      box.confidence = out.max_confidence = 0.95F;
      out.hands.push_back(box);
      out.hand_count = 1;
    }
    out.status = "hand = " + std::to_string(out.hand_count);
    camera_pub_->publish(out);
  }

  int rows_{5}, cols_{4};
  std::vector<pick_fusion::Point> centres_;
  std::string scenario_{"correct"};
  Cell cell_;
  double started_{0};
  rclcpp::Publisher<CurtainStatus>::SharedPtr x_pub_, y_pub_;
  rclcpp::Publisher<Inspection>::SharedPtr camera_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_, reach_;
  rclcpp::TimerBase::SharedPtr curtain_timer_, camera_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<MockSensors>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("mock_sensors"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
