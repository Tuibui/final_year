// Fuses the shelf cell from the light curtains with the hand boxes from the camera.
// Publishes and records only. It drives no output. NON-SAFETY.
//
// Start one request:  ros2 topic pub --once /fusion/request std_msgs/msg/String "{data: R2C3}"
#include <algorithm>
#include <chrono>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <hand_detect/msg/inspection.hpp>
#include <light_curtain/msg/camera_check.hpp>
#include <light_curtain/msg/pick_status.hpp>
#include <light_curtain/msg/shelf_hands.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "pick_fusion/fusion_core.hpp"
#include "pick_fusion/msg/pick_decision.hpp"
#include "pick_fusion/msg/pick_timing.hpp"

using namespace std::chrono_literals;
using hand_detect::msg::Inspection;
using light_curtain::msg::CameraCheck;
using light_curtain::msg::PickStatus;
using light_curtain::msg::ShelfHands;
using pick_fusion::msg::PickDecision;
using pick_fusion::msg::PickTiming;

class FusionNode : public rclcpp::Node
{
public:
  FusionNode()
  : Node("fusion_node"), config_(read_config()), core_(config_), reaches_(config_)
  {
    camera_delay_ = declare_parameter<double>("camera_delay_s", 0.1);
    if (!declare_parameter<bool>("zones_checked", false)) {
      RCLCPP_WARN(get_logger(),
        "The cell zones have not been checked with a real hand yet");
    }
    publisher_ = create_publisher<PickDecision>("/fusion/decision", 10);
    hands_ = create_subscription<ShelfHands>("/shelf/hands", 10,
        [this](ShelfHands::ConstSharedPtr m) {on_curtain(*m);});
    camera_ = create_subscription<Inspection>("/deepstream/detections", rclcpp::SensorDataQoS(),
        [this](Inspection::ConstSharedPtr m) {on_camera(*m);});
    request_ = create_subscription<std_msgs::msg::String>("/fusion/request", 10,
        [this](std_msgs::msg::String::ConstSharedPtr m) {on_request(m->data);});
    checks_ = create_publisher<CameraCheck>("/fusion/camera_check", 10);
    timing_ = create_publisher<PickTiming>("/fusion/pick_timing", 10);
    picks_ = create_subscription<PickStatus>("/shelf/pick_status", 10,
        [this](PickStatus::ConstSharedPtr m) {on_picks(*m);});
    timer_ = create_wall_timer(20ms, [this] {update();});
  }

private:
  pick_fusion::Config read_config()
  {
    pick_fusion::Config c;
    c.rows = static_cast<int>(declare_parameter<int>("rows", c.rows));
    c.cols = static_cast<int>(declare_parameter<int>("cols", c.cols));
    for (int row = 1; row <= c.rows; ++row) {
      for (int col = 1; col <= c.cols; ++col) {
        const auto name = "zones." + pick_fusion::cell_name({row, col});
        const auto v = declare_parameter<std::vector<double>>(name, std::vector<double>{});
        if (v.size() < 6 || v.size() % 2) {throw std::invalid_argument(name + " needs x,y pairs");}
        pick_fusion::Zone zone;
        for (size_t i = 0; i < v.size(); i += 2) {zone.push_back({v[i], v[i + 1]});}
        c.zones.push_back(zone);
      }
    }
    c.min_confidence = declare_parameter<double>("min_confidence", c.min_confidence);
    c.min_visible_s = declare_parameter<double>("min_visible_s", c.min_visible_s);
    c.support_confidence = declare_parameter<double>("support_confidence", c.support_confidence);
    c.still_lead_s = declare_parameter<double>("still_lead_s", c.still_lead_s);
    c.still_travel = declare_parameter<double>("still_travel", c.still_travel);
    c.match_window_s = declare_parameter<double>("match_window_s", c.match_window_s);
    c.zone_margin = declare_parameter<double>("zone_margin", c.zone_margin);
    c.reach_grace_s = declare_parameter<double>("reach_grace_s", c.reach_grace_s);
    c.timeout_s = declare_parameter<double>("timeout_s", c.timeout_s);
    return c;
  }

  void on_curtain(const ShelfHands & msg)
  {
    pick_fusion::CurtainSample sample;
    sample.time = rclcpp::Time(msg.header.stamp).seconds();
    sample.valid = msg.valid;
    sample.multiple_hands = msg.multiple_hands;
    sample.present = !msg.hands.empty() || !msg.candidates.empty();
    if (msg.hands.size() == 1 && msg.hands[0].row && msg.hands[0].col) {
      sample.cell = pick_fusion::Cell{msg.hands[0].row, msg.hands[0].col};
    }
    core_.add_curtain(sample);
    update();
  }

  void on_camera(const Inspection & msg)
  {
    if (msg.status == "UNKNOWN") {return;}  // no working camera, no evidence
    pick_fusion::CameraSample sample;
    // The stamp is taken after inference. Go back to when the image was taken.
    sample.time = rclcpp::Time(msg.header.stamp).seconds() - camera_delay_ -
      std::max(0.0, msg.pipeline_age_ms) / 1000.0;
    for (const auto & box : msg.hands) {sample.hands.push_back({box.x, box.y, box.confidence});}
    core_.add_camera(sample);
    reaches_.add_camera(sample);
    update();
  }

  void on_request(const std::string & text)
  {
    const auto cell = pick_fusion::parse_cell(text);
    const auto stamp = now();
    const std::string problem =
      cell ? core_.request(*cell, stamp.seconds()) : "use a cell such as R2C3";
    if (!problem.empty()) {
      RCLCPP_WARN(get_logger(), "Request '%s' rejected: %s", text.c_str(), problem.c_str());
      return;
    }
    requested_at_ = stamp;
    RCLCPP_INFO(get_logger(), "Request %u: %s", core_.decision()->id, text.c_str());
    publish();
  }

  void update()
  {
    if (core_.update(now().seconds())) {publish();}
    check_reaches();
  }

  void publish()
  {
    const auto & decision = *core_.decision();
    PickDecision out;
    out.header.stamp = now();
    out.header.frame_id = "shelf";
    out.request_id = decision.id;
    out.requested_at = requested_at_;
    out.target = pick_fusion::cell_name(decision.target);
    out.done = decision.done();
    if (decision.curtain_cell) {out.curtain_cell = pick_fusion::cell_name(*decision.curtain_cell);}
    std::string summary;
    for (size_t i = 0; i < pick_fusion::kMethods; ++i) {
      const auto & outcome = decision.methods[i];
      pick_fusion::msg::MethodDecision method;
      method.method = pick_fusion::method_name(i);
      method.state = pick_fusion::state_name(outcome.state);
      method.time_s = static_cast<float>(outcome.time_s);
      method.reason = outcome.reason;
      summary += "  " + method.method + "=" + method.state +
        (outcome.reason.empty() ? "" : " (" + outcome.reason + ")");
      out.methods.push_back(method);
    }
    if (decision.nearest) {
      out.box_seen = true;
      out.box_x = static_cast<float>(decision.nearest->box.x);
      out.box_y = static_cast<float>(decision.nearest->box.y);
      out.box_confidence = static_cast<float>(decision.nearest->box.confidence);
      out.box_distance = static_cast<float>(decision.nearest->distance);
    }
    publisher_->publish(out);
    if (out.done) {
      RCLCPP_INFO(get_logger(), "Request %u, %s:%s", out.request_id, out.target.c_str(), summary.c_str());
    }
  }

  // The same rule for every reach of a pick list. shelf_mapper counts the pieces.
  void on_picks(const PickStatus & msg)
  {
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();
    if (msg.visits.empty()) {return;}
    // Only correct picks are timed: shelf_mapper knows the list. The times themselves are older.
    for (const auto & visit : msg.visits) {
      const auto it = confirmed_.find(visit.visit_id);
      if (it == confirmed_.end() || !visit.final) {continue;}
      if (visit.verdict == "OK") {
        it->second.header.stamp = msg.header.stamp;
        timing_->publish(it->second);
      }
      if (visit.verdict != "PICKING") {confirmed_.erase(it);}
    }
    const auto & visit = msg.visits.back();
    if (visit.camera != "WAITING") {return;}
    reaches_.observe(visit.visit_id, visit.options.size() == 1 ?
      pick_fusion::parse_cell(visit.options[0]) : std::nullopt, visit.final, stamp);
    check_reaches();
  }

  void check_reaches()
  {
    for (const auto & check : reaches_.update(now().seconds())) {
      CameraCheck out;
      out.header.stamp = now();
      out.visit_id = check.id;
      out.cell = pick_fusion::cell_name(check.cell);
      out.hand_seen = check.hand_seen;
      out.confirmed = check.confirmed;
      out.reason = check.reason;
      if (check.nearest) {
        out.box_seen = true;
        out.box_x = static_cast<float>(check.nearest->box.x);
        out.box_y = static_cast<float>(check.nearest->box.y);
        out.box_confidence = static_cast<float>(check.nearest->box.confidence);
        out.box_distance = static_cast<float>(check.nearest->distance);
      }
      if (check.confirmed) {
        PickTiming timing;
        timing.header.frame_id = "shelf";
        timing.visit_id = check.id;
        timing.cell = out.cell;
        timing.hand_seen = to_stamp(check.hand_seen_at);
        timing.curtain = to_stamp(check.started_at);
        timing.confirmed = out.header.stamp;
        confirmed_[check.id] = timing;
        if (confirmed_.size() > 20) {confirmed_.erase(confirmed_.begin());}
      }
      checks_->publish(out);
      RCLCPP_INFO(get_logger(), "Reach %u, %s: %s", out.visit_id, out.cell.c_str(),
        out.confirmed ? "camera confirmed" : out.reason.c_str());
    }
  }

  static builtin_interfaces::msg::Time to_stamp(double seconds)
  {
    return rclcpp::Time(static_cast<int64_t>(seconds * 1e9), RCL_ROS_TIME);
  }

  std::map<uint32_t, PickTiming> confirmed_;  // by visit, until the piece is counted
  rclcpp::Publisher<PickTiming>::SharedPtr timing_;
  pick_fusion::Config config_;
  pick_fusion::FusionCore core_;
  pick_fusion::ReachMonitor reaches_;
  rclcpp::Publisher<CameraCheck>::SharedPtr checks_;
  rclcpp::Subscription<PickStatus>::SharedPtr picks_;
  double camera_delay_{0.1};
  rclcpp::Time requested_at_;
  rclcpp::Publisher<PickDecision>::SharedPtr publisher_;
  rclcpp::Subscription<ShelfHands>::SharedPtr hands_;
  rclcpp::Subscription<Inspection>::SharedPtr camera_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<FusionNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("fusion_node"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
