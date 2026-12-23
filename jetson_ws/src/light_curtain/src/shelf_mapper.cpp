// Maps GL-R rows and GL-V columns to shelf cells and checks them against the pick
// list. One thread, so events are handled in the order they arrive. NON-SAFETY.
#include <algorithm>
#include <cctype>
#include <chrono>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "light_curtain/curtain_message.hpp"
#include "light_curtain/msg/camera_check.hpp"
#include "light_curtain/msg/pick_status.hpp"
#include "light_curtain/msg/shelf_hands.hpp"
#include "light_curtain/pick_core.hpp"
#include "light_curtain/shelf_core.hpp"

using namespace std::chrono_literals;
using light_curtain::BeamStatus;
using light_curtain::Cell;
using light_curtain::CurtainStatus;
using light_curtain::cell_name;
using light_curtain::msg::CameraCheck;
using light_curtain::msg::HandCell;
using light_curtain::msg::PickStatus;
using light_curtain::msg::ShelfHands;

namespace
{
std::string trim_upper(const std::string & text)
{
  std::string out;
  for (unsigned char c : text) {out += static_cast<char>(std::toupper(c));}
  const auto first = out.find_first_not_of(" \t\r\n");
  return first == std::string::npos ? "" : out.substr(first, out.find_last_not_of(" \t\r\n") - first + 1);
}

std::vector<std::string> names(const std::vector<Cell> & cells)
{
  std::vector<std::string> out;
  for (const auto & cell : cells) {out.push_back(cell_name(cell));}
  return out;
}

std::string join(const std::vector<std::string> & parts, const std::string & separator)
{
  std::string out;
  for (const auto & part : parts) {out += (out.empty() ? "" : separator) + part;}
  return out;
}
}  // namespace

class ShelfMapperNode : public rclcpp::Node
{
public:
  ShelfMapperNode()
  : Node("shelf_mapper"), mapper_(read_config()), picks_([this] {return now().seconds();})
  {
    x_.reverse = declare_parameter<bool>("x_reverse", true);   // beam 52 at the top
    y_.reverse = declare_parameter<bool>("y_reverse", false);  // beam 1 at the left
    x_.beams = mapper_.config().x_beams;
    y_.beams = mapper_.config().y_beams;
    stale_ = declare_parameter<double>("stale_timeout_s", 1.5);
    for (const auto & text : declare_parameter<std::vector<std::string>>(
        "pick_sets", std::vector<std::string>{}))
    {
      sets_.push_back(checked_plan(text));
    }
    if (sets_.size() > 255) {throw std::invalid_argument("At most 255 pick sets");}
    if (declare_parameter<bool>("require_camera", false)) {
      picks_.require_camera(declare_parameter<double>("camera_timeout_s", 4.0));
      subscriptions_.push_back(create_subscription<CameraCheck>("/fusion/camera_check", 10,
          [this](CameraCheck::ConstSharedPtr m) {
            picks_.camera_check(m->visit_id, m->confirmed, m->reason);
            publish_picks();
          }));
    }
    hands_pub_ = create_publisher<ShelfHands>("/shelf/hands", 10);
    picks_pub_ = create_publisher<PickStatus>("/shelf/pick_status", 10);
    subscriptions_.push_back(create_subscription<CurtainStatus>(
        declare_parameter<std::string>("x_topic", "/gl_r/status"), rclcpp::SensorDataQoS(),
        [this](CurtainStatus::ConstSharedPtr m) {on_curtain(*m, x_);}));
    subscriptions_.push_back(create_subscription<CurtainStatus>(
        declare_parameter<std::string>("y_topic", "/gl_v/status"), rclcpp::SensorDataQoS(),
        [this](CurtainStatus::ConstSharedPtr m) {on_curtain(*m, y_);}));
    subscriptions_.push_back(create_subscription<std_msgs::msg::String>(
        "/shelf/pick_list", 10,
        [this](std_msgs::msg::String::ConstSharedPtr m) {on_command(m->data);}));
    timer_ = create_wall_timer(200ms, [this] {
          watchdog();
          publish_picks();
        });
    RCLCPP_INFO(get_logger(), "Mapping %d x %d beams to %d rows x %d columns, one hand, %zu pick sets",
      x_.beams, y_.beams, mapper_.config().rows, mapper_.config().cols, sets_.size());
  }

private:
  struct Axis
  {
    int beams{0};
    bool reverse{false};
    bool ok{false};
    double seen{0.0};
    std::optional<double> stamp;
  };

  light_curtain::MapperConfig read_config()
  {
    light_curtain::MapperConfig c;
    c.rows = static_cast<int>(declare_parameter<int>("rows", c.rows));
    c.cols = static_cast<int>(declare_parameter<int>("cols", c.cols));
    c.x_beams = static_cast<int>(declare_parameter<int>("x_beams", c.x_beams));
    c.y_beams = static_cast<int>(declare_parameter<int>("y_beams", c.y_beams));
    c.x_edges = declare_parameter<std::vector<double>>("x_edges", std::vector<double>{0.0});
    c.y_edges = declare_parameter<std::vector<double>>("y_edges", std::vector<double>{0.0});
    if (c.x_edges.size() < 2) {c.x_edges.clear();}  // [0.0] = equal split
    if (c.y_edges.size() < 2) {c.y_edges.clear();}
    c.pair_window_s = declare_parameter<double>("pair_window_s", c.pair_window_s);
    c.min_separation_s = declare_parameter<double>("min_separation_s", c.min_separation_s);
    c.initial_delay_s = declare_parameter<double>("initial_y_minus_x_delay_s", c.initial_delay_s);
    c.max_gap = static_cast<int>(declare_parameter<int>("max_gap", c.max_gap));
    c.multiple_hands_s = declare_parameter<double>("multiple_hands_s", c.multiple_hands_s);
    c.min_beams = static_cast<int>(declare_parameter<int>("min_beams", c.min_beams));
    c.min_overlap_beams =
      static_cast<int>(declare_parameter<int>("min_overlap_beams", c.min_overlap_beams));
    return c;
  }

  std::vector<light_curtain::Requirement> checked_plan(const std::string & text) const
  {
    auto plan = light_curtain::parse_plan(text);
    for (const auto & item : plan) {
      if (item.cell.row < 1 || item.cell.row > mapper_.config().rows || item.cell.col < 1 ||
        item.cell.col > mapper_.config().cols)
      {
        throw std::invalid_argument("cell outside the shelf: " + cell_name(item.cell));
      }
    }
    return plan;
  }

  void clear(const Axis & axis)
  {
    if (&axis == &x_) {mapper_.clear_x();} else {mapper_.clear_y();}
  }

  void on_curtain(const CurtainStatus & msg, Axis & axis)
  {
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();
    if (axis.stamp && stamp < *axis.stamp) {return;}
    axis.stamp = stamp;
    axis.seen = now().seconds();
    const auto count = static_cast<size_t>(axis.beams);
    std::vector<bool> blocked(count), present(count);
    axis.ok = msg.beams.size() == count;
    for (const auto & beam : msg.beams) {
      if (beam.index >= count || present[beam.index] || beam.health != BeamStatus::HEALTH_OK) {
        axis.ok = false;
        break;
      }
      present[beam.index] = true;
      blocked[beam.index] = beam.blocked;
    }
    if (!axis.ok) {
      clear(axis);
    } else {
      if (axis.reverse) {std::reverse(blocked.begin(), blocked.end());}
      if (&axis == &x_) {mapper_.update_x(blocked, stamp);} else {mapper_.update_y(blocked, stamp);}
    }
    update();
  }

  void watchdog()
  {
    const double time = now().seconds();
    for (Axis * axis : {&x_, &y_}) {
      if (time - axis->seen > stale_) {
        axis->ok = false;
        axis->stamp.reset();
        clear(*axis);
      }
    }
    if (!x_.ok || !y_.ok) {update();}
  }

  void update()
  {
    ShelfHands out;
    out.header.stamp = now();
    out.header.frame_id = "shelf";
    if (!x_.ok || !y_.ok) {
      const auto error = mapper_.check_multiple_hands(false);
      record(error.value_or(light_curtain::MapResult{}), false);
      std::vector<std::string> bad;
      if (!x_.ok) {bad.push_back("GL-R (X)");}
      if (!y_.ok) {bad.push_back("GL-V (Y)");}
      if (mapping_valid_) {
        mapper_.reset();
        mapping_valid_ = false;
        x_.ok = y_.ok = false;  // require a fresh sample from both
      }
      out.multiple_hands = mapper_.multiple_hands();
      out.detail = error ? error->detail : "unavailable: " + join(bad, ", ");
    } else {
      const auto result = mapper_.resolve(now().seconds());
      record(result, true);
      mapping_valid_ = true;
      out.valid = true;
      out.multiple_hands = result.multiple_hands;
      for (const auto & hand : result.hands) {out.hands.push_back(message(hand));}
      for (const auto & hand : result.candidates) {out.candidates.push_back(message(hand));}
      out.hand_count = static_cast<uint8_t>(out.hands.size());
      out.detail = result.detail;
    }
    out.y_minus_x_delay_s = static_cast<float>(mapper_.y_minus_x_delay());
    hands_pub_->publish(out);
  }

  // Raw 1-based beam numbers.
  static std::pair<uint16_t, uint16_t> raw_beams(const light_curtain::Blob & blob, const Axis & axis)
  {
    return axis.reverse ?
           std::make_pair(static_cast<uint16_t>(axis.beams - blob.last),
             static_cast<uint16_t>(axis.beams - blob.first)) :
           std::make_pair(static_cast<uint16_t>(blob.first + 1), static_cast<uint16_t>(blob.last + 1));
  }

  HandCell message(const light_curtain::HandPosition & hand) const
  {
    HandCell out;
    out.hand_id = hand.id;
    out.row = static_cast<uint8_t>(hand.cell.row);
    out.col = static_cast<uint8_t>(hand.cell.col);
    if (hand.x) {std::tie(out.x_first, out.x_last) = raw_beams(*hand.x, x_);}
    if (hand.y) {std::tie(out.y_first, out.y_last) = raw_beams(*hand.y, y_);}
    return out;
  }

  void record(const light_curtain::MapResult & result, bool valid)
  {
    const bool error_changed = result.multiple_hands != last_multiple_;
    last_multiple_ = result.multiple_hands;
    std::vector<Cell> live;
    for (const auto & hand : result.hands) {
      if (hand.x && hand.y) {live = mapper_.options_of(*hand.x, *hand.y);}
    }
    const auto visit = reaches_.observe(result, mapper_.blocked(), valid, live);
    if (visit) {
      picks_.add(*visit);
      notice_.clear();
      if (visit->final && picks_.has_plan()) {
        for (const auto & judged : picks_.report().judged) {
          if (judged.visit.id == visit->id && judged.verdict == "ERROR") {
            RCLCPP_WARN(get_logger(), "Set %02d, reach %u: %s", picks_.set_number(), visit->id,
              judged.note.c_str());
          }
        }
      }
    }
    if (error_changed || (visit && picks_.has_plan())) {publish_picks();}
  }

  void on_command(const std::string & text)
  {
    const std::string command = trim_upper(text);
    try {
      if (reaches_.active() || mapper_.blocked() || mapper_.multiple_hands()) {
        throw std::invalid_argument("remove all hands before starting or finishing a set");
      }
      if (picks_.waiting_for_camera()) {
        throw std::invalid_argument("wait for the camera check of the last reach");
      }
      if (command == "FINISH") {
        if (!picks_.has_plan()) {throw std::invalid_argument("start a pick set first");}
        picks_.finish();
      } else if (command == "ACCEPT") {
        if (!picks_.accept()) {throw std::invalid_argument("no reach is waiting to be accepted");}
      } else if (command.rfind("SET ", 0) == 0) {
        int number = 0;
        try {
          number = std::stoi(command.substr(4));
        } catch (const std::exception &) {
        }
        if (number < 1 || number > static_cast<int>(sets_.size())) {
          throw std::invalid_argument("set number must be 1-" + std::to_string(sets_.size()));
        }
        if (picks_.set_number() && !picks_.finish_requested() && picks_.report().state != "OK") {
          throw std::invalid_argument("complete the current set or press Finish first");
        }
        picks_.set_plan(sets_[static_cast<size_t>(number) - 1], number);
        idle_detail_ = "Set " + std::to_string(number) + " ready";
      } else {
        const auto plan = checked_plan(command);
        picks_.set_plan(plan);
        idle_detail_ = plan.empty() ? "no pick list" : "pick list ready";
      }
      notice_.clear();
      RCLCPP_INFO(get_logger(), "Pick command: %s", command.empty() ? "clear" : command.c_str());
    } catch (const std::exception & error) {
      notice_ = std::string("pick command rejected: ") + error.what();
      RCLCPP_WARN(get_logger(), "%s", notice_.c_str());
    }
    publish_picks();
  }

  void publish_picks()
  {
    const auto report = picks_.report();
    PickStatus out;
    out.header.stamp = now();
    out.state = report.state;
    out.set_number = static_cast<uint8_t>(picks_.set_number());
    out.finish_requested = picks_.finish_requested();
    std::vector<std::string> missing;
    for (const auto & item : report.progress) {
      light_curtain::msg::PickProgress p;
      p.cell = cell_name(item.requirement.cell);
      p.quantity = static_cast<uint32_t>(item.requirement.quantity);
      p.picked = static_cast<uint32_t>(item.picked);
      p.per_reach = static_cast<uint32_t>(item.requirement.per_reach);
      p.next_quantity = static_cast<uint32_t>(item.next_quantity());
      p.reaches = static_cast<uint32_t>(item.reaches());
      p.reaches_done = static_cast<uint32_t>(item.reaches_done());
      out.expected.push_back(p.cell);
      if (item.remaining()) {missing.push_back(p.cell + ": " + std::to_string(item.remaining()));}
      out.progress.push_back(p);
    }
    out.done = names(report.done);
    out.wrong = names(report.wrong);
    out.doubt = names(report.doubt);
    constexpr size_t kKeep = 30;
    for (size_t i = report.judged.size() > kKeep ? report.judged.size() - kKeep : 0;
      i < report.judged.size(); ++i)
    {
      const auto & judged = report.judged[i];
      light_curtain::msg::PickVisit v;
      v.visit_id = judged.visit.id;
      v.verdict = judged.verdict;
      v.final = judged.visit.final;
      v.options = names(judged.visit.options);
      v.note = judged.note;
      v.camera = light_curtain::camera_name(judged.camera);
      out.visits.push_back(v);
    }
    out.detail = describe(report, missing);
    if (mapper_.multiple_hands()) {
      out.state = "ERROR";
      out.detail = "Multiple hands detected. Remove all hands before picking again.";
    }
    picks_pub_->publish(out);
  }

  std::string describe(
    const light_curtain::PickReport & report, const std::vector<std::string> & missing) const
  {
    if (!notice_.empty()) {return notice_;}
    const light_curtain::Judged * last = nullptr;
    for (const auto & judged : report.active) {
      if (judged.verdict == report.state) {last = &judged;}
    }
    if (!last && !report.judged.empty() && report.judged.back().verdict == "OK") {
      last = &report.judged.back();
    }
    std::string detail = idle_detail_;
    if (report.shortage_alert) {
      detail = "Shortage (planned pieces remaining): " + join(missing, ", ");
    } else if (report.state == "OK") {
      detail = "Set complete";
    } else if (last) {
      detail = (last->visit.options.empty() ? "" : join(names(last->visit.options), " or ") + ": ") +
        last->note;
    } else if (report.state == "PICKING" && !report.judged.empty()) {
      detail = "Continue picking green cells";
    }
    if (report.errors && report.state != "ERROR") {
      detail += " · " + std::to_string(report.errors) + " recorded error(s)";
    }
    return detail;
  }

  light_curtain::ShelfMapper mapper_;
  light_curtain::PickChecker picks_;
  light_curtain::ReachTracker reaches_;
  Axis x_, y_;
  double stale_{1.5};
  bool mapping_valid_{false}, last_multiple_{false};
  std::vector<std::vector<light_curtain::Requirement>> sets_;
  std::string notice_;
  std::string idle_detail_{"no pick list (publish e.g. \"R1C1,R2C3:3/1\" on /shelf/pick_list)"};
  rclcpp::Publisher<ShelfHands>::SharedPtr hands_pub_;
  rclcpp::Publisher<PickStatus>::SharedPtr picks_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<ShelfMapperNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("shelf_mapper"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
