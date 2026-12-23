// Writes one CSV row per finished request. Files are written on their own thread,
// so slow storage never delays ROS.
//
// After each trial, say what really happened. Only this node reads the answer:
//   ros2 topic pub --once /trial/label std_msgs/msg/String "{data: hand R2C3}"
//   ros2 topic pub --once /trial/label std_msgs/msg/String "{data: object}"
// Reaches of a pick list go to a second file, picks_*.csv, with no action needed.
// A row is written when its label arrives, or without one when the next request ends.
#include <condition_variable>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include <light_curtain/msg/camera_check.hpp>
#include <light_curtain/msg/pick_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "pick_fusion/fusion_core.hpp"
#include "pick_fusion/msg/pick_decision.hpp"

using light_curtain::msg::CameraCheck;
using light_curtain::msg::PickStatus;
using pick_fusion::msg::PickDecision;

namespace
{
std::string quoted(const std::string & text)
{
  std::string out = "\"";
  for (char c : text) {out += c == '"' ? "\"\"" : std::string(1, c);}
  return out + "\"";
}

// "hand R2C3" -> "hand R2C3", "object" -> "object", anything else -> nothing.
std::optional<std::string> checked_label(const std::string & text)
{
  std::istringstream in(text);
  std::string kind, cell, extra;
  in >> kind >> cell >> extra;
  if (kind == "object" && cell.empty()) {return kind;}
  const auto parsed = pick_fusion::parse_cell(cell);
  if (kind == "hand" && parsed && extra.empty()) {
    return "hand " + pick_fusion::cell_name(*parsed);
  }
  return std::nullopt;
}
}  // namespace

class TrialLogger : public rclcpp::Node
{
public:
  TrialLogger()
  : Node("trial_logger")
  {
    const std::filesystem::path directory = declare_parameter<std::string>("log_dir", "");
    if (directory.empty()) {throw std::invalid_argument("Set log_dir");}
    std::filesystem::create_directories(directory);
    const std::time_t time = std::time(nullptr);
    std::tm local{};
    localtime_r(&time, &local);
    char tag[32];
    std::strftime(tag, sizeof(tag), "%Y%m%d_%H%M%S", &local);
    const auto path = directory / ("trials_" + std::string(tag) + ".csv");
    const auto picks_path = directory / ("picks_" + std::string(tag) + ".csv");
    file_.open(path);
    picks_file_.open(picks_path);
    if (!file_ || !picks_file_) {throw std::runtime_error("Could not write to " + directory.string());}
    picks_file_ << "time_s,set,reach_id,cell,verdict,camera,note,hand_seen,in_zone,"
      "box_x,box_y,box_confidence,box_distance" << std::endl;
    file_ << "request_id,requested_at_s,target,label,should_confirm,curtain_cell";
    for (size_t i = 0; i < pick_fusion::kMethods; ++i) {
      const std::string name = pick_fusion::method_name(i);
      file_ << ',' << name << ',' << name << "_time_s," << name << "_reason";
    }
    file_ << ",box_x,box_y,box_confidence,box_distance" << std::endl;
    decisions_ = create_subscription<PickDecision>("/fusion/decision", 10,
        [this](PickDecision::ConstSharedPtr m) {on_decision(*m);});
    labels_ = create_subscription<std_msgs::msg::String>("/trial/label", 10,
        [this](std_msgs::msg::String::ConstSharedPtr m) {on_label(m->data);});
    picks_ = create_subscription<PickStatus>("/shelf/pick_status", 10,
        [this](PickStatus::ConstSharedPtr m) {on_picks(*m);});
    checks_ = create_subscription<CameraCheck>("/fusion/camera_check", 10,
        [this](CameraCheck::ConstSharedPtr m) {
          check_[m->visit_id] = *m;
          if (check_.size() > 100) {check_.erase(check_.begin());}
        });
    writer_ = std::thread(&TrialLogger::write_loop, this);
    RCLCPP_INFO(get_logger(), "Logging trials to %s", path.c_str());
  }

  ~TrialLogger() override
  {
    finish_row("");
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    wake_.notify_one();
    writer_.join();
  }

private:
  void on_decision(const PickDecision & msg)
  {
    if (!msg.done) {return;}
    finish_row("");  // the previous trial was never labelled
    waiting_ = msg;
  }

  // One row when a reach is settled, another if the operator accepts it, and one
  // for the whole set when it is complete or finished.
  void on_picks(const PickStatus & msg)
  {
    const double time = rclcpp::Time(msg.header.stamp).seconds();
    for (const auto & visit : msg.visits) {
      if (!visit.final || visit.verdict == "PICKING") {continue;}
      if (!logged_.insert({visit.visit_id, visit.camera == "MANUAL"}).second) {continue;}
      std::string cell;
      for (const auto & option : visit.options) {cell += (cell.empty() ? "" : " or ") + option;}
      std::ostringstream row;
      row << std::fixed << std::setprecision(4) << time << ',' << int(msg.set_number) << ',' <<
        visit.visit_id << ',' << cell << ',' << visit.verdict << ',' << visit.camera << ',' <<
        quoted(visit.note);
      const auto it = check_.find(visit.visit_id);
      if (it == check_.end()) {
        row << ",,,,,,";
      } else {
        const auto & c = it->second;
        row << ',' << c.hand_seen << ',' << c.confirmed;
        if (c.box_seen) {
          row << ',' << c.box_x << ',' << c.box_y << ',' << c.box_confidence << ',' << c.box_distance;
        } else {
          row << ",,,,";
        }
      }
      push(row.str(), true);
    }
    const std::string ended = msg.state == "OK" ? "OK" : msg.finish_requested ? "FINISHED" : "";
    if (!ended.empty() && ended != ended_) {
      std::ostringstream row;
      row << std::fixed << std::setprecision(4) << time << ',' << int(msg.set_number) << ",,SET," <<
        ended << ",," << quoted(msg.detail) << ",,,,,,";
      push(row.str(), true);
    }
    ended_ = ended;
  }

  void on_label(const std::string & text)
  {
    const auto label = checked_label(text);
    if (!label) {
      RCLCPP_WARN(get_logger(), "Label '%s' ignored. Use \"hand R2C3\" or \"object\"", text.c_str());
    } else if (!waiting_) {
      RCLCPP_WARN(get_logger(), "Label ignored: no finished request is waiting for one");
    } else {
      RCLCPP_INFO(get_logger(), "Request %u labelled: %s", waiting_->request_id, label->c_str());
      finish_row(*label);
    }
  }

  void finish_row(const std::string & label)
  {
    if (!waiting_) {return;}
    const PickDecision & d = *waiting_;
    std::ostringstream row;
    row << std::fixed << std::setprecision(4);
    row << d.request_id << ',' << rclcpp::Time(d.requested_at).seconds() << ',' << d.target << ',' <<
      label << ',' << (label.empty() ? "" : label == "hand " + d.target ? "1" : "0") << ',' <<
      d.curtain_cell;
    for (const auto & method : d.methods) {
      row << ',' << method.state << ',' << method.time_s << ',' << quoted(method.reason);
    }
    if (d.box_seen) {
      row << ',' << d.box_x << ',' << d.box_y << ',' << d.box_confidence << ',' << d.box_distance;
    } else {
      row << ",,,,";
    }
    waiting_.reset();
    push(row.str(), false);
  }

  void push(std::string row, bool pick)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      rows_.push({std::move(row), pick});
    }
    wake_.notify_one();
  }

  void write_loop()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
      wake_.wait(lock, [this] {return stopping_ || !rows_.empty();});
      if (rows_.empty()) {return;}
      const auto [row, pick] = std::move(rows_.front());
      rows_.pop();
      lock.unlock();
      std::ofstream & file = pick ? picks_file_ : file_;
      file << row << std::endl;
      if (!file) {RCLCPP_ERROR(get_logger(), "Could not write the trial log");}
      lock.lock();
    }
  }

  std::ofstream file_, picks_file_;
  std::map<uint32_t, CameraCheck> check_;
  std::set<std::pair<uint32_t, bool>> logged_;
  std::string ended_;
  rclcpp::Subscription<PickStatus>::SharedPtr picks_;
  rclcpp::Subscription<CameraCheck>::SharedPtr checks_;
  std::optional<PickDecision> waiting_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::queue<std::pair<std::string, bool>> rows_;
  bool stopping_{false};
  rclcpp::Subscription<PickDecision>::SharedPtr decisions_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr labels_;
  std::thread writer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<TrialLogger>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("trial_logger"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
