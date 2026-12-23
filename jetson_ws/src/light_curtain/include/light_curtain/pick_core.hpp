// Pick list, quantities and reach verdicts for the shelf. No ROS. NON-SAFETY.
#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "light_curtain/shelf_core.hpp"

namespace light_curtain
{
std::string cell_name(const Cell & cell);

// Large parts use per_reach = 1. Small parts taken together use per_reach = quantity.
struct Requirement
{
  Cell cell;
  int quantity{1};
  int per_reach{1};
  bool operator==(const Requirement & o) const
  {
    return cell == o.cell && quantity == o.quantity && per_reach == o.per_reach;
  }
};

// "R1C1, R2C3:3/1" = one piece from R1C1, and three from R2C3 one at a time.
// Throws std::invalid_argument.
std::vector<Requirement> parse_plan(const std::string & text);

struct Progress
{
  Requirement requirement;
  int picked{0};
  int remaining() const {return requirement.quantity - picked;}
  int next_quantity() const {return std::min(remaining(), requirement.per_reach);}
  int reaches() const {return (requirement.quantity + requirement.per_reach - 1) / requirement.per_reach;}
  int reaches_done() const {return (picked + requirement.per_reach - 1) / requirement.per_reach;}
};

// Camera evidence for a reach. Pieces are credited only when it is NotUsed, Confirmed or Manual.
enum class Camera {NotUsed, Waiting, Confirmed, Withheld, Manual};
const char * camera_name(Camera camera);

struct Judged
{
  Visit visit;
  Camera camera{Camera::NotUsed};
  std::string verdict;  // PICKING, OK, ERROR, VERIFY
  std::string note;
};

struct PickReport
{
  std::string state;  // IDLE, PICKING, OK, VERIFY, ERROR
  std::vector<Judged> judged, active;
  std::vector<Cell> done, wrong, doubt;
  std::vector<Progress> progress;
  bool shortage_alert{false};
  int errors{0};
};

// One reach lasts from the first blocked beam until both healthy curtains clear.
// Holding or moving the hand cannot earn more than one pick, and lost data or a
// second hand invalidates the whole reach.
class ReachTracker
{
public:
  std::optional<Visit> observe(
    const MapResult & result, bool blocked, bool valid, const std::vector<Cell> & live_options);
  bool active() const {return active_.has_value();}

private:
  std::optional<Visit> active_;
  uint32_t next_id_{1};
};

class PickChecker
{
public:
  using Clock = std::function<double()>;
  explicit PickChecker(Clock clock, double alert_seconds = 1.0);

  // Starts a new set and clears the previous counts and errors.
  void set_plan(const std::vector<Requirement> & plan, int set_number = 0);
  void add(const Visit & visit);
  // Every reach then needs a camera check. One that never comes counts as withheld.
  void require_camera(double timeout_seconds) {camera_timeout_ = timeout_seconds;}
  void camera_check(uint32_t visit_id, bool confirmed, const std::string & reason);
  // The operator vouches for the latest reach that the camera withheld.
  bool accept();
  bool waiting_for_camera() const;
  void finish();
  PickReport report() const;

  bool has_plan() const {return !plan_.empty();}
  const std::vector<Requirement> & plan() const {return plan_;}
  int set_number() const {return set_number_;}
  bool finish_requested() const {return finished_at_.has_value();}

private:
  struct Entry
  {
    Visit visit;
    double updated;
    Camera camera{Camera::NotUsed};
    std::string camera_reason;
  };
  Judged judge(const Entry & entry, const std::map<Cell, int> & remaining) const;
  const Requirement * find(const Cell & cell) const;

  Clock clock_;
  double alert_seconds_;
  std::optional<double> camera_timeout_;
  std::vector<Requirement> plan_;
  std::vector<Entry> visits_;  // oldest first
  int set_number_{0};
  std::optional<double> finished_at_;
  int shortage_finishes_{0};
};
}  // namespace light_curtain
