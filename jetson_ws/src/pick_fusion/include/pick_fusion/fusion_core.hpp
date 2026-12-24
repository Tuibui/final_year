// Decides whether a hand really entered the requested cell. No ROS. NON-SAFETY.
//
// Three methods judge the same evidence, so one set of trials compares them all:
//   curtain_only  the light curtains report the requested cell
//   and_rule      and the camera sees a hand at about the same time
//   and_position  and that hand is inside the zone of the requested cell in the image,
//                 from first to last sight for at least min_visible_s, and it did not
//                 just stay still in front of the shelf (proposed)
//
// Only evidence from after the request counts. Otherwise the end of the previous
// reach could confirm the next request for the same cell.
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace pick_fusion
{
struct Cell
{
  int row{0}, col{0};
  bool operator==(const Cell & o) const {return row == o.row && col == o.col;}
};
std::string cell_name(const Cell & cell);
std::optional<Cell> parse_cell(const std::string & text);  // "R2C3"

struct Point {double x{0}, y{0};};  // fractions of the image
using Zone = std::vector<Point>;     // polygon, corners in order
// 0 inside the polygon, otherwise the distance to its nearest edge.
double distance_to(const Zone & zone, double x, double y);

struct Config
{
  int rows{5}, cols{4};
  std::vector<Zone> zones;         // rows x cols, row by row
  double min_confidence{0.5};
  // An object mistaken for a hand shows up only briefly. A real hand is seen going in
  // and again coming out, often with a gap while the shelf hides it. So the time from
  // the first to the last sight in the zone is measured, not consecutive images.
  double min_visible_s{0.3};       // 0: one image is enough
  double support_confidence{0.4};  // images this good extend that time; one must reach min_confidence
  // Seen from above, a hand held in front of one row covers the zone of the row below. If
  // something else then blocks the beams, that hand was there before and stays afterwards.
  // A hand that is seen this long before and after the reach without moving does not count.
  double still_lead_s{0.4};        // 0: do not check
  double still_travel{0.1};        // less movement than this is "still", fraction of image width
  double match_window_s{0.25};     // curtain and camera times may differ by this
  double zone_margin{0.01};        // hand box centre may be this far outside the zone
  double reach_grace_s{0.8};       // late camera results after the hand has left
  double timeout_s{15.0};
};

struct CurtainSample
{
  double time{0};
  bool valid{false};            // both curtains healthy
  bool multiple_hands{false};
  bool present{false};          // something is in the shelf
  std::optional<Cell> cell;     // confirmed cell
};

struct HandBox {double x{0}, y{0}, confidence{0};};

struct CameraSample
{
  double time{0};               // when the image was taken
  std::vector<HandBox> hands;
};

// The sights of a hand inside one cell zone.
struct Sighting
{
  bool still{false};  // a hand was left out because it did not move with the reach
  std::optional<double> first, last;
  double best{0};
  double x{0}, y{0};  // where it was first
  void add(double time, const HandBox & box);
  bool enough(const Config & config) const;
};

// Sights in the zone during a reach. "end" is empty while the reach lasts. A hand that
// may still turn out not to move with the reach is left out until that is known.
Sighting sights_in_zone(
  const std::deque<CameraSample> & images, const Zone & zone, double start,
  const std::optional<double> & end, const Config & config);

// When the hand at x, y at this time came into view: it is followed back from image to image,
// not before "earliest". Another hand in the image is not mistaken for it.
double first_seen(
  const std::deque<CameraSample> & images, double time, double x, double y, double earliest,
  double min_confidence);

enum class State {Waiting, Confirmed, Withheld};
enum Method : size_t {CurtainOnly, AndRule, AndPosition, kMethods};
const char * method_name(size_t method);
const char * state_name(State state);

struct Outcome
{
  State state{State::Waiting};
  double time_s{0};
  std::string reason;
};

struct Evidence {HandBox box; double distance{0};};

struct Decision
{
  uint32_t id{0};
  Cell target;
  double requested_at{0};
  std::optional<Cell> curtain_cell;
  std::array<Outcome, kMethods> methods;
  std::optional<Evidence> nearest;
  bool done() const;
};

class FusionCore
{
public:
  explicit FusionCore(Config config);

  // Returns the reason if the request cannot start, or an empty string.
  std::string request(const Cell & target, double now);
  void add_curtain(const CurtainSample & sample);
  // Leave out samples from a camera that is not working.
  void add_camera(const CameraSample & sample);
  // Returns true when the decision changed.
  bool update(double now);
  const std::optional<Decision> & decision() const {return decision_;}

private:
  bool active() const {return decision_ && !decision_->done();}
  void withhold(double now);
  std::string reason_for(size_t method) const;

  Config config_;
  std::optional<Decision> decision_;
  std::optional<CurtainSample> last_curtain_;
  std::deque<double> hits_;            // times the curtains saw the target cell
  std::deque<CameraSample> images_;    // since the request
  bool started_{false}, multiple_{false}, image_during_hit_{false}, hand_during_hit_{false};
  bool brief_{false}, still_{false};  // why a hand in the zone was not enough
  std::optional<Cell> wrong_;
  std::optional<double> left_at_;
  uint32_t next_id_{1};
};

struct ReachCheck
{
  uint32_t id{0};
  Cell cell;
  bool hand_seen{false}, confirmed{false};
  std::string reason;
  std::optional<Evidence> nearest;
  double hand_seen_at{0}, started_at{0};  // only when confirmed
};

// The and_position rule for free picking from a list: the curtains say which cell a
// reach entered, and the camera must see a hand in that cell's zone meanwhile.
class ReachMonitor
{
public:
  explicit ReachMonitor(Config config) : config_(std::move(config)) {}
  // The latest state of a reach. "cell" is empty while unknown or ambiguous.
  void observe(uint32_t id, const std::optional<Cell> & cell, bool final, double time);
  void add_camera(const CameraSample & sample) {images_.push_back(sample);}
  // Each reach is answered once: at once if confirmed, otherwise after the grace time.
  std::vector<ReachCheck> update(double now);

private:
  struct Reach
  {
    uint32_t id{0};
    double start{0};
    std::optional<double> end;
    std::optional<Cell> cell;
    double after{0};  // end of the reach before
  };
  ReachCheck check(const Reach & reach) const;
  Config config_;
  std::vector<Reach> open_;
  std::deque<uint32_t> answered_;
  double last_end_{0};  // the hand is not followed back into the previous reach
  std::deque<CameraSample> images_;
};
}  // namespace pick_fusion
