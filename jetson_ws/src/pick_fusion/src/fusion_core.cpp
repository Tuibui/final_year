#include "pick_fusion/fusion_core.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <regex>
#include <stdexcept>
#include <utility>

namespace pick_fusion
{
std::string cell_name(const Cell & cell)
{
  return "R" + std::to_string(cell.row) + "C" + std::to_string(cell.col);
}

std::optional<Cell> parse_cell(const std::string & text)
{
  static const std::regex pattern(R"(\s*[Rr](\d{1,3})[Cc](\d{1,3})\s*)");
  std::smatch match;
  if (!std::regex_match(text, match, pattern)) {return std::nullopt;}
  return Cell{std::stoi(match[1]), std::stoi(match[2])};
}

double distance_to(const Zone & zone, double x, double y)
{
  bool inside = false;
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0, j = zone.size() - 1; i < zone.size(); j = i++) {
    const Point & a = zone[j];
    const Point & b = zone[i];
    if ((a.y > y) != (b.y > y) && x < a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y)) {
      inside = !inside;
    }
    const double dx = b.x - a.x, dy = b.y - a.y, length2 = dx * dx + dy * dy;
    const double t = length2 > 0 ?
      std::clamp(((x - a.x) * dx + (y - a.y) * dy) / length2, 0.0, 1.0) : 0.0;
    best = std::min(best, std::hypot(x - a.x - t * dx, y - a.y - t * dy));
  }
  return inside ? 0.0 : best;
}

const char * method_name(size_t method)
{
  static constexpr const char * kNames[] = {"curtain_only", "and_rule", "and_position"};
  return kNames[method];
}

const char * state_name(State state)
{
  return state == State::Waiting ? "WAITING" : state == State::Confirmed ? "CONFIRMED" : "WITHHELD";
}

bool Decision::done() const
{
  return std::none_of(methods.begin(), methods.end(),
           [](const Outcome & o) {return o.state == State::Waiting;});
}

void Sighting::add(double time, const HandBox & box)
{
  if (!first || time < *first) {
    first = time;
    x = box.x;
    y = box.y;
  }
  last = last ? std::max(*last, time) : time;
  best = std::max(best, box.confidence);
}

bool Sighting::enough(const Config & config) const
{
  return first && best >= config.min_confidence &&
         *last - *first >= config.min_visible_s - 1e-9;
}

namespace
{
// One hand followed from image to image.
struct Track
{
  struct Sight {double time, x, y, confidence;};
  std::vector<Sight> sights;
  int missed{0};
};

// The image is 16:9; both directions count in fractions of its width.
double travel(double ax, double ay, double bx, double by)
{
  return std::hypot(ax - bx, (ay - by) * 9 / 16);
}

std::vector<Track> follow(
  const std::deque<CameraSample> & images, double from, double to, double min_confidence)
{
  constexpr double kMaxStep = 0.1;
  constexpr int kMaxMissed = 2;  // inside the shelf a real hand is hidden for longer
  std::vector<Track> open, closed;
  for (const auto & image : images) {
    if (image.time < from || image.time > to) {continue;}
    for (auto & track : open) {++track.missed;}
    for (const auto & box : image.hands) {
      if (box.confidence < min_confidence) {continue;}
      Track * best = nullptr;
      double best_step = kMaxStep;
      for (auto & track : open) {
        const auto & last = track.sights.back();
        const double step = travel(last.x, last.y, box.x, box.y);
        if (track.missed > 0 && step <= best_step) {best = &track; best_step = step;}
      }
      if (!best) {best = &open.emplace_back();}
      best->sights.push_back({image.time, box.x, box.y, box.confidence});
      best->missed = 0;
    }
    for (auto it = open.begin(); it != open.end(); ) {
      if (it->missed > kMaxMissed) {
        closed.push_back(std::move(*it));
        it = open.erase(it);
      } else {
        ++it;
      }
    }
  }
  // Tracks still open have missed <= kMaxMissed, closed ones more: the caller needs both.
  closed.insert(closed.end(), open.begin(), open.end());
  return closed;
}
}  // namespace

Sighting sights_in_zone(
  const std::deque<CameraSample> & images, const Zone & zone, double start,
  const std::optional<double> & end, const Config & config)
{
  Sighting out;
  const double lead = config.still_lead_s;
  const double window = std::max(config.match_window_s, lead + 0.2);
  const double last_time = end ? *end + window : std::numeric_limits<double>::infinity();
  for (const auto & track : follow(images, start - window, last_time, config.support_confidence)) {
    double moved = 0;
    for (const auto & a : track.sights) {
      for (const auto & b : track.sights) {moved = std::max(moved, travel(a.x, a.y, b.x, b.y));}
    }
    const bool before = lead > 0 && track.sights.front().time <= start - lead;
    // Unknown until the hand is lost or seen after the reach, so assume it stays for now.
    const bool lost = track.missed > 2;
    const bool stays = !lost && (!end || images.back().time < *end + lead ||
      track.sights.back().time >= *end + lead);
    const bool stayed = lost && end && track.sights.back().time >= *end + lead;
    const bool still = before && (stays || stayed) && moved < config.still_travel;
    for (const auto & s : track.sights) {
      if (s.time < start - config.match_window_s ||
        (end && s.time > *end + config.match_window_s) ||
        distance_to(zone, s.x, s.y) > config.zone_margin) {continue;}
      if (still) {out.still = true;} else {out.add(s.time, {s.x, s.y, s.confidence});}
    }
  }
  return out;
}

double first_seen(
  const std::deque<CameraSample> & images, double time, double x, double y, double earliest,
  double min_confidence)
{
  constexpr double kMaxStep = 0.2;  // a fast hand between two images
  constexpr int kMaxMissed = 2;
  const std::vector<HandBox> start{{x, y, 1.0}};
  const std::vector<HandBox> * later = &start;  // the image the hand was last found in
  int missed = 0;
  for (auto image = images.rbegin(); image != images.rend(); ++image) {
    if (image->time >= time) {
      if (image->time == time) {later = &image->hands;}
      continue;
    }
    if (image->time < earliest) {break;}
    const HandBox * best = nullptr;
    double best_step = kMaxStep;
    for (const auto & box : image->hands) {
      const double step = travel(box.x, box.y, x, y);
      if (box.confidence < min_confidence || step > best_step) {continue;}
      // It belongs to another hand if that one is nearer to it in the later image.
      const bool other = std::any_of(later->begin(), later->end(), [&](const HandBox & b) {
            return b.confidence >= min_confidence && (b.x != x || b.y != y) &&
                   travel(box.x, box.y, b.x, b.y) < step;
          });
      if (!other) {best = &box; best_step = step;}
    }
    if (best) {
      time = image->time;
      x = best->x;
      y = best->y;
      later = &image->hands;
      missed = 0;
    } else if (++missed > kMaxMissed) {
      break;
    }
  }
  return time;
}

FusionCore::FusionCore(Config config)
: config_(std::move(config))
{
  if (config_.rows < 1 || config_.cols < 1 ||
    config_.zones.size() != static_cast<size_t>(config_.rows * config_.cols))
  {
    throw std::invalid_argument("there must be rows x cols zones");
  }
  for (const auto & zone : config_.zones) {
    if (zone.size() < 3) {throw std::invalid_argument("a zone needs at least 3 corners");}
  }
  for (double v : {config_.match_window_s, config_.zone_margin, config_.reach_grace_s,
      config_.timeout_s})
  {
    if (!std::isfinite(v) || v <= 0) {throw std::invalid_argument("fusion limits must be positive");}
  }
  if (!std::isfinite(config_.still_lead_s) || config_.still_lead_s < 0 ||
    !std::isfinite(config_.still_travel) || config_.still_travel < 0)
  {
    throw std::invalid_argument("still_lead_s and still_travel must not be negative");
  }
  if (!std::isfinite(config_.min_visible_s) || config_.min_visible_s < 0 ||
    !(config_.support_confidence > 0 && config_.support_confidence <= config_.min_confidence))
  {
    throw std::invalid_argument(
            "min_visible_s must not be negative; support_confidence must be above 0 and at most min_confidence");
  }
}

std::string FusionCore::request(const Cell & target, double now)
{
  if (target.row < 1 || target.row > config_.rows || target.col < 1 || target.col > config_.cols) {
    return cell_name(target) + " is outside the shelf";
  }
  if (active()) {return "the previous request is still open";}
  if (last_curtain_ && (last_curtain_->present || last_curtain_->multiple_hands)) {
    return "remove all hands first";
  }
  Decision fresh;
  fresh.id = next_id_++;
  fresh.target = target;
  fresh.requested_at = now;
  decision_ = fresh;
  hits_.clear();
  images_.clear();
  started_ = multiple_ = image_during_hit_ = hand_during_hit_ = brief_ = still_ = false;
  wrong_.reset();
  left_at_.reset();
  return "";
}

void FusionCore::add_curtain(const CurtainSample & sample)
{
  last_curtain_ = sample;
  if (!active() || sample.time < decision_->requested_at) {return;}
  if (sample.multiple_hands) {
    started_ = multiple_ = true;
    left_at_.reset();
    return;
  }
  if (!sample.valid) {return;}  // unknown, so neither present nor gone
  if (!sample.present) {
    if (started_ && !left_at_) {left_at_ = sample.time;}
    return;
  }
  started_ = true;
  left_at_.reset();
  if (!sample.cell) {return;}
  if (!decision_->curtain_cell) {decision_->curtain_cell = sample.cell;}
  if (*sample.cell == decision_->target) {
    hits_.push_back(sample.time);
  } else if (!wrong_) {
    wrong_ = sample.cell;
  }
}

void FusionCore::add_camera(const CameraSample & sample)
{
  if (active() && sample.time >= decision_->requested_at) {images_.push_back(sample);}
}

bool FusionCore::update(double now)
{
  if (!active()) {return false;}
  const Decision before = *decision_;
  const Zone & zone = config_.zones[static_cast<size_t>(
        (before.target.row - 1) * config_.cols + before.target.col - 1)];

  bool camera_hand = false;
  for (const auto & image : images_) {
    // hits_ is in time order, so only the neighbours of the image time matter.
    const auto after = std::lower_bound(hits_.begin(), hits_.end(), image.time);
    const bool matched =
      (after != hits_.end() && *after - image.time <= config_.match_window_s) ||
      (after != hits_.begin() && image.time - *std::prev(after) <= config_.match_window_s);
    if (!matched) {continue;}
    image_during_hit_ = true;
    for (const auto & box : image.hands) {
      if (box.confidence < config_.min_confidence) {continue;}
      camera_hand = true;
      const double distance = distance_to(zone, box.x, box.y);
      if (!decision_->nearest || distance < decision_->nearest->distance) {
        decision_->nearest = Evidence{box, distance};
      }
    }
  }
  hand_during_hit_ |= camera_hand;
  Sighting in_zone;
  if (!hits_.empty()) {in_zone = sights_in_zone(images_, zone, hits_.front(), left_at_, config_);}
  const bool near_hand = in_zone.enough(config_);
  still_ = !near_hand && in_zone.still;
  brief_ = !near_hand && in_zone.best >= config_.min_confidence;

  const bool allowed = !multiple_ && !wrong_ && last_curtain_ && last_curtain_->valid;
  if (allowed && !hits_.empty()) {
    const std::array<bool, kMethods> met{true, camera_hand, near_hand};
    for (size_t i = 0; i < kMethods; ++i) {
      auto & outcome = decision_->methods[i];
      if (outcome.state == State::Waiting && met[i]) {
        outcome = {State::Confirmed, now - before.requested_at, ""};
      }
    }
  }
  if ((left_at_ && now - *left_at_ >= config_.reach_grace_s) || multiple_ || wrong_ ||
    now - before.requested_at >= config_.timeout_s)
  {
    withhold(now);
  }
  for (size_t i = 0; i < kMethods; ++i) {
    if (decision_->methods[i].state != before.methods[i].state) {return true;}
  }
  return false;
}

void FusionCore::withhold(double now)
{
  for (size_t i = 0; i < kMethods; ++i) {
    auto & outcome = decision_->methods[i];
    if (outcome.state == State::Waiting) {
      outcome = {State::Withheld, now - decision_->requested_at, reason_for(i)};
    }
  }
}

std::string FusionCore::reason_for(size_t method) const
{
  if (multiple_) {return "multiple hands";}
  if (wrong_) {return "wrong cell " + cell_name(*wrong_);}
  if (!last_curtain_ || !last_curtain_->valid) {return "light curtain unavailable";}
  if (hits_.empty()) {return started_ ? "cell not confirmed" : "no hand entered";}
  if (!image_during_hit_) {return "no camera result";}
  if (!hand_during_hit_) {return "camera saw no hand";}
  if (method == AndPosition && still_) {return "hand did not move with the reach";}
  if (method == AndPosition && brief_) {return "hand seen too briefly";}
  return method == AndPosition ? "hand is outside the cell zone" : "not confirmed";
}

void ReachMonitor::observe(
  uint32_t id, const std::optional<Cell> & cell, bool final, double time)
{
  if (std::find(answered_.begin(), answered_.end(), id) != answered_.end()) {return;}
  auto it = std::find_if(open_.begin(), open_.end(), [id](const Reach & r) {return r.id == id;});
  if (it == open_.end()) {
    Reach fresh;
    fresh.id = id;
    fresh.start = time;
    fresh.after = last_end_;
    it = open_.insert(open_.end(), fresh);
  }
  it->cell = cell;
  if (final && !it->end) {it->end = last_end_ = time;}
}

ReachCheck ReachMonitor::check(const Reach & reach) const
{
  ReachCheck out;
  out.id = reach.id;
  out.cell = *reach.cell;
  const Zone & zone = config_.zones[static_cast<size_t>(
        (out.cell.row - 1) * config_.cols + out.cell.col - 1)];
  bool image_seen = false;
  const Sighting in_zone = sights_in_zone(images_, zone, reach.start, reach.end, config_);
  for (const auto & image : images_) {
    if (image.time < reach.start - config_.match_window_s ||
      (reach.end && image.time > *reach.end + config_.match_window_s)) {continue;}
    image_seen = true;
    for (const auto & box : image.hands) {
      if (box.confidence < config_.min_confidence) {continue;}
      out.hand_seen = true;
      const double distance = distance_to(zone, box.x, box.y);
      if (!out.nearest || distance < out.nearest->distance) {out.nearest = Evidence{box, distance};}
    }
  }
  out.confirmed = in_zone.enough(config_);
  if (out.confirmed) {
    out.started_at = reach.start;
    out.hand_seen_at = first_seen(
      images_, *in_zone.first, in_zone.x, in_zone.y, reach.after, config_.support_confidence);
  }
  if (!out.confirmed) {
    out.reason = !image_seen ? "no camera result" : !out.hand_seen ? "camera saw no hand" :
      in_zone.still ? "hand did not move with the reach" :
      in_zone.best >= config_.min_confidence ? "hand seen too briefly" :
      "hand is outside the cell zone";
  }
  return out;
}

std::vector<ReachCheck> ReachMonitor::update(double now)
{
  std::vector<ReachCheck> out;
  for (auto it = open_.begin(); it != open_.end(); ) {
    const bool usable = it->cell && it->cell->row >= 1 && it->cell->row <= config_.rows &&
      it->cell->col >= 1 && it->cell->col <= config_.cols;
    const bool late = it->end && now - *it->end >= config_.reach_grace_s;
    std::optional<ReachCheck> answer;
    if (usable) {answer = check(*it);}
    if ((answer && answer->confirmed) || late) {
      if (answer) {out.push_back(*answer);}
      answered_.push_back(it->id);
      if (answered_.size() > 100) {answered_.pop_front();}
      it = open_.erase(it);
    } else {
      ++it;
    }
  }
  const double keep = (open_.empty() ? now : open_.front().start) - 5.0;
  while (!images_.empty() && images_.front().time < keep) {images_.pop_front();}
  return out;
}
}  // namespace pick_fusion
