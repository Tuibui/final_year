#include "light_curtain/shelf_core.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace light_curtain
{
namespace
{
constexpr char kMultipleHands[] = "ERROR: multiple hands detected; remove all hands";

double median(std::vector<double> values)
{
  std::sort(values.begin(), values.end());
  const size_t n = values.size();
  return n % 2 ? values[n / 2] : (values[n / 2 - 1] + values[n / 2]) / 2.0;
}

std::vector<double> equal_split(int beams, int cells)
{
  std::vector<double> edges;
  for (int i = 0; i <= cells; ++i) {edges.push_back(static_cast<double>(beams) * i / cells);}
  return edges;
}

int index_of(const std::vector<double> & edges, double position)
{
  for (size_t i = 0; i + 1 < edges.size(); ++i) {
    if (edges[i] <= position && position < edges[i + 1]) {return static_cast<int>(i) + 1;}
  }
  return 0;
}

// Every cell covered by at least min_overlap beams, plus the one holding the centre.
std::set<int> spans(const std::vector<double> & edges, const Blob & blob, int min_overlap)
{
  const double need = std::min(min_overlap, blob.last - blob.first + 1);
  std::set<int> out{index_of(edges, blob.center() + 0.5)};
  for (size_t i = 0; i + 1 < edges.size(); ++i) {
    const double overlap = std::min<double>(blob.last + 1, edges[i + 1]) -
      std::max<double>(blob.first, edges[i]);
    if (overlap >= need - 1e-9) {out.insert(static_cast<int>(i) + 1);}
  }
  return out;
}
}  // namespace

std::vector<Blob> find_blobs(const std::vector<bool> & blocked, int max_gap, int min_beams)
{
  std::vector<Blob> blobs;
  int start = -1, last = -1;
  const auto close = [&] {
      if (start >= 0 && last - start + 1 >= min_beams) {
        Blob blob;
        blob.first = start;
        blob.last = last;
        blobs.push_back(blob);
      }
    };
  for (int i = 0; i < static_cast<int>(blocked.size()); ++i) {
    if (!blocked[i]) {continue;}
    if (start < 0 || i - last - 1 > max_gap) {
      close();
      start = i;
    }
    last = i;
  }
  close();
  return blobs;
}

void AxisTracker::update(std::vector<Blob> found, double stamp)
{
  // Best overlap first, then nearest centre.
  std::vector<std::tuple<int, double, size_t, size_t>> matches;
  for (size_t i = 0; i < found.size(); ++i) {
    for (size_t j = 0; j < blobs_.size(); ++j) {
      const int overlap = std::min(found[i].last, blobs_[j].last) -
        std::max(found[i].first, blobs_[j].first) + 1;
      const double distance = std::abs(blobs_[j].center() - found[i].center());
      if (overlap >= 0 || distance <= kMatchDistance) {
        matches.emplace_back(-overlap, distance, i, j);
      }
    }
  }
  std::sort(matches.begin(), matches.end());
  std::set<size_t> used;
  for (const auto & match : matches) {
    const size_t i = std::get<2>(match), j = std::get<3>(match);
    if (found[i].id == 0 && used.insert(j).second) {
      found[i].id = blobs_[j].id;
      found[i].appeared = blobs_[j].appeared;
    }
  }
  for (auto & blob : found) {
    if (blob.id == 0) {
      blob.id = next_id_++;
      blob.appeared = stamp;
    }
  }
  blobs_ = std::move(found);
}

ShelfMapper::ShelfMapper(MapperConfig config)
: config_(std::move(config))
{
  if (config_.rows < 1 || config_.cols < 1 || config_.x_beams < 1 || config_.y_beams < 1) {
    throw std::invalid_argument("rows, cols and beam counts must be positive");
  }
  if (config_.x_edges.empty()) {config_.x_edges = equal_split(config_.x_beams, config_.rows);}
  if (config_.y_edges.empty()) {config_.y_edges = equal_split(config_.y_beams, config_.cols);}
  if (config_.x_edges.size() != static_cast<size_t>(config_.rows) + 1 ||
    config_.y_edges.size() != static_cast<size_t>(config_.cols) + 1)
  {
    throw std::invalid_argument("edges need rows + 1 / cols + 1 values");
  }
}

int ShelfMapper::row_of(const Blob & blob) const
{
  return index_of(config_.x_edges, blob.center() + 0.5);
}

int ShelfMapper::col_of(const Blob & blob) const
{
  return index_of(config_.y_edges, blob.center() + 0.5);
}

std::vector<Cell> ShelfMapper::options_of(const Blob & x, const Blob & y) const
{
  std::vector<Cell> cells;
  for (int row : spans(config_.x_edges, x, config_.min_overlap_beams)) {
    for (int col : spans(config_.y_edges, y, config_.min_overlap_beams)) {
      cells.push_back({row, col});
    }
  }
  return cells;
}

double ShelfMapper::y_minus_x_delay() const
{
  return delays_.empty() ? config_.initial_delay_s :
         median({delays_.begin(), delays_.end()});
}

// Median absolute deviation of the learned delay, 0 until there are 5 samples.
double ShelfMapper::jitter() const
{
  if (delays_.size() < 5) {return 0.0;}
  const double middle = median({delays_.begin(), delays_.end()});
  std::vector<double> spread;
  for (double d : delays_) {spread.push_back(std::abs(d - middle));}
  return median(spread);
}

double ShelfMapper::separation() const
{
  return std::max(config_.min_separation_s, 3.0 * jitter());
}

double ShelfMapper::wait_x() const
{
  return config_.pair_window_s + std::max(0.0, y_minus_x_delay()) + 3.0 * jitter();
}

double ShelfMapper::wait_y() const
{
  return config_.pair_window_s + std::max(0.0, -y_minus_x_delay()) + 3.0 * jitter();
}

void ShelfMapper::learn(const Blob & x, const Blob & y)
{
  const double delay = y.appeared - x.appeared;
  if (std::abs(delay) > kLearnLimit) {return;}
  delays_.push_back(delay);
  if (delays_.size() > 25) {delays_.pop_front();}
}

// Spread fingers can split one hand for a moment. Until the split has lasted
// multiple_hands_s, the axis keeps its previous state.
void ShelfMapper::update(
  AxisTracker & axis, std::optional<double> & split, const std::vector<bool> & blocked,
  double stamp)
{
  auto found = find_blobs(blocked, config_.max_gap, config_.min_beams);
  if (found.size() < 2) {
    split.reset();
  } else {
    if (!split) {split = stamp;}
    if (!multiple_hands_ && stamp - *split < config_.multiple_hands_s) {return;}
  }
  axis.update(std::move(found), stamp);
}

void ShelfMapper::update_x(const std::vector<bool> & blocked, double stamp)
{
  update(x_, split_x_, blocked, stamp);
}

void ShelfMapper::update_y(const std::vector<bool> & blocked, double stamp)
{
  update(y_, split_y_, blocked, stamp);
}

// Keeps the learned delay and a latched one-hand error.
void ShelfMapper::reset()
{
  clear_x();
  clear_y();
  pair_.reset();
  pending_.reset();
  freed_x_.reset();
  freed_y_.reset();
}

uint32_t ShelfMapper::new_visit()
{
  const uint32_t id = next_visit_;
  next_visit_ = next_visit_ % 1000000 + 1;
  return id;
}

HandPosition ShelfMapper::position(
  uint8_t id, const std::optional<Blob> & x, const std::optional<Blob> & y) const
{
  return {id, {x ? row_of(*x) : 0, y ? col_of(*y) : 0}, x, y};
}

std::optional<MapResult> ShelfMapper::check_multiple_hands(bool clear_allowed)
{
  MapResult result;
  if (x_.blobs().size() > 1 || y_.blobs().size() > 1) {
    result.multiple_hands = true;
    result.detail = kMultipleHands;
    if (!multiple_hands_) {
      Visit visit;
      visit.id = pair_ ? pair_->visit : new_visit();
      visit.error = "multiple hands detected";
      result.visits.push_back(visit);
      pair_.reset();
      pending_.reset();
      freed_x_.reset();
      freed_y_.reset();
      multiple_hands_ = true;
    }
    return result;
  }
  if (!multiple_hands_) {return std::nullopt;}
  if (!clear_allowed || blocked()) {
    result.multiple_hands = true;
    result.detail = kMultipleHands;
    return result;
  }
  multiple_hands_ = false;
  result.detail = "0 hand(s)";
  return result;
}

void ShelfMapper::add(const Blob & x, const Blob & y, bool learn_delay, MapResult & result)
{
  if (learn_delay) {learn(x, y);}
  Visit visit;
  visit.id = new_visit();
  visit.options = options_of(x, y);
  if (visit.options.size() > 1) {visit.note = "group covers more than one cell";}
  result.visits.push_back(visit);
  pair_ = Pair{x.id, y.id, next_hand_, visit.id};
  freed_x_.reset();
  freed_y_.reset();
  next_hand_ = static_cast<uint8_t>(next_hand_ % 255 + 1);
}

MapResult ShelfMapper::resolve(double now)
{
  if (auto error = check_multiple_hands()) {return *error;}
  // At most one group per axis from here on.
  std::optional<Blob> x, y;
  if (!x_.blobs().empty()) {x = x_.blobs().front();}
  if (!y_.blobs().empty()) {y = y_.blobs().front();}
  const auto free_x = [&](double time) {freed_x_ = time; freed_x_id_ = x->id;};
  const auto free_y = [&](double time) {freed_y_ = time; freed_y_id_ = y->id;};

  // The group left behind is usually the same hand leaving on the slower curtain,
  // so it must not be paired again at once.
  if (pair_ && !(x && x->id == pair_->x && y && y->id == pair_->y)) {
    if (x && x->id == pair_->x) {free_x(now);}
    if (y && y->id == pair_->y) {free_y(now);}
    pair_.reset();
  }
  if (freed_x_ && !(x && x->id == freed_x_id_)) {freed_x_.reset();}
  if (freed_y_ && !(y && y->id == freed_y_id_)) {freed_y_.reset();}

  MapResult result;

  // A match is provisional for a moment, because a second hand may still appear.
  // A short reach is recorded even if it ends before that.
  if (pending_) {
    const auto [px, py] = *pending_;
    const bool same_x = x && x->id == px.id, same_y = y && y->id == py.id;
    const bool new_x = x && !same_x, new_y = y && !same_y;
    const double age = now - std::max(px.appeared, py.appeared);
    if ((new_x || new_y) && (age < separation() ||
      (new_x && x->appeared - px.appeared < separation()) ||
      (new_y && y->appeared - py.appeared < separation())))
    {
      pending_.reset();
    } else if (!same_x || !same_y) {
      Visit visit;
      visit.id = new_visit();
      visit.options = options_of(px, py);
      result.visits.push_back(visit);
      learn(px, py);
      if (same_x) {free_x(now);}
      if (same_y) {free_y(now);}
      pending_.reset();
    } else if (age >= separation()) {
      add(*x, *y, true, result);
      pending_.reset();
    }
  }

  if (!pair_ && x && y) {
    const bool orphan = freed_x_ || freed_y_;
    const bool alone = !orphan && std::abs(y->appeared - x->appeared) <= kLearnLimit;
    // A hand that moved to a new row or column left its partner alone in one event.
    const bool moved = orphan && std::abs(
      freed_x_.value_or(x->appeared) - freed_y_.value_or(y->appeared)) <= config_.pair_window_s;
    const bool together = std::abs(x->appeared - (y->appeared - y_minus_x_delay())) <=
      config_.pair_window_s + 3.0 * jitter();
    const bool settled =
      now - std::max(x->appeared, freed_x_.value_or(x->appeared)) >= wait_x() &&
      now - std::max(y->appeared, freed_y_.value_or(y->appeared)) >= wait_y();
    if (together || alone || moved) {
      if (!orphan && now - std::max(x->appeared, y->appeared) < separation()) {
        pending_ = std::make_pair(*x, *y);
        result.detail = "waiting for possible second hand";
        result.candidates.push_back(position(0, x, y));
      } else {
        pending_.reset();
        add(*x, *y, alone, result);
      }
    } else if (settled) {
      add(*x, *y, false, result);
    } else {
      result.detail = "waiting for the other curtain";
      result.candidates.push_back(position(0, x, y));
    }
  } else if (!pair_ && ((x && !freed_x_) || (y && !freed_y_))) {
    // A group whose partner just vanished is a hand leaving, not a candidate.
    result.detail = "waiting for the other curtain";
    result.candidates.push_back(position(0, x, y));
  }

  if (pair_) {result.hands.push_back(position(pair_->hand, x, y));}
  if (result.detail.empty()) {
    result.detail = std::to_string(result.hands.size()) + " hand(s)";
  }
  return result;
}
}  // namespace light_curtain
