// Shelf cell mapping for two crossed light curtains, one hand at a time. No ROS.
//
// GL-R (X) beams give the row, GL-V (Y) beams give the column. More than one beam
// group on either axis breaks the one-hand rule and is an error until both clear.
// The two axes report with different delays, learned from each confirmed entry.
// NON-SAFETY monitoring only.
#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace light_curtain
{
struct Cell
{
  int row{0};  // 1 = top, 0 = outside the shelf
  int col{0};  // 1 = left, 0 = outside the shelf
  bool operator==(const Cell & o) const {return row == o.row && col == o.col;}
  bool operator!=(const Cell & o) const {return !(*this == o);}
  bool operator<(const Cell & o) const {return row != o.row ? row < o.row : col < o.col;}
};

// Contiguous blocked beams in display order (0 = top / left).
struct Blob
{
  int first{0};
  int last{0};
  double appeared{0.0};
  uint64_t id{0};  // 0 = not identified yet
  double center() const {return (first + last) / 2.0;}
};

// Gaps of up to max_gap clear beams stay in one group.
std::vector<Blob> find_blobs(const std::vector<bool> & blocked, int max_gap = 1, int min_beams = 1);

// Keeps the identity and first appearance of beam groups on one axis.
class AxisTracker
{
public:
  void update(std::vector<Blob> found, double stamp);
  void clear() {blobs_.clear();}
  const std::vector<Blob> & blobs() const {return blobs_;}

private:
  static constexpr double kMatchDistance = 3.0;
  std::vector<Blob> blobs_;
  uint64_t next_id_{1};
};

// One reach into the shelf. Several options mean the beams fit more than one cell.
struct Visit
{
  uint32_t id{0};
  std::vector<Cell> options;
  bool final{true};
  std::string note;
  std::string error;
  bool operator==(const Visit & o) const
  {
    return id == o.id && options == o.options && final == o.final && note == o.note &&
           error == o.error;
  }
};

struct HandPosition
{
  uint8_t id{0};
  Cell cell;
  std::optional<Blob> x, y;
};

struct MapResult
{
  std::vector<HandPosition> hands;
  std::vector<HandPosition> candidates;
  std::vector<Visit> visits;  // new visits in this call
  std::string detail;
  bool multiple_hands{false};
};

struct MapperConfig
{
  int rows{5}, cols{4}, x_beams{52}, y_beams{40};
  std::vector<double> x_edges, y_edges;  // empty = equal split
  double pair_window_s{0.25};
  double min_separation_s{0.06};
  double initial_delay_s{0.0};  // GL-V minus GL-R
  int max_gap{1}, min_beams{1}, min_overlap_beams{2};
  // Separate groups count as two hands only after lasting this long.
  double multiple_hands_s{0.0};
};

class ShelfMapper
{
public:
  explicit ShelfMapper(MapperConfig config);

  void update_x(const std::vector<bool> & blocked, double stamp);
  void update_y(const std::vector<bool> & blocked, double stamp);
  void clear_x() {x_.clear(); split_x_.reset();}
  void clear_y() {y_.clear(); split_y_.reset();}
  MapResult resolve(double now);
  // Reports the one-hand error without needing both curtains to be healthy.
  std::optional<MapResult> check_multiple_hands(bool clear_allowed = true);
  void reset();

  bool blocked() const
  {
    return !x_.blobs().empty() || !y_.blobs().empty() || split_x_ || split_y_;
  }
  bool multiple_hands() const {return multiple_hands_;}
  double y_minus_x_delay() const;
  std::vector<Cell> options_of(const Blob & x, const Blob & y) const;
  int row_of(const Blob & blob) const;
  int col_of(const Blob & blob) const;
  const MapperConfig & config() const {return config_;}

private:
  struct Pair {uint64_t x, y; uint8_t hand; uint32_t visit;};
  void update(
    AxisTracker & axis, std::optional<double> & split, const std::vector<bool> & blocked,
    double stamp);
  double jitter() const;
  double separation() const;
  double wait_x() const;
  double wait_y() const;
  void learn(const Blob & x, const Blob & y);
  uint32_t new_visit();
  void add(const Blob & x, const Blob & y, bool learn_delay, MapResult & result);
  HandPosition position(uint8_t id, const std::optional<Blob> & x, const std::optional<Blob> & y) const;

  static constexpr double kLearnLimit = 0.5;  // larger gaps are separate events
  MapperConfig config_;
  AxisTracker x_, y_;
  std::optional<double> split_x_, split_y_;  // since when an axis shows separate groups
  std::optional<Pair> pair_;
  std::optional<std::pair<Blob, Blob>> pending_;
  // Time a group was left alone when its partner on the other axis vanished.
  std::optional<double> freed_x_, freed_y_;
  uint64_t freed_x_id_{0}, freed_y_id_{0};
  std::deque<double> delays_;
  bool multiple_hands_{false};
  uint8_t next_hand_{1};
  uint32_t next_visit_{1};
};
}  // namespace light_curtain
