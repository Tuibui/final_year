// Delay between the two curtains for the same hand. No ROS. NON-SAFETY.
#pragma once

#include <algorithm>
#include <array>
#include <deque>
#include <optional>
#include <vector>

namespace light_curtain
{
struct Stats {size_t count{0}; double median{0}, p95{0}, min{0}, max{0}, last{0};};

class Series
{
public:
  explicit Series(size_t limit = 500) : limit_(limit) {}
  void add(double value)
  {
    values_.push_back(value);
    if (values_.size() > limit_) {values_.pop_front();}
  }
  Stats stats() const
  {
    if (values_.empty()) {return {};}
    std::vector<double> v(values_.begin(), values_.end());
    std::sort(v.begin(), v.end());
    const auto at = [&v](double q) {
        const double pos = static_cast<double>(v.size() - 1) * q;
        const auto low = static_cast<size_t>(pos);
        const size_t high = std::min(low + 1, v.size() - 1);
        return v[low] + (v[high] - v[low]) * (pos - static_cast<double>(low));
      };
    return {v.size(), at(0.5), at(0.95), v.front(), v.back(), values_.back()};
  }

private:
  size_t limit_;
  std::deque<double> values_;
};

struct LatencyEvent
{
  bool entry;
  double x_time, y_time;
  double delta_ms() const {return (y_time - x_time) * 1000.0;}
};

// Pairs the first hand in, and the last hand out, seen by both curtains.
class LatencyMeter
{
public:
  static constexpr int X = 0, Y = 1;
  explicit LatencyMeter(double window_s = 0.5) : window_(window_s) {}

  std::optional<LatencyEvent> update(int axis, bool blocked, double stamp)
  {
    const auto before = blocked_[axis];
    blocked_[axis] = blocked;
    if (!before || *before == blocked) {return std::nullopt;}
    auto & partner = pending_[1 - axis][blocked];
    if (!partner || stamp - *partner > window_) {
      partner.reset();
      pending_[axis][blocked] = stamp;
      return std::nullopt;
    }
    const LatencyEvent event = axis == X ?
      LatencyEvent{blocked, stamp, *partner} : LatencyEvent{blocked, *partner, stamp};
    partner.reset();
    (blocked ? entry : exit).add(event.delta_ms());
    return event;
  }

  struct Timing {Series period, read, transport;};
  void add_timing(int axis, double period, double read, double transport)
  {
    if (period > 0) {timing[axis].period.add(period);}
    timing[axis].read.add(read);
    timing[axis].transport.add(transport);
  }
  // Half a period of waiting on average, then the read and the transfer.
  double pipeline_ms(int axis) const
  {
    const auto & t = timing[axis];
    return t.period.stats().median / 2 + t.read.stats().median + t.transport.stats().median;
  }

  Series entry, exit;
  std::array<Timing, 2> timing;

private:
  double window_;
  std::array<std::optional<bool>, 2> blocked_;
  std::array<std::array<std::optional<double>, 2>, 2> pending_;  // [axis][entry]
};
}  // namespace light_curtain
