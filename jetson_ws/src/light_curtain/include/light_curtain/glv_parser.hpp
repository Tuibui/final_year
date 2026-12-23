// Text lines of the GL-V ESP8266 IO-Link master. No ROS.
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace light_curtain
{
struct GlvLine
{
  std::vector<bool> blocked;  // beam 1 (cable end) first
  bool ossd{false};
};

struct GlvTiming
{
  double period_ms{0.0};
  double age_ms{0.0};
};

// "[BEAM] 01 |....##..| 40  blocked  2  beams 5-6  OSSD OFF". A flipped line starts
// with the last beam and is restored here. Other lines return nullopt.
std::optional<GlvLine> parse_beam_line(const std::string & line);
// "rt_us=20000 age_us=300", sent by firmware with latency fields.
std::optional<GlvTiming> parse_timing(const std::string & line);
}  // namespace light_curtain
