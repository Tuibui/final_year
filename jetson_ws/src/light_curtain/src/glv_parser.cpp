#include "light_curtain/glv_parser.hpp"

#include <algorithm>
#include <cctype>

namespace light_curtain
{
namespace
{
// Reads up to 9 digits at pos and moves pos past them.
std::optional<int> number(const std::string & text, size_t & pos)
{
  const size_t start = pos;
  int value = 0;
  while (pos < text.size() && pos - start < 9 && std::isdigit(static_cast<unsigned char>(text[pos]))) {
    value = value * 10 + (text[pos++] - '0');
  }
  return pos == start ? std::nullopt : std::optional<int>(value);
}

bool literal(const std::string & text, size_t & pos, const std::string & expected)
{
  if (text.compare(pos, expected.size(), expected) != 0) {return false;}
  pos += expected.size();
  return true;
}
}  // namespace

std::optional<GlvLine> parse_beam_line(const std::string & line)
{
  static const std::string tag = "[BEAM] ";
  for (size_t at = line.find(tag); at != std::string::npos; at = line.find(tag, at + 1)) {
    size_t pos = at + tag.size();
    const auto first = number(line, pos);
    if (!first || !literal(line, pos, " |")) {continue;}
    GlvLine out;
    while (pos < line.size() && (line[pos] == '#' || line[pos] == '.')) {
      out.blocked.push_back(line[pos++] == '#');
    }
    if (out.blocked.empty() || !literal(line, pos, "| ") || !number(line, pos)) {continue;}
    const size_t on = line.rfind("OSSD ON"), off = line.rfind("OSSD OFF");
    const auto usable = [pos](size_t p) {return p != std::string::npos && p >= pos;};
    if (!usable(on) && !usable(off)) {continue;}
    out.ossd = usable(on) && (!usable(off) || on > off);
    if (*first != 1) {std::reverse(out.blocked.begin(), out.blocked.end());}
    return out;
  }
  return std::nullopt;
}

std::optional<GlvTiming> parse_timing(const std::string & line)
{
  size_t pos = line.find("rt_us=");
  if (pos == std::string::npos) {return std::nullopt;}
  pos += 6;
  const auto period = number(line, pos);
  if (!period || !literal(line, pos, " age_us=")) {return std::nullopt;}
  const auto age = number(line, pos);
  if (!age) {return std::nullopt;}
  return GlvTiming{*period / 1000.0, *age / 1000.0};
}
}  // namespace light_curtain
