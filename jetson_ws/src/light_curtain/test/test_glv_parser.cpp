#include <gtest/gtest.h>

#include "light_curtain/glv_parser.hpp"

using light_curtain::parse_beam_line;
using light_curtain::parse_timing;

static std::string view(std::initializer_list<int> blocked)
{
  std::string out(40, '.');
  for (int i : blocked) {out[static_cast<size_t>(i)] = '#';}
  return out;
}

TEST(GlvParser, ReadsBeamsAndOutput)
{
  const auto clear = parse_beam_line("[BEAM] 01 |" + view({}) + "| 40  blocked  0  OSSD ON \r");
  ASSERT_TRUE(clear);
  EXPECT_EQ(clear->blocked, std::vector<bool>(40));
  EXPECT_TRUE(clear->ossd);
  const auto line = parse_beam_line(
    "[BEAM] 01 |" + view({11, 22}) + "| 40  blocked  2  beams 12-23  OSSD OFF");
  ASSERT_TRUE(line);
  EXPECT_TRUE(line->blocked[11]);
  EXPECT_TRUE(line->blocked[22]);
  EXPECT_FALSE(line->blocked[12]);
  EXPECT_FALSE(line->ossd);
}

TEST(GlvParser, RestoresFlippedView)
{
  const auto line = parse_beam_line(
    "[BEAM] 40 |" + view({0}) + "| 01  blocked  1  beams 40-40  OSSD OFF");
  ASSERT_TRUE(line);
  EXPECT_TRUE(line->blocked[39]);
  EXPECT_FALSE(line->blocked[0]);
}

TEST(GlvParser, IgnoresOtherAndPartialLines)
{
  EXPECT_FALSE(parse_beam_line("[OP] STOP at STARTUP: no answer (-1)"));
  EXPECT_FALSE(parse_beam_line("garbage [BEAM] 01 |.."));
  EXPECT_FALSE(parse_beam_line("[BEAM] 01 |....| 40"));
  EXPECT_FALSE(parse_beam_line(""));
  // A line cut off by a reconnect must not hide the complete one after it.
  EXPECT_TRUE(parse_beam_line("[BEAM] 01 |..[BEAM] 01 |" + view({}) + "| 40  OSSD ON"));
}

TEST(GlvParser, ReadsTiming)
{
  const auto timing = parse_timing("OSSD OFF  rt_us=20000 age_us=300");
  ASSERT_TRUE(timing);
  EXPECT_DOUBLE_EQ(timing->period_ms, 20.0);
  EXPECT_DOUBLE_EQ(timing->age_ms, 0.3);
  EXPECT_FALSE(parse_timing("OSSD OFF"));
  EXPECT_FALSE(parse_timing("rt_us= age_us=300"));
}
