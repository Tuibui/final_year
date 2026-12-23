#include <gtest/gtest.h>

#include "light_curtain/shelf_core.hpp"

using namespace light_curtain;
using Spans = std::vector<std::pair<int, int>>;

static std::vector<bool> beams(int count, const Spans & spans)
{
  std::vector<bool> out(static_cast<size_t>(count));
  for (const auto & [a, b] : spans) {
    for (int i = a; i <= b; ++i) {out[static_cast<size_t>(i)] = true;}
  }
  return out;
}

class Mapper : public ::testing::Test
{
protected:
  Mapper()
  : m([] {
        MapperConfig c;
        c.min_separation_s = 0.15;
        c.initial_delay_s = 0.057;
        return c;
      }()) {}
  void x(double t, const Spans & s) {m.update_x(beams(52, s), t);}
  void y(double t, const Spans & s) {m.update_y(beams(40, s), t);}
  MapResult at(double t)
  {
    auto r = m.resolve(t);
    visits.insert(visits.end(), r.visits.begin(), r.visits.end());
    return r;
  }
  ShelfMapper m;
  std::vector<Visit> visits;
};

TEST(Blobs, SmallGapsStayTogether)
{
  const auto blobs = find_blobs(beams(20, {{2, 3}, {5, 6}, {12, 12}}), 1);
  ASSERT_EQ(blobs.size(), 2U);
  EXPECT_EQ(blobs[0].first, 2);
  EXPECT_EQ(blobs[0].last, 6);
  EXPECT_EQ(blobs[1].first, 12);
  EXPECT_TRUE(find_blobs(beams(20, {{4, 4}}), 1, 2).empty());
}

TEST(Blobs, NewNeighbourDoesNotStealIdentity)
{
  AxisTracker tracker;
  tracker.update({{10, 10}}, 0.0);
  const auto id = tracker.blobs()[0].id;
  tracker.update({{7, 7}, {10, 10}}, 0.1);
  EXPECT_EQ(tracker.blobs()[1].id, id);
  EXPECT_DOUBLE_EQ(tracker.blobs()[1].appeared, 0.0);
  EXPECT_DOUBLE_EQ(tracker.blobs()[0].appeared, 0.1);
}

TEST_F(Mapper, EqualSplitCell)
{
  x(0.0, {{12, 14}});
  y(0.0, {{21, 23}});
  EXPECT_TRUE(at(0.0).hands.empty());
  const auto r = at(0.16);
  ASSERT_EQ(r.hands.size(), 1U);
  EXPECT_EQ(r.hands[0].cell, (Cell{2, 3}));
}

TEST_F(Mapper, LateColumnWaitsThenLearnsDelay)
{
  y(0.0, {});
  x(0.0, {{2, 4}});
  auto r = at(0.02);
  ASSERT_EQ(r.candidates.size(), 1U);
  EXPECT_EQ(r.candidates[0].cell, (Cell{1, 0}));
  y(0.105, {{32, 34}});
  at(0.105);
  r = at(0.26);
  ASSERT_EQ(r.hands.size(), 1U);
  EXPECT_EQ(r.hands[0].cell, (Cell{1, 4}));
  EXPECT_NEAR(m.y_minus_x_delay(), 0.105, 1e-9);
}

TEST_F(Mapper, HandLeavingShowsNoGhost)
{
  x(0.0, {{2, 4}});
  y(0.0, {{2, 4}});
  at(0.0);
  at(0.2);
  x(1.0, {});
  for (double t : {1.0, 1.1, 1.3, 1.6}) {
    const auto r = at(t);
    EXPECT_TRUE(r.hands.empty());
    EXPECT_TRUE(r.candidates.empty());
  }
  EXPECT_EQ(visits.size(), 1U);
}

TEST_F(Mapper, HandMovesToAnotherColumn)
{
  x(0.0, {{23, 25}});
  y(0.0, {{2, 4}});
  at(0.0);
  at(0.2);
  y(1.0, {{22, 24}});
  const auto r = at(1.0);
  ASSERT_EQ(r.hands.size(), 1U);
  EXPECT_EQ(r.hands[0].cell, (Cell{3, 3}));
}

TEST_F(Mapper, QuickReachIsRecordedOnce)
{
  x(0.0, {{2, 4}});
  at(0.0);
  y(0.05, {{34, 36}});
  at(0.05);
  x(0.10, {});
  EXPECT_TRUE(at(0.10).hands.empty());
  y(0.46, {});
  at(0.46);
  ASSERT_EQ(visits.size(), 1U);
  EXPECT_EQ(visits[0].options, (std::vector<Cell>{{1, 4}}));
}

TEST_F(Mapper, BoundaryKeepsBothCells)
{
  x(0.0, {{2, 4}});
  y(0.0, {{8, 11}});
  at(0.0);
  at(0.2);
  ASSERT_EQ(visits.size(), 1U);
  EXPECT_EQ(visits[0].options, (std::vector<Cell>{{1, 1}, {1, 2}}));
}

TEST_F(Mapper, SecondGroupIsAnErrorUntilBothAxesClear)
{
  x(0.0, {{2, 4}, {45, 47}});
  y(0.0, {{2, 4}});
  EXPECT_TRUE(at(0.0).multiple_hands);
  x(0.3, {{45, 47}});
  EXPECT_TRUE(at(0.3).multiple_hands);
  x(0.6, {});
  EXPECT_TRUE(at(0.6).multiple_hands);
  y(0.9, {});
  EXPECT_FALSE(at(0.9).multiple_hands);
  x(1.2, {{45, 47}});
  y(1.2, {{34, 36}});
  at(1.2);
  const auto r = at(1.36);
  ASSERT_EQ(r.hands.size(), 1U);
  EXPECT_EQ(r.hands[0].cell, (Cell{5, 4}));
}

TEST_F(Mapper, ResetKeepsLatchedError)
{
  x(0.0, {{2, 4}, {45, 47}});
  at(0.0);
  m.reset();
  x(1.0, {{45, 47}});
  y(1.0, {{34, 36}});
  EXPECT_TRUE(at(1.0).multiple_hands);
}

class Tolerant : public Mapper
{
protected:
  Tolerant()
  {
    MapperConfig c;
    c.min_separation_s = 0.15;
    c.max_gap = 4;
    c.multiple_hands_s = 0.3;
    m = ShelfMapper(c);
  }
};

TEST_F(Tolerant, SpreadFingersAreOneHand)
{
  x(0.0, {{2, 4}});
  y(0.0, {{1, 1}, {6, 7}});  // four clear beams between the fingers
  EXPECT_FALSE(at(0.0).multiple_hands);
  y(0.5, {{1, 1}, {6, 7}});
  const auto r = at(0.5);
  EXPECT_FALSE(r.multiple_hands);
  ASSERT_EQ(r.hands.size(), 1U);
  EXPECT_EQ(r.hands[0].cell, (Cell{1, 1}));
}

TEST_F(Tolerant, BriefWideSplitIsIgnored)
{
  x(0.0, {{2, 4}});
  y(0.0, {{1, 2}, {9, 9}});  // split from the first sample
  EXPECT_TRUE(m.blocked());
  EXPECT_FALSE(at(0.0).multiple_hands);
  y(0.2, {{1, 3}});
  at(0.2);
  EXPECT_FALSE(at(0.5).multiple_hands);
  ASSERT_EQ(visits.size(), 1U);
  EXPECT_TRUE(visits[0].error.empty());
}

TEST_F(Tolerant, TwoHandsAreStillAnErrorUntilRemoved)
{
  x(0.0, {{2, 4}});
  for (double t : {0.0, 0.1, 0.2}) {
    y(t, {{2, 4}, {22, 24}});
    EXPECT_FALSE(at(t).multiple_hands);
  }
  y(0.35, {{2, 4}, {22, 24}});
  EXPECT_TRUE(at(0.35).multiple_hands);
  y(0.5, {{2, 4}});
  EXPECT_TRUE(at(0.5).multiple_hands);
  x(0.7, {});
  y(0.7, {});
  EXPECT_FALSE(at(0.7).multiple_hands);
}
