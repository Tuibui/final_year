#include <gtest/gtest.h>

#include <stdexcept>

#include "pick_fusion/fusion_core.hpp"

using namespace pick_fusion;

class Fusion : public ::testing::Test
{
protected:
  Fusion()
  : core(config()) {curtain(0.0);}

  static Config config()
  {
    Config c;
    c.rows = 2;
    c.cols = 2;
    for (const Point p : {Point{0.2, 0.2}, {0.4, 0.2}, {0.2, 0.4}, {0.4, 0.4}}) {
      c.zones.push_back({{p.x - .05, p.y - .05}, {p.x + .05, p.y - .05},
          {p.x + .05, p.y + .05}, {p.x - .05, p.y + .05}});
    }
    return c;
  }
  void curtain(double t, std::optional<Cell> cell = std::nullopt, bool valid = true)
  {
    CurtainSample s;
    s.time = t;
    s.valid = valid;
    s.present = cell.has_value();
    s.cell = cell;
    core.add_curtain(s);
    core.update(t);
  }
  void camera(double taken, double received, std::vector<HandBox> hands)
  {
    core.add_camera({taken, std::move(hands)});
    core.update(received);
  }
  State state(Method m) const {return core.decision()->methods[m].state;}
  std::string reason(Method m) const {return core.decision()->methods[m].reason;}
  FusionCore core;
};

TEST_F(Fusion, HandInTheRightCellConfirmsEveryMethod)
{
  ASSERT_EQ(core.request({1, 1}, 1.0), "");
  curtain(2.0, Cell{1, 1});
  EXPECT_EQ(state(CurtainOnly), State::Confirmed);
  EXPECT_EQ(state(AndRule), State::Waiting);
  camera(2.05, 2.2, {{0.21, 0.21, 0.9}});
  EXPECT_EQ(state(AndRule), State::Confirmed);
  EXPECT_EQ(state(AndPosition), State::Confirmed);
  EXPECT_NEAR(core.decision()->methods[AndPosition].time_s, 1.2, 1e-9);
  EXPECT_TRUE(core.decision()->done());
}

TEST_F(Fusion, HandElsewhereFoolsOnlyTheAndRule)
{
  core.request({1, 1}, 1.0);
  curtain(2.0, Cell{1, 1});
  camera(2.0, 2.1, {{0.4, 0.4, 0.9}});
  EXPECT_EQ(state(AndRule), State::Confirmed);
  EXPECT_EQ(state(AndPosition), State::Waiting);
  curtain(2.5);
  core.update(3.4);
  EXPECT_EQ(state(AndPosition), State::Withheld);
  EXPECT_EQ(reason(AndPosition), "hand is outside the cell zone");
}

TEST_F(Fusion, OneHandNearTheCellIsEnough)
{
  core.request({1, 1}, 1.0);
  curtain(2.0, Cell{1, 1});
  camera(2.0, 2.1, {{0.8, 0.9, 0.95}, {0.2, 0.2, 0.6}});
  EXPECT_EQ(state(AndPosition), State::Confirmed);
}

TEST_F(Fusion, ObjectWithoutAHandIsWithheldByTheCamera)
{
  core.request({1, 1}, 1.0);
  curtain(2.0, Cell{1, 1});
  camera(2.0, 2.1, {{0.2, 0.2, 0.4}});  // below min_confidence
  curtain(2.5);
  core.update(3.4);
  EXPECT_EQ(state(CurtainOnly), State::Confirmed);
  EXPECT_EQ(reason(AndRule), "camera saw no hand");
}

TEST_F(Fusion, WrongCellIsWithheldEvenIfTheHandMovesToTheTarget)
{
  core.request({1, 1}, 1.0);
  curtain(2.0, Cell{1, 2});
  EXPECT_TRUE(core.decision()->done());
  curtain(2.1, Cell{1, 1});
  EXPECT_EQ(state(CurtainOnly), State::Withheld);
  EXPECT_EQ(reason(CurtainOnly), "wrong cell R1C2");
}

TEST_F(Fusion, PreviousReachNeverConfirmsTheNextRequest)
{
  core.request({1, 1}, 1.0);
  curtain(2.0, Cell{1, 1});
  camera(2.0, 2.1, {{0.2, 0.2, 0.9}});
  EXPECT_EQ(core.request({1, 1}, 2.2), "remove all hands first");
  curtain(2.5);
  ASSERT_EQ(core.request({1, 1}, 2.6), "");
  camera(2.45, 2.7, {{0.2, 0.2, 0.9}});  // image taken before this request
  curtain(3.0, Cell{1, 1});
  EXPECT_EQ(state(CurtainOnly), State::Confirmed);
  EXPECT_EQ(state(AndRule), State::Waiting);
}

TEST_F(Fusion, CameraResultFarInTimeDoesNotCount)
{
  core.request({1, 1}, 1.0);
  camera(1.5, 1.6, {{0.2, 0.2, 0.9}});
  curtain(2.0, Cell{1, 1});
  EXPECT_EQ(state(AndRule), State::Waiting);
  curtain(2.5);
  core.update(3.4);
  EXPECT_EQ(reason(AndRule), "no camera result");
}

TEST_F(Fusion, UnhealthyCurtainNeverConfirms)
{
  core.request({1, 1}, 1.0);
  curtain(2.0, Cell{1, 1}, false);
  EXPECT_EQ(state(CurtainOnly), State::Waiting);
  core.update(16.1);
  EXPECT_EQ(reason(CurtainOnly), "light curtain unavailable");
}

TEST_F(Fusion, MultipleHandsWithhold)
{
  core.request({1, 1}, 1.0);
  CurtainSample s;
  s.time = 2.0;
  s.valid = s.multiple_hands = true;
  core.add_curtain(s);
  core.update(2.0);
  EXPECT_EQ(reason(CurtainOnly), "multiple hands");
}

TEST_F(Fusion, NoReachTimesOut)
{
  core.request({1, 1}, 1.0);
  core.update(15.9);
  EXPECT_FALSE(core.decision()->done());
  core.update(16.1);
  EXPECT_EQ(reason(CurtainOnly), "no hand entered");
}

TEST_F(Fusion, RejectsBadInput)
{
  EXPECT_NE(core.request({3, 1}, 1.0), "");
  EXPECT_FALSE(parse_cell("2C3"));
  EXPECT_EQ(parse_cell(" r2c3 "), (Cell{2, 3}));
  Config c = config();
  c.zones.pop_back();
  EXPECT_THROW(FusionCore{c}, std::invalid_argument);
  c.zones.push_back({{0, 0}, {1, 1}});
  EXPECT_THROW(FusionCore{c}, std::invalid_argument);
}

TEST(Zone, FollowsASlantedShape)
{
  const Zone zone{{0.1, 0.1}, {0.3, 0.1}, {0.5, 0.3}, {0.3, 0.3}};
  EXPECT_EQ(distance_to(zone, 0.3, 0.2), 0.0);
  EXPECT_EQ(distance_to(zone, 0.2, 0.15), 0.0);
  EXPECT_NEAR(distance_to(zone, 0.4, 0.32), 0.02, 1e-9);
  EXPECT_GT(distance_to(zone, 0.15, 0.25), 0.05);  // inside the bounding box only
}

class Reaches : public ::testing::Test
{
protected:
  static Config config()
  {
    Config c;
    c.rows = 1;
    c.cols = 2;
    c.zones = {{{.1, .1}, {.3, .1}, {.3, .3}, {.1, .3}}, {{.4, .1}, {.6, .1}, {.6, .3}, {.4, .3}}};
    return c;
  }
  ReachMonitor m{config()};
};

TEST_F(Reaches, ConfirmsOnceAsSoonAsTheHandIsInTheZone)
{
  m.observe(7, std::nullopt, false, 1.0);
  m.add_camera({1.1, {{.2, .2, .9}}});
  EXPECT_TRUE(m.update(1.3).empty());  // cell not known yet
  m.observe(7, Cell{1, 1}, false, 1.4);
  const auto checks = m.update(1.4);
  ASSERT_EQ(checks.size(), 1U);
  EXPECT_TRUE(checks[0].confirmed);
  m.observe(7, Cell{1, 1}, true, 2.0);
  EXPECT_TRUE(m.update(9.0).empty());
}

TEST_F(Reaches, WithholdsAfterTheGraceTimeWithAReason)
{
  m.add_camera({0.2, {{.2, .2, .9}}});  // before the reach
  m.observe(1, Cell{1, 1}, false, 1.0);
  m.add_camera({1.2, {{.5, .2, .9}}});
  m.observe(1, Cell{1, 1}, true, 1.5);
  EXPECT_TRUE(m.update(2.0).empty());
  const auto checks = m.update(2.4);
  ASSERT_EQ(checks.size(), 1U);
  EXPECT_TRUE(checks[0].hand_seen);
  EXPECT_FALSE(checks[0].confirmed);
  EXPECT_EQ(checks[0].reason, "hand is outside the cell zone");
  m.observe(2, Cell{1, 2}, true, 5.0);
  const auto none = m.update(6.0);
  ASSERT_EQ(none.size(), 1U);
  EXPECT_EQ(none[0].reason, "no camera result");
}

TEST_F(Reaches, LateImageStillCounts)
{
  m.observe(1, Cell{1, 1}, false, 1.0);
  m.observe(1, Cell{1, 1}, true, 1.5);
  EXPECT_TRUE(m.update(1.9).empty());
  m.add_camera({1.3, {{.2, .2, .9}}});
  EXPECT_EQ(m.update(2.0).size(), 1U);
}
