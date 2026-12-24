#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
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
    c.min_visible_s = 0;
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
    c.min_visible_s = 0;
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

class BriefSights : public Reaches
{
protected:
  static Config strict()
  {
    Config c = config();
    c.min_confidence = 0.7;
    c.min_visible_s = 0.3;
    return c;
  }
  void reach(std::vector<CameraSample> images)
  {
    s.observe(1, Cell{1, 1}, false, 1.0);
    for (auto & image : images) {s.add_camera(image);}
    s.observe(1, Cell{1, 1}, true, 2.0);
  }
  ReachMonitor s{strict()};
};

TEST_F(BriefSights, AFlashIsNotAHand)
{
  reach({{1.1, {{.2, .2, .95}}}, {1.17, {{.2, .2, .95}}}, {1.24, {{.2, .2, .95}}}, {1.9, {}}});
  const auto checks = s.update(9.0);
  ASSERT_EQ(checks.size(), 1U);
  EXPECT_FALSE(checks[0].confirmed);
  EXPECT_EQ(checks[0].reason, "hand seen too briefly");
}

TEST_F(BriefSights, AHandHiddenHalfwayIsStillAHand)
{
  reach({{1.0, {{.2, .2, .9}}}, {1.1, {}}, {1.3, {}}, {1.5, {{.2, .2, .45}}}});
  const auto checks = s.update(2.1);
  ASSERT_EQ(checks.size(), 1U);
  EXPECT_TRUE(checks[0].confirmed);
}

TEST_F(BriefSights, WeakSightsAloneOrOutsideTheZoneAreNotEnough)
{
  reach({{1.0, {{.2, .2, .6}}}, {1.5, {{.2, .2, .6}}}, {1.9, {{.5, .2, .9}}}});
  const auto checks = s.update(9.0);
  ASSERT_EQ(checks.size(), 1U);
  EXPECT_FALSE(checks[0].confirmed);
}

TEST(BriefRequest, FlashFoolsOnlyTheSimplerRules)
{
  Config c;
  c.rows = c.cols = 1;
  c.zones = {{{.1, .1}, {.3, .1}, {.3, .3}, {.1, .3}}};
  for (const bool flash : {true, false}) {
    FusionCore core(c);
    core.add_curtain({0.0, true, false, false, std::nullopt});
    ASSERT_EQ(core.request({1, 1}, 0.5), "");
    for (double t = 1.0; t < 2.0; t += 0.05) {
      core.add_curtain({t, true, false, true, Cell{1, 1}});
      std::vector<HandBox> hands;
      if (!flash || t < 1.15) {hands.push_back({.2, .2, .95});}
      core.add_camera({t, hands});
      core.update(t);
    }
    core.add_curtain({2.0, true, false, false, std::nullopt});
    core.update(5.0);
    const auto & m = core.decision()->methods;
    EXPECT_EQ(m[AndRule].state, State::Confirmed);
    EXPECT_EQ(m[AndPosition].state, flash ? State::Withheld : State::Confirmed);
    if (flash) {EXPECT_EQ(m[AndPosition].reason, "hand seen too briefly");}
  }
}

class StillHand : public ::testing::Test
{
protected:
  // Images every 0.08 s from 0 to 4 s; the beams are blocked from 1.5 s to 2.3 s.
  template<typename Hand>
  static ReachCheck play(Hand hand)
  {
    Config c;
    c.rows = c.cols = 1;
    c.zones = {{{.4, .25}, {.52, .25}, {.52, .45}, {.4, .45}}};
    c.min_confidence = 0.8;
    c.min_visible_s = 0.3;
    c.reach_grace_s = 1.5;
    ReachMonitor m(c);
    std::vector<ReachCheck> all;
    for (double t = 0; t < 4.5; t += 0.08) {
      if (t >= 1.5) {m.observe(1, Cell{1, 1}, t >= 2.3, std::min(t, 2.3));}
      m.add_camera({t, hand(t)});
      for (const auto & check : m.update(t + 0.3)) {all.push_back(check);}
    }
    EXPECT_EQ(all.size(), 1U);
    return all.empty() ? ReachCheck{} : all[0];
  }
};

TEST_F(StillHand, HeldInFrontWhileAFootBlocksTheBeams)
{
  // A hand trembles, and the detector drops an image now and then.
  const auto check = play([](double t) {
        if (static_cast<int>(t / 0.08) % 9 == 0) {return std::vector<HandBox>{};}
        return std::vector<HandBox>{{.48 + .01 * std::sin(9 * t), .41 + .015 * std::cos(7 * t), .98}};
      });
  EXPECT_FALSE(check.confirmed);
  EXPECT_EQ(check.reason, "hand did not move with the reach");
}

TEST_F(StillHand, WaitingInFrontAndThenReachingInCounts)
{
  EXPECT_TRUE(play([](double t) {
        const double in = t < 1.4 ? 0 : t < 1.8 ? (t - 1.4) / 0.4 : t < 2.1 ? 1 : std::max(0., 1 - (t - 2.1) / 0.4);
        return std::vector<HandBox>{{.47, .44 - .19 * in, .95}};
      }).confirmed);
}

TEST_F(StillHand, HiddenInsideTheShelfCounts)
{
  EXPECT_TRUE(play([](double t) {
        if (t > 1.65 && t < 2.05) {return std::vector<HandBox>{};}
        return std::vector<HandBox>{{.47, .40, .95}};
      }).confirmed);
}

TEST_F(StillHand, TheOtherHandMayStayInFront)
{
  EXPECT_TRUE(play([](double t) {
        std::vector<HandBox> hands{{.43, .43, .9}};
        if (t > 1.45 && t < 2.4) {hands.push_back({.50, .30, .95});}
        return hands;
      }).confirmed);
}

TEST(FirstSeen, FollowsOnlyTheHandThatReachesIn)
{
  // Hand A rests at the left all the time. Hand B comes in at 1.0 s, is missed once, and
  // passes near A on its way to the cell, reached at 1.5 s.
  std::deque<CameraSample> images;
  for (int i = 0; i <= 20; ++i) {
    const double t = i * 0.1;
    CameraSample image{t, {{.30, .50, .9}}};
    if (i >= 10 && i != 12) {image.hands.push_back({.60 - .05 * (i - 10), .60 - .04 * (i - 10), .9});}
    images.push_back(image);
  }
  EXPECT_NEAR(first_seen(images, 1.5, .35, .40, 0, 0.4), 1.0, 1e-9);
  EXPECT_NEAR(first_seen(images, 1.5, .35, .40, 1.25, 0.4), 1.3, 1e-9);  // not into the reach before
  EXPECT_NEAR(first_seen(images, 1.5, .35, .40, 0, 0.95), 1.5, 1e-9);    // too unsure to follow
}

TEST_F(BriefSights, ReportsWhenTheHandCameIntoView)
{
  // Outside the zone first, then in it.
  reach({{0.5, {{.20, .50, .9}}}, {0.6, {{.20, .42, .9}}}, {0.7, {{.20, .34, .9}}},
      {0.8, {{.2, .28, .9}}}, {1.0, {{.2, .2, .9}}}, {1.3, {{.2, .2, .9}}}});
  const auto checks = s.update(1.4);
  ASSERT_EQ(checks.size(), 1U);
  EXPECT_TRUE(checks[0].confirmed);
  EXPECT_DOUBLE_EQ(checks[0].hand_seen_at, 0.5);
  EXPECT_DOUBLE_EQ(checks[0].started_at, 1.0);
}
