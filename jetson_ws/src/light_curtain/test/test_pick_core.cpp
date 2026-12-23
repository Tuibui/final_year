#include <gtest/gtest.h>

#include <stdexcept>

#include "light_curtain/pick_core.hpp"

using namespace light_curtain;

static Visit visit(uint32_t id, std::vector<Cell> options, bool final = true)
{
  Visit v;
  v.id = id;
  v.options = std::move(options);
  v.final = final;
  return v;
}

class Picks : public ::testing::Test
{
protected:
  Picks() : p([this] {return now;}) {}
  double now{10.0};
  PickChecker p;
};

TEST(Plan, ParsesQuantitiesAndRejectsBadText)
{
  const auto plan = parse_plan("r1c1, R2C3:3/1;R1C1");
  ASSERT_EQ(plan.size(), 2U);
  EXPECT_EQ(plan[0], (Requirement{{1, 1}, 1, 1}));
  EXPECT_EQ(plan[1], (Requirement{{2, 3}, 3, 1}));
  EXPECT_TRUE(parse_plan("  ").empty());
  for (const char * bad : {"A1", "R1C1:0/1", "R1C1:2/3", "R1C1:2", "R1C1 R1C1:2/1"}) {
    EXPECT_THROW(parse_plan(bad), std::invalid_argument) << bad;
  }
}

TEST_F(Picks, LargePartsNeedOneReachEachAndSmallPartsComeTogether)
{
  p.set_plan(parse_plan("R1C1:2/1, R5C4:5/5"), 1);
  p.add(visit(1, {{1, 1}}, false));
  EXPECT_EQ(p.report().progress[0].picked, 0);
  p.add(visit(1, {{1, 1}}));
  EXPECT_EQ(p.report().progress[0].picked, 1);
  p.add(visit(2, {{5, 4}}));
  EXPECT_EQ(p.report().progress[1].picked, 5);
  p.add(visit(3, {{1, 1}}));
  EXPECT_EQ(p.report().state, "OK");
}

TEST_F(Picks, ExtraReachIsOnlyAMomentaryError)
{
  p.set_plan(parse_plan("R1C1"));
  p.add(visit(1, {{1, 1}}));
  p.add(visit(2, {{1, 1}}, false));
  now += 5;
  EXPECT_EQ(p.report().state, "ERROR");
  EXPECT_EQ(p.report().wrong, (std::vector<Cell>{{1, 1}}));
  p.add(visit(2, {{1, 1}}));
  now += 0.5;
  EXPECT_EQ(p.report().state, "ERROR");
  now += 0.6;
  const auto r = p.report();
  EXPECT_EQ(r.state, "OK");
  EXPECT_EQ(r.errors, 1);
  EXPECT_EQ(r.progress[0].picked, 1);
}

TEST_F(Picks, WrongAndUncertainReachesAreNotCredited)
{
  p.set_plan(parse_plan("R1C1:2/1, R5C4"));
  p.add(visit(1, {{1, 1}, {1, 2}}));
  EXPECT_EQ(p.report().state, "VERIFY");
  p.add(visit(2, {{2, 3}}));
  const auto r = p.report();
  EXPECT_EQ(r.state, "ERROR");
  EXPECT_EQ(r.progress[0].picked + r.progress[1].picked, 0);
}

TEST_F(Picks, ShortageAlertExpiresAndPickingContinues)
{
  p.set_plan(parse_plan("R1C1:2/1"));
  p.finish();
  EXPECT_TRUE(p.report().shortage_alert);
  EXPECT_EQ(p.report().state, "ERROR");
  now += 1.1;
  EXPECT_FALSE(p.report().shortage_alert);
  EXPECT_EQ(p.report().state, "PICKING");
  EXPECT_EQ(p.report().progress[0].remaining(), 2);
}

TEST(Reach, HoldAndDelayedClearCountOnce)
{
  ReachTracker tracker;
  MapResult empty, found;
  found.visits = {visit(7, {{1, 1}})};
  auto v = tracker.observe(empty, true, true, {});
  ASSERT_TRUE(v);
  const auto id = v->id;
  EXPECT_FALSE(v->final);
  v = tracker.observe(found, true, true, {{1, 1}});
  ASSERT_TRUE(v);
  EXPECT_EQ(v->options, (std::vector<Cell>{{1, 1}}));
  EXPECT_FALSE(tracker.observe(empty, true, true, {{1, 1}}));  // unchanged
  v = tracker.observe(empty, false, true, {});
  ASSERT_TRUE(v);
  EXPECT_TRUE(v->final);
  EXPECT_EQ(v->id, id);
  EXPECT_FALSE(tracker.observe(empty, false, true, {}));
}

TEST(Reach, MovingLosingDataOrASecondHandInvalidates)
{
  MapResult empty, two;
  two.multiple_hands = true;
  {
    ReachTracker t;
    t.observe(empty, true, true, {{1, 1}});
    EXPECT_FALSE(t.observe(empty, true, true, {{1, 2}})->error.empty());
  }
  {
    ReachTracker t;
    t.observe(empty, true, true, {{1, 1}});
    t.observe(empty, false, false, {});
    const auto v = t.observe(empty, false, true, {});
    ASSERT_TRUE(v);
    EXPECT_TRUE(v->final);
    EXPECT_EQ(v->error, "curtain data lost during reach");
  }
  {
    ReachTracker t;
    t.observe(empty, true, true, {{1, 1}});
    EXPECT_EQ(t.observe(two, true, true, {})->error, "multiple hands detected");
  }
}

TEST_F(Picks, CameraMustConfirmBeforePiecesAreCounted)
{
  p.require_camera(4.0);
  p.set_plan(parse_plan("R1C1:2/1"));
  p.add(visit(1, {{1, 1}}, false));
  p.add(visit(1, {{1, 1}}));
  now += 2;
  EXPECT_TRUE(p.waiting_for_camera());
  EXPECT_EQ(p.report().state, "PICKING");
  EXPECT_EQ(p.report().progress[0].picked, 0);
  p.camera_check(1, true, "");
  EXPECT_EQ(p.report().progress[0].picked, 1);

  p.add(visit(2, {{1, 1}}));
  p.camera_check(2, false, "camera saw no hand");
  now += 10;  // stays until somebody deals with it
  EXPECT_EQ(p.report().state, "VERIFY");
  EXPECT_EQ(p.report().progress[0].picked, 1);
  EXPECT_TRUE(p.accept());
  EXPECT_FALSE(p.accept());
  EXPECT_EQ(p.report().state, "OK");
}

TEST_F(Picks, EarlyCameraCheckIsKeptAndAMissingOneExpires)
{
  p.require_camera(4.0);
  p.set_plan(parse_plan("R1C1:2/1"));
  p.add(visit(1, {{1, 1}}, false));
  p.camera_check(1, true, "");
  p.add(visit(1, {{1, 1}}));
  EXPECT_EQ(p.report().progress[0].picked, 1);
  p.add(visit(2, {{1, 1}}));
  now += 4.1;
  EXPECT_FALSE(p.waiting_for_camera());
  EXPECT_EQ(p.report().state, "VERIFY");
  p.add(visit(3, {{1, 1}}, false));  // reaching again replaces the open question
  EXPECT_EQ(p.report().state, "PICKING");
}

TEST_F(Picks, WrongCellIsAnErrorWhateverTheCameraSays)
{
  p.require_camera(4.0);
  p.set_plan(parse_plan("R1C1"));
  p.add(visit(1, {{2, 2}}));
  p.camera_check(1, true, "");
  EXPECT_EQ(p.report().state, "ERROR");
  EXPECT_FALSE(p.accept());
}
