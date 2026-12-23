#include <gtest/gtest.h>

#include "light_curtain/latency_core.hpp"

using light_curtain::LatencyMeter;

TEST(Latency, PairsEntryAndExit)
{
  LatencyMeter meter;
  meter.update(LatencyMeter::X, false, 0.0);
  meter.update(LatencyMeter::Y, false, 0.0);
  EXPECT_FALSE(meter.update(LatencyMeter::X, true, 1.0));
  const auto entry = meter.update(LatencyMeter::Y, true, 1.057);
  ASSERT_TRUE(entry);
  EXPECT_TRUE(entry->entry);
  EXPECT_NEAR(entry->delta_ms(), 57.0, 1e-6);
  meter.update(LatencyMeter::Y, false, 2.0);
  const auto exit = meter.update(LatencyMeter::X, false, 2.1);
  ASSERT_TRUE(exit);
  EXPECT_FALSE(exit->entry);
  EXPECT_NEAR(exit->delta_ms(), -100.0, 1e-6);
}

TEST(Latency, IgnoresDistantEventsAndTheFirstSample)
{
  LatencyMeter meter(0.5);
  EXPECT_FALSE(meter.update(LatencyMeter::X, true, 0.0));
  EXPECT_FALSE(meter.update(LatencyMeter::Y, false, 0.0));
  meter.update(LatencyMeter::X, false, 1.0);
  meter.update(LatencyMeter::X, true, 2.0);
  EXPECT_FALSE(meter.update(LatencyMeter::Y, true, 3.0));
  EXPECT_EQ(meter.entry.stats().count, 0U);
}

TEST(Latency, Percentiles)
{
  light_curtain::Series series;
  EXPECT_EQ(series.stats().count, 0U);
  for (int i = 0; i <= 100; ++i) {series.add(i);}
  EXPECT_DOUBLE_EQ(series.stats().median, 50.0);
  EXPECT_DOUBLE_EQ(series.stats().p95, 95.0);
}
