// Tests for the simulated FANET test aircraft's path (FanetTestFlight.cpp).
#include <gtest/gtest.h>

#include <math.h>

#include "FanetTestFlight.h"
#include "Utils.h"  // getDistanceKM()

namespace {
constexpr double kLat = 52.1326;
constexpr double kLon = 5.2913;
constexpr uint32_t kHalfLap = kFanetTestLapMs / 2U;
}  // namespace

TEST(FanetTestFlight, StartsAtTheSouthernTipHeadingEast) {
  const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, 0);
  EXPECT_NEAR(p.northKm, -kFanetTestSouthKm, 0.001);
  EXPECT_NEAR(p.eastKm, 0.0, 0.001);
  EXPECT_NEAR(p.headingDeg, 90.0, 0.01);
  EXPECT_NEAR(getDistanceKM(kLat, kLon, p.lat, p.lon), kFanetTestSouthKm, 0.05);
}

TEST(FanetTestFlight, ReachesThirtyKilometresNorthHalfwayHeadingWest) {
  const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, kHalfLap);
  EXPECT_NEAR(p.northKm, kFanetTestNorthKm, 0.001);
  EXPECT_NEAR(p.eastKm, 0.0, 0.001);
  EXPECT_NEAR(p.headingDeg, 270.0, 0.01);
  EXPECT_GT(p.lat, kLat);
  EXPECT_NEAR(getDistanceKM(kLat, kLon, p.lat, p.lon), kFanetTestNorthKm, 0.2);
}

TEST(FanetTestFlight, PassesCloseByOnTheEastSide) {
  // A quarter lap in it is at the widest point, well north; the pass
  // abeam the point is earlier and within a few kilometres.
  float closestKm = 1000.0f;
  for (uint32_t t = 0; t < kHalfLap; t += 1000U) {
    const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, t);
    closestKm = fminf(closestKm, (float)getDistanceKM(kLat, kLon, p.lat, p.lon));
    EXPECT_GE(p.eastKm, -0.001f);
  }
  EXPECT_LT(closestKm, kFanetTestSouthKm + 0.01f);
  EXPECT_GT(closestKm, 2.0f);
}

TEST(FanetTestFlight, SpeedFitsInAFanetTrackingPacket) {
  for (uint32_t t = 0; t < kFanetTestLapMs; t += 5000U) {
    const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, t);
    EXPECT_GT(p.speedKmh, 0.0f);
    EXPECT_LT(p.speedKmh, 317.0f);
    EXPECT_GE(p.headingDeg, 0.0f);
    EXPECT_LT(p.headingDeg, 360.0f);
  }
}

TEST(FanetTestFlight, LapsRepeat) {
  const FanetTestPoint a = fanetTestFlightPoint(kLat, kLon, 123456U);
  const FanetTestPoint b = fanetTestFlightPoint(kLat, kLon, 123456U + kFanetTestLapMs);
  EXPECT_DOUBLE_EQ(a.lat, b.lat);
  EXPECT_DOUBLE_EQ(a.lon, b.lon);
}

TEST(FanetTestFlight, MessageOncePerLapAtTheNorthernTip) {
  EXPECT_FALSE(fanetTestPassedNorthTip(0, 0));
  EXPECT_FALSE(fanetTestPassedNorthTip(0, kHalfLap - 1U));
  EXPECT_TRUE(fanetTestPassedNorthTip(kHalfLap - 1U, kHalfLap));
  EXPECT_FALSE(fanetTestPassedNorthTip(kHalfLap, kHalfLap + 50U));
  EXPECT_TRUE(fanetTestPassedNorthTip(kFanetTestLapMs + kHalfLap - 50U,
                                      kFanetTestLapMs + kHalfLap + 50U));

  int sent = 0;
  for (uint32_t t = 50U; t <= 3U * kFanetTestLapMs; t += 50U) {
    if (fanetTestPassedNorthTip(t - 50U, t)) sent++;
  }
  EXPECT_EQ(sent, 3);
}
