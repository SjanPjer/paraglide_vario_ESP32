// Tests for the simulated FANET test aircraft's path (FanetTestFlight.cpp).
#include <gtest/gtest.h>

#include <math.h>
#include <string.h>

#include <TinyGPS++.h>

#include "FanetTestFlight.h"
#include "IgcRecorder.h"  // IGC_MAX_GROUND_SPEED_KPH, IGC_MIN_SATELLITES, IGC_MAX_HDOP
#include "Utils.h"        // getDistanceKM()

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

TEST(FanetTestFlight, ReachesTheNorthernTipHalfwayHeadingWest) {
  const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, kHalfLap);
  EXPECT_NEAR(p.northKm, kFanetTestNorthKm, 0.001);
  EXPECT_NEAR(p.eastKm, 0.0, 0.001);
  EXPECT_NEAR(p.headingDeg, 270.0, 0.01);
  EXPECT_GT(p.lat, kLat);
  EXPECT_NEAR(getDistanceKM(kLat, kLon, p.lat, p.lon), kFanetTestNorthKm, 0.2);
}

TEST(FanetTestFlight, PassesCloseByOnTheEastSide) {
  // A quarter lap in it is at the widest point, north of the point; the
  // pass abeam the point is earlier and within the half-width.
  float closestKm = 1000.0f;
  for (uint32_t t = 0; t < kHalfLap; t += 1000U) {
    const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, t);
    closestKm = fminf(closestKm, (float)getDistanceKM(kLat, kLon, p.lat, p.lon));
    EXPECT_GE(p.eastKm, -0.001f);
  }
  EXPECT_LT(closestKm, kFanetTestHalfWidthKm + 0.01f);
  EXPECT_GT(closestKm, 0.5f);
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

TEST(FanetTestFlight, SpeedStaysUnderTheIgcRecorderLimit) {
  // Faster than this and the IGC recorder drops fixes as position jumps.
  float fastest = 0.0f;
  for (uint32_t t = 0; t < kFanetTestLapMs; t += 1000U) {
    const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, t);
    fastest = fmaxf(fastest, p.speedKmh);
    // Also between consecutive 1 Hz fixes, as the recorder measures it.
    const FanetTestPoint next = fanetTestFlightPoint(kLat, kLon, t + 1000U);
    EXPECT_LT(getDistanceKM(p.lat, p.lon, next.lat, next.lon) * 3600.0, IGC_MAX_GROUND_SPEED_KPH * 0.8);
  }
  EXPECT_LT(fastest, IGC_MAX_GROUND_SPEED_KPH * 0.8f);
}

TEST(FanetTestFlight, NeverFasterThanTheMaximumSpeed) {
  float fastest = 0.0f;
  float slowest = 1000.0f;
  for (uint32_t t = 0; t < kFanetTestLapMs; t += 1000U) {
    const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, t);
    fastest = fmaxf(fastest, p.speedKmh);
    slowest = fminf(slowest, p.speedKmh);
  }
  EXPECT_LE(fastest, kFanetTestMaxSpeedKmh);
  EXPECT_GT(slowest, 25.0f);  // still flying, not hovering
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

namespace {
// 2026-12-13 14:05:09 UTC
constexpr time_t kUtc = 1797170709;

TinyGPSPlus parse(const char* nmea) {
  TinyGPSPlus gps;
  for (const char* c = nmea; *c != '\0'; ++c) gps.encode(*c);
  return gps;
}
}  // namespace

TEST(FanetTestFlightNmea, ParsesBackToTheSamePositionAndMotion) {
  const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, kFanetTestLapMs / 8U);
  char nmea[kFanetTestNmeaMaxLen];
  const size_t len = formatFanetTestNmea(p, 812.4f, kUtc, nmea, sizeof(nmea));
  ASSERT_GT(len, 0U);
  EXPECT_EQ(len, strlen(nmea));

  TinyGPSPlus gps = parse(nmea);
  EXPECT_EQ(gps.failedChecksum(), 0U);
  EXPECT_EQ(gps.passedChecksum(), 2U);
  ASSERT_TRUE(gps.location.isValid());
  EXPECT_NEAR(gps.location.lat(), p.lat, 1e-6);
  EXPECT_NEAR(gps.location.lng(), p.lon, 1e-6);
  ASSERT_TRUE(gps.speed.isValid());
  EXPECT_NEAR(gps.speed.kmph(), p.speedKmh, 0.05);
  ASSERT_TRUE(gps.course.isValid());
  EXPECT_NEAR(gps.course.deg(), p.headingDeg, 0.06);
  ASSERT_TRUE(gps.altitude.isValid());
  EXPECT_NEAR(gps.altitude.meters(), 812.4, 0.05);
}

TEST(FanetTestFlightNmea, CarriesTheTimeAndAFixTheIgcRecorderAccepts) {
  const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, 0);
  char nmea[kFanetTestNmeaMaxLen];
  ASSERT_GT(formatFanetTestNmea(p, 0.0f, kUtc, nmea, sizeof(nmea)), 0U);

  TinyGPSPlus gps = parse(nmea);
  ASSERT_TRUE(gps.date.isValid());
  EXPECT_EQ(gps.date.year(), 2026);
  EXPECT_EQ(gps.date.month(), 12);
  EXPECT_EQ(gps.date.day(), 13);
  ASSERT_TRUE(gps.time.isValid());
  EXPECT_EQ(gps.time.hour(), 14);
  EXPECT_EQ(gps.time.minute(), 5);
  EXPECT_EQ(gps.time.second(), 9);
  ASSERT_TRUE(gps.satellites.isValid());
  EXPECT_GE(gps.satellites.value(), (uint32_t)IGC_MIN_SATELLITES);
  ASSERT_TRUE(gps.hdop.isValid());
  EXPECT_LE(gps.hdop.hdop(), IGC_MAX_HDOP);
}

TEST(FanetTestFlightNmea, SouthAndWestOfTheEquatorAndGreenwich) {
  FanetTestPoint p = fanetTestFlightPoint(-33.9249, -18.4241, 0);
  p.lat = -33.99999999;  // rounds up to a whole degree, not "33 60.00000"
  char nmea[kFanetTestNmeaMaxLen];
  ASSERT_GT(formatFanetTestNmea(p, 10.0f, kUtc, nmea, sizeof(nmea)), 0U);
  EXPECT_NE(strstr(nmea, ",3400.00000,S,"), nullptr) << nmea;

  TinyGPSPlus gps = parse(nmea);
  ASSERT_TRUE(gps.location.isValid());
  EXPECT_NEAR(gps.location.lat(), -34.0, 1e-6);
  EXPECT_NEAR(gps.location.lng(), p.lon, 1e-6);
  EXPECT_LT(gps.location.lng(), 0.0);
}

TEST(FanetTestFlightNmea, RefusesABufferThatIsTooSmall) {
  const FanetTestPoint p = fanetTestFlightPoint(kLat, kLon, 0);
  char nmea[64];
  EXPECT_EQ(formatFanetTestNmea(p, 0.0f, kUtc, nmea, sizeof(nmea)), 0U);
}
