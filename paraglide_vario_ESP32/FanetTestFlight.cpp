#include "FanetTestFlight.h"

#include <math.h>

namespace {
constexpr double kKmPerDegLat = 111.32;
constexpr double kTwoPi = 6.283185307179586;
}  // namespace

FanetTestPoint fanetTestFlightPoint(double centerLat, double centerLon, uint32_t elapsedMs) {
  // Ellipse centre, measured north from the point, and its semi-axes.
  const double centreNorthKm = (kFanetTestNorthKm - kFanetTestSouthKm) / 2.0;
  const double semiNorthKm = (kFanetTestNorthKm + kFanetTestSouthKm) / 2.0;
  const double semiEastKm = kFanetTestHalfWidthKm;

  const double omega = kTwoPi / (double)kFanetTestLapMs;  // radians per ms
  const double theta = omega * (double)(elapsedMs % kFanetTestLapMs);

  FanetTestPoint p;
  const double northKm = centreNorthKm - semiNorthKm * cos(theta);
  const double eastKm = semiEastKm * sin(theta);
  p.northKm = (float)northKm;
  p.eastKm = (float)eastKm;
  p.lat = centerLat + northKm / kKmPerDegLat;
  p.lon = centerLon + eastKm / (kKmPerDegLat * cos(centerLat * kTwoPi / 360.0));

  // Velocity: the derivative of the position over theta, times omega.
  const double dNorth = semiNorthKm * sin(theta);
  const double dEast = semiEastKm * cos(theta);
  double heading = atan2(dEast, dNorth) * 360.0 / kTwoPi;
  if (heading < 0.0) heading += 360.0;
  // A tiny negative angle plus 360 can round up to exactly 360.
  p.headingDeg = (float)heading;
  if (p.headingDeg >= 360.0f) p.headingDeg = 0.0f;
  p.speedKmh = (float)(omega * sqrt(dNorth * dNorth + dEast * dEast) * 3600.0 * 1000.0);
  return p;
}

bool fanetTestPassedNorthTip(uint32_t prevElapsedMs, uint32_t elapsedMs) {
  // The northern tip is half a lap in: count half-laps shifted by half a lap.
  const uint32_t half = kFanetTestLapMs / 2U;
  return (prevElapsedMs + half) / kFanetTestLapMs != (elapsedMs + half) / kFanetTestLapMs &&
         elapsedMs > prevElapsedMs;
}
