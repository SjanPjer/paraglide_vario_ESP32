#include "FanetTestFlight.h"

#include <math.h>
#include <stdio.h>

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

namespace {
// "ddmm.mmmmm" (latitude, 2 degree digits) or "dddmm.mmmmm" (longitude, 3),
// rounded in whole 1e-5 minutes so 59.999996' can't come out as "60.00000".
void formatNmeaAngle(double value, int degreeDigits, char* out, size_t outSize) {
  const long long totalUnits = llround(fabs(value) * 60.0 * 100000.0);
  const long long degrees = totalUnits / (60LL * 100000LL);
  const long long minuteUnits = totalUnits % (60LL * 100000LL);
  snprintf(out, outSize, "%0*lld%02lld.%05lld", degreeDigits, degrees,
           minuteUnits / 100000LL, minuteUnits % 100000LL);
}

// Appends "*hh\r\n" to the sentence in `out`: the XOR of everything between
// '$' and '*'. Returns the new length, or 0 if it doesn't fit.
size_t finishNmeaSentence(char* out, size_t len, size_t outSize) {
  uint8_t checksum = 0;
  for (size_t i = 1; i < len; ++i) checksum ^= (uint8_t)out[i];
  const int added = snprintf(out + len, outSize - len, "*%02X\r\n", checksum);
  if (added < 0 || (size_t)added >= outSize - len) return 0;
  return len + (size_t)added;
}
}  // namespace

size_t formatFanetTestNmea(const FanetTestPoint& p, float altitudeM, time_t utc,
                           char* out, size_t outSize) {
  if (out == nullptr || outSize == 0) return 0;
  out[0] = '\0';

  struct tm t;
  if (gmtime_r(&utc, &t) == nullptr) return 0;

  char lat[16];
  char lon[16];
  formatNmeaAngle(p.lat, 2, lat, sizeof(lat));
  formatNmeaAngle(p.lon, 3, lon, sizeof(lon));
  const char ns = p.lat >= 0.0 ? 'N' : 'S';
  const char ew = p.lon >= 0.0 ? 'E' : 'W';
  constexpr double kKnotsPerKmh = 1.0 / 1.852;

  int written = snprintf(out, outSize, "$GPGGA,%02d%02d%02d.00,%s,%c,%s,%c,1,08,1.0,%.1f,M,0.0,M,,",
                         t.tm_hour, t.tm_min, t.tm_sec, lat, ns, lon, ew, (double)altitudeM);
  if (written < 0 || (size_t)written >= outSize) return 0;
  size_t len = finishNmeaSentence(out, (size_t)written, outSize);
  if (len == 0) return 0;

  const size_t rmcStart = len;
  written = snprintf(out + rmcStart, outSize - rmcStart,
                     "$GPRMC,%02d%02d%02d.00,A,%s,%c,%s,%c,%.2f,%.1f,%02d%02d%02d,,,A",
                     t.tm_hour, t.tm_min, t.tm_sec, lat, ns, lon, ew,
                     (double)p.speedKmh * kKnotsPerKmh, (double)p.headingDeg,
                     t.tm_mday, t.tm_mon + 1, t.tm_year % 100);
  if (written < 0 || (size_t)written >= outSize - rmcStart) return 0;
  // The checksum covers the RMC sentence only: finish it as if it started at out[0].
  const size_t rmcLen = finishNmeaSentence(out + rmcStart, (size_t)written, outSize - rmcStart);
  if (rmcLen == 0) return 0;
  return rmcStart + rmcLen;
}
