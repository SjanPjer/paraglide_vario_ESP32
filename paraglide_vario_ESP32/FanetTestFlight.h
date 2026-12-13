#pragma once
// FanetTestFlight -- the path of the simulated paraglider that
// Connections > FANET Test flies, so two devices can test FANET against
// each other on the ground.
//
// The path is an ellipse stretched north-south around the default position
// (defaultGpsLat/Lon, settings.h): its southern tip is 1.5 km south of the
// point, it is 1 km either side of the centre line at its widest, and its
// northern tip is 3.5 km north. A text message goes out at the northern tip.
// One lap takes kFanetTestLapMs, which keeps the speed between about 31
// and 79 km/h (kFanetTestMaxSpeedKmh): paraglider-like, under the IGC
// recorder's 150 km/h limit (IGC_MAX_GROUND_SPEED_KPH) so the whole lap
// ends up in the flight log, and well within what a FANET tracking packet
// can carry (317 km/h).
//
// While the test runs, the device itself flies the path too: the
// simulated position is fed to the GPS parser as NMEA
// (formatFanetTestNmea()), so the pages, wind estimate and IGC recorder
// all see it as a real flight.
//
// The pure geometry and NMEA lives here so it can be tested on the host;
// the radio side (beacons, message, on/off) is in FanetHandlers.cpp.
#include <Arduino.h>
#include <time.h>

constexpr float kFanetTestSouthKm = 1.5f;      // southern tip, south of the point
constexpr float kFanetTestNorthKm = 3.5f;      // northern tip, north of the point
constexpr float kFanetTestHalfWidthKm = 1.0f;  // half the east-west width at the widest
constexpr uint32_t kFanetTestLapMs = 12UL * 60UL * 1000UL;
// The path is sized so the test flight never goes faster than this.
constexpr float kFanetTestMaxSpeedKmh = 80.0f;
// Switches itself off after this long, so a forgotten test can't keep
// broadcasting a made-up position into a real flight.
constexpr uint32_t kFanetTestMaxRunMs = 60UL * 60UL * 1000UL;
constexpr float kFanetTestHeightAboveOwnM = 150.0f;
constexpr const char* kFanetTestMessage = "FANET test: 3.5 km N";

struct FanetTestPoint {
  double lat;
  double lon;
  float northKm;     // offset from the point, + = north
  float eastKm;      // offset from the point, + = east
  float headingDeg;  // compass track, 0..360
  float speedKmh;
};

// Where the simulated aircraft is `elapsedMs` after the test started. It
// starts at the southern tip heading east, then flies anticlockwise
// (seen from above): east side north, west side back south.
[[nodiscard]] FanetTestPoint fanetTestFlightPoint(double centerLat, double centerLon, uint32_t elapsedMs);

// True when the aircraft reached the northern tip somewhere in
// (prevElapsedMs, elapsedMs] -- once per lap, which is when the message goes out.
[[nodiscard]] bool fanetTestPassedNorthTip(uint32_t prevElapsedMs, uint32_t elapsedMs);

// The NMEA a GPS would send for one fix at `p`: a GGA and an RMC sentence,
// each ending in CR LF, with `altitudeM` above sea level and `utc` as the
// fix time. Reports 8 satellites at HDOP 1.0, good enough for the IGC
// recorder. Writes into `out` (NUL-terminated) and returns the length, or
// 0 if `outSize` is too small; kFanetTestNmeaMaxLen always fits.
constexpr size_t kFanetTestNmeaMaxLen = 192;
size_t formatFanetTestNmea(const FanetTestPoint& p, float altitudeM, time_t utc,
                           char* out, size_t outSize);
