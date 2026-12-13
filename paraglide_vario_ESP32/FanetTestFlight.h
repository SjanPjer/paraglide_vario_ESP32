#pragma once
// FanetTestFlight -- the path of the simulated FANET aircraft that
// Connections > FANET Test broadcasts, so two devices can test FANET
// against each other on the ground.
//
// The path is an ellipse stretched north-south around the default position
// (defaultGpsLat/Lon, settings.h): its southern tip is 2 km south of the
// point, it passes 1.5 km east and west of it, and its northern tip is
// 10 km north. A text message goes out at the northern tip. One lap takes
// kFanetTestLapMs, which keeps the speed within what a FANET tracking
// packet can carry (317 km/h).
//
// The pure geometry lives here so it can be tested on the host; the radio
// side (beacons, message, on/off) is in FanetHandlers.cpp.
#include <Arduino.h>

constexpr float kFanetTestSouthKm = 2.0f;      // southern tip, south of the point
constexpr float kFanetTestNorthKm = 10.0f;     // northern tip, north of the point
constexpr float kFanetTestHalfWidthKm = 2.0f;  // half the east-west width at the widest
constexpr uint32_t kFanetTestLapMs = 12UL * 60UL * 1000UL;
// Switches itself off after this long, so a forgotten test can't keep
// broadcasting a made-up position into a real flight.
constexpr uint32_t kFanetTestMaxRunMs = 60UL * 60UL * 1000UL;
constexpr float kFanetTestHeightAboveOwnM = 150.0f;
constexpr const char* kFanetTestMessage = "FANET test: 10 km N";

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
