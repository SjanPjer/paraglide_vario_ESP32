#pragma once
// FanetHandlers -- FANET radio/stack objects, live contact tables and the
// tracking/weather receive callbacks. Radio bring-up in setup() and the
// per-loop position feed stay inline in the .ino.
#include <Arduino.h>
#include "Sx126xLink.h"
#include "Fanet.h"
#include "DrawPages.h"  // FanetContact, FanetWeatherStation, MAX_FANET_*
#include "FanetTestFlight.h"  // kFanetTestNmeaMaxLen

#define FANET_BEACON_INTERVAL_MS 5000UL

extern Sx126xLink fanetRadio;
extern bool fanetRadioOK;
extern FanetAddress myFanetAddress;
extern FanetStack fanet;
extern FanetContact fanetContacts[MAX_FANET_CONTACTS];
extern FanetWeatherStation fanetWeatherStations[MAX_FANET_WEATHER_STATIONS];

void onFanetTracking(const FanetAddress& src, const FanetTracking& pkt,
                     float rssi, float snr);
void onFanetWeather(const FanetAddress& src, const FanetWeather& pkt,
                    float rssi, float snr);
void setFanetEnabled(bool enabled);
// Gives this device its own FANET address (ID from the MAC address, see
// fanetIdFromMac()) so two of these varios can tell each other apart.
// Call once in setup(), before the radio is brought up.
void initFanetAddress();

// =====================================================
// FANET TEST (Connections > FANET Test)
// Broadcasts a simulated paraglider flying the FanetTestFlight.h ellipse
// around the default position, instead of this device's own position, plus
// a text message at the northern tip -- so a second device can check
// traffic, distances and messages. The device flies the same path itself:
// loop() feeds fanetTestFlightGpsNmea() into `gps` in place of the real
// receiver (GpsActiveSource::Simulated), so the pages, wind estimate and
// IGC recorder (which records it) follow the test flight, 150 m above this
// device's own altitude. Never persisted: always off at boot,
// and it switches itself off after kFanetTestMaxRunMs or when FANET is
// switched off. Beacons go out with online tracking off, so ground
// stations shouldn't forward the made-up track to live-tracking sites.
// =====================================================
[[nodiscard]] bool fanetTestFlightActive();
// Refuses to start (returns false) unless the FANET radio is up and on.
bool setFanetTestFlightActive(bool active);
// Call every loop() pass before fanet.update(). Feeds the simulated
// position and sends the message when due. Returns true while the test is
// running, in which case the caller must not feed the real position.
bool updateFanetTestFlight(int32_t ownAltitudeM);
// Call every loop() pass while the test runs. Once a second, writes the GGA
// and RMC sentences for where the test flight is now into `out` (at least
// kFanetTestNmeaMaxLen bytes) and returns their length; otherwise, or when
// the test is off, returns 0. ownAltitudeM must not come from `gps`, which
// this feeds.
size_t fanetTestFlightGpsNmea(float ownAltitudeM, char* out, size_t outSize);
// Simulated aircraft's offset north of the default position (km), for the menu.
[[nodiscard]] float fanetTestFlightNorthKm();
