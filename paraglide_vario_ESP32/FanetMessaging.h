#ifndef FANET_MESSAGING_H
#define FANET_MESSAGING_H

#include <Arduino.h>
#include "Fanet.h"  // FanetStack, FanetAddress, FanetMessage, FANET_MAX_MESSAGE_LEN

// =====================================================
// FanetMessaging
// -----------------------------------------------------
// Application layer on top of FANET Message (type 3) packets -- see
// Fanet.h/.cpp for the protocol-level encode/decode (broadcast only;
// see Fanet.h's FanetMessage comment for why). This file owns:
//
//   - The preset message list. The hardware has a single button and no
//     keyboard, so sending is always "pick one of these", never
//     freeform text -- see FANET_MESSAGE_PRESETS below. There's no way
//     to edit the list from the device itself; change the array in
//     FanetMessaging.cpp and reflash if you want different wording.
//
//   - Receiving: onFanetMessageReceived() is registered with
//     fanet.onMessage() wherever FANET gets initialised (main .ino --
//     see setup() and setFanetEnabled()). It records the latest message
//     into lastFanetMessage so drawFanetMessageBanner() (DrawPages.cpp)
//     can show it, and plays a one-shot alert tone. Only the single
//     most recent message is kept -- no history, no persistence.
//
//   - Names: onFanetNameReceived() is registered with fanet.onName()
//     next to onMessage(). It remembers the latest name per sender in a
//     small table so the banner can say who a message is from instead of
//     a hex address -- see fanetNameFor().
//
//   - Own name: the pilot name typed on the Vario-Setup page
//     (WifiSetup.cpp) is stored here and broadcast as a FANET Name packet
//     by updateFanetNameBeacon(), so other devices show it instead of
//     this vario's address.
//
//   - Sending: sendFanetMessagePreset(), called from the menu (FANET
//     Messaging, menu.cpp).
//
// Everything here is gated on fanetMessagingEnabled (settings.h,
// persisted like the FANET/WiFi on-off toggles) -- OFF means
// sendFanetMessagePreset() always fails and onFanetMessageReceived()
// ignores incoming messages entirely (no banner, no tone), same as
// FANET itself being off.
//
// No mutex anywhere in here: onFanetMessageReceived() runs inside
// fanet.update(), and drawFanetMessageBanner() runs inside
// drawDashboard() -- both are only ever called from loop() on Core 1,
// so they can never run concurrently. Same reasoning as FanetContact in
// DrawPages.h.
// =====================================================

// -----------------------------------------------------
// Preset messages
// -----------------------------------------------------
extern const char* const FANET_MESSAGE_PRESETS[];
extern const uint8_t FANET_MESSAGE_PRESET_COUNT;

// Broadcasts FANET_MESSAGE_PRESETS[index]. Returns false (does nothing)
// if index is out of range, fanetMessagingEnabled is false, FANET
// itself isn't up (fanetRadioOK), or the underlying radio send fails
// (channel busy, TX already in flight -- see Sx126xLink::send()). A
// single attempt -- no queue, no automatic retry; the menu gives the
// pilot immediate tone feedback either way so they know whether to
// just press the button again.
bool sendFanetMessagePreset(uint8_t index);

// -----------------------------------------------------
// Receiving
// -----------------------------------------------------

// How long a received message's banner stays on screen -- counted from
// the first time it is actually drawn, not from when it arrived, so a
// message that comes in while the menu is open (or while an airspace
// warning holds the banner slot) is still shown in full afterwards.
// See drawFanetMessageBanner(), DrawPages.cpp.
#define FANET_MESSAGE_BANNER_MS (10UL * 1000UL)

// A message that still hasn't been shown this long after arriving is
// dropped instead -- "Thermal here" means little half an hour later.
#define FANET_MESSAGE_MAX_WAIT_MS (5UL * 60UL * 1000UL)

struct FanetMessageEvent {
  bool valid;
  FanetAddress src;
  char text[FANET_MAX_MESSAGE_LEN + 1];
  unsigned long receivedMs;
  bool shown;              // drawn at least once
  unsigned long shownMs;   // when it was first drawn (valid once shown)
};

// The single most recently received message (if any) -- read directly
// by drawFanetMessageBanner() (DrawPages.cpp), no snapshot/getter
// needed; see the no-mutex-needed reasoning above.
extern FanetMessageEvent lastFanetMessage;

// Registered with fanet.onMessage() -- matches FanetMessageCallback's
// signature (Fanet.h).
void onFanetMessageReceived(const FanetAddress& src, const FanetMessage& msg, float rssi, float snr);

// -----------------------------------------------------
// Sender names
// -----------------------------------------------------

// How many senders' names are remembered. When full, the name heard
// longest ago is replaced.
#define FANET_NAME_TABLE_SIZE 16

// Registered with fanet.onName() -- matches FanetNameCallback's
// signature (Fanet.h). Names are kept whether or not messaging is
// enabled, so they're already known if it's switched on later.
void onFanetNameReceived(const FanetAddress& src, const FanetName& name, float rssi, float snr);

// The last name heard from src, or nullptr if none has been heard yet.
// The pointer stays valid until the next onFanetNameReceived() call.
const char* fanetNameFor(const FanetAddress& src);

// -----------------------------------------------------
// Own pilot name
// -----------------------------------------------------
//
// Set from the Vario-Setup page, which runs in its own task on Core 0,
// and read on Core 1 -- so unlike everything else in this file the name
// is guarded by a critical section. Kept in NVS under its own namespace
// (not saveSettings()'s), so Core 0 never touches the settings
// Preferences object.

// How often the name goes out once set. Other FANET devices send theirs
// every few minutes too; a receiver that has just met us waits at most
// this long to learn it.
#define FANET_NAME_BEACON_INTERVAL_MS (4UL * 60UL * 1000UL)

// Reads the stored name from NVS. Call once from setup().
void loadFanetPilotName();

// Stores name (leading/trailing spaces removed) and broadcasts it soon.
// Empty clears it, and stops the broadcasts. Returns false, changing
// nothing, if it is longer than FANET_MAX_NAME_LEN or has characters
// other than printable ASCII (the display font and other devices may
// not show anything else). Safe to call from either core.
bool setFanetPilotName(const char* name);

// Copies the current name ("" if none) into out.
void getFanetPilotName(char* out, size_t outLen);

// Call every loop() pass next to fanet.update(), while FANET is up.
// Sends the name shortly after start-up, right after it changes, and
// every FANET_NAME_BEACON_INTERVAL_MS after that.
void updateFanetNameBeacon();

// -----------------------------------------------------
// .ino-owned globals this file needs (defined in the main .ino).
// -----------------------------------------------------
extern FanetStack fanet;
extern bool fanetRadioOK;

#endif  // FANET_MESSAGING_H
