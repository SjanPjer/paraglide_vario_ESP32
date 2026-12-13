#include "FanetMessaging.h"
#include "settings.h"  // fanetMessagingEnabled
#include "menu.h"      // playFeedbackTone(), displayDirty
#include <string.h>
#include <Preferences.h>

// ---------------------------------------------------------------------------
// Preset messages
// ---------------------------------------------------------------------------
// Starter set covering common paragliding radio calls. No way to edit
// this from the device itself (no keyboard) -- change this array and
// reflash for different wording. Keep each one comfortably under
// FANET_MAX_MESSAGE_LEN (40) chars; all of these are well within that.
const char* const FANET_MESSAGE_PRESETS[] = {
  "Landing now",
  "Landed safely",
  "Thermal here",
  "Good lift here",
  "Sink here, be careful",
  "Heading to LZ",
  "All OK",
  "Need assistance"
};

const uint8_t FANET_MESSAGE_PRESET_COUNT =
  sizeof(FANET_MESSAGE_PRESETS) / sizeof(FANET_MESSAGE_PRESETS[0]);

// ---------------------------------------------------------------------------
// Sending
// ---------------------------------------------------------------------------

bool sendFanetMessagePreset(uint8_t index) {
  if (index >= FANET_MESSAGE_PRESET_COUNT) return false;
  if (!fanetMessagingEnabled) return false;
  if (!fanetRadioOK) return false;

  return fanet.sendMessageNow(FANET_MESSAGE_PRESETS[index]);
}

// ---------------------------------------------------------------------------
// Receiving
// ---------------------------------------------------------------------------

FanetMessageEvent lastFanetMessage = { false, { 0, 0 }, "", 0, false, 0 };

void onFanetMessageReceived(const FanetAddress& src, const FanetMessage& msg, float rssi, float snr) {
  if (!fanetMessagingEnabled) return;

  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();
  if ((uint32_t)(now - lastPrintMs) >= 1000UL) {
    lastPrintMs = now;
    Serial.printf("[FANET MSG] from %02X:%04X  \"%s\"  rssi=%.0f snr=%.1f\n",
                  src.manufacturer, src.id, msg.text, rssi, snr);
  }

  lastFanetMessage.valid = true;
  lastFanetMessage.src = src;
  strncpy(lastFanetMessage.text, msg.text, sizeof(lastFanetMessage.text) - 1);
  lastFanetMessage.text[sizeof(lastFanetMessage.text) - 1] = '\0';
  lastFanetMessage.receivedMs = millis();
  lastFanetMessage.shown = false;  // a new message gets its own full display window

  // One-shot alert -- a different pitch/pattern from the airspace entry
  // tone (900Hz/600ms) so the two are distinguishable by ear.
  static bool haveTone = false;
  static uint32_t lastToneMs = 0;
  if (!haveTone || (uint32_t)(millis() - lastToneMs) >= 3000UL) {
    lastToneMs = millis();
    haveTone = true;
    playFeedbackTone(1300.0f, 150);
  }

  displayDirty = true;  // draw the banner immediately rather than waiting for the next 1Hz tick
}

// ---------------------------------------------------------------------------
// Sender names
// ---------------------------------------------------------------------------

struct FanetNameEntry {
  bool valid;
  FanetAddress addr;
  char name[FANET_MAX_NAME_LEN + 1];
  uint32_t heardMs;
};

static FanetNameEntry fanetNames[FANET_NAME_TABLE_SIZE] = {};

static bool sameFanetAddress(const FanetAddress& a, const FanetAddress& b) {
  return a.manufacturer == b.manufacturer && a.id == b.id;
}

void onFanetNameReceived(const FanetAddress& src, const FanetName& name, float rssi, float snr) {
  (void)rssi;
  (void)snr;

  // A name of only spaces or control characters would leave the banner
  // with an empty "from", so the hex address is the better fallback.
  bool printable = false;
  for (const char* c = name.text; *c != '\0'; ++c) {
    if ((unsigned char)*c > ' ') {
      printable = true;
      break;
    }
  }
  if (!printable) return;

  FanetNameEntry* slot = nullptr;
  for (uint8_t i = 0; i < FANET_NAME_TABLE_SIZE; ++i) {
    if (fanetNames[i].valid && sameFanetAddress(fanetNames[i].addr, src)) {
      slot = &fanetNames[i];
      break;
    }
  }
  if (slot == nullptr) {
    // Free slot first, otherwise the one heard longest ago.
    slot = &fanetNames[0];
    for (uint8_t i = 0; i < FANET_NAME_TABLE_SIZE; ++i) {
      if (!fanetNames[i].valid) {
        slot = &fanetNames[i];
        break;
      }
      if ((uint32_t)(millis() - fanetNames[i].heardMs) >
          (uint32_t)(millis() - slot->heardMs)) {
        slot = &fanetNames[i];
      }
    }
  }

  slot->valid = true;
  slot->addr = src;
  strncpy(slot->name, name.text, sizeof(slot->name) - 1);
  slot->name[sizeof(slot->name) - 1] = '\0';
  slot->heardMs = millis();
}

const char* fanetNameFor(const FanetAddress& src) {
  for (uint8_t i = 0; i < FANET_NAME_TABLE_SIZE; ++i) {
    if (fanetNames[i].valid && sameFanetAddress(fanetNames[i].addr, src)) {
      return fanetNames[i].name;
    }
  }
  return nullptr;
}

// ---------------------------------------------------------------------------
// Own pilot name
// ---------------------------------------------------------------------------

#define FANET_NAME_NVS_NAMESPACE "fanetname"
#define FANET_NAME_NVS_KEY "name"

// Retry delay when the radio is busy: random, so two devices that keep
// colliding drift apart -- same idea as FanetStack::update()'s backoff.
#define FANET_NAME_RETRY_MIN_MS 300L
#define FANET_NAME_RETRY_MAX_MS 900L

// Wait after start-up before the first broadcast, so it doesn't land on
// top of the first tracking beacon.
#define FANET_NAME_FIRST_DELAY_MS 3000UL

static portMUX_TYPE pilotNameMux = portMUX_INITIALIZER_UNLOCKED;
static char pilotName[FANET_MAX_NAME_LEN + 1] = "";
static volatile bool pilotNameChanged = false;  // send soon, set from either core

// Trims spaces off both ends of in and checks the rest. On success out
// holds the cleaned-up name.
static bool cleanPilotName(const char* in, char* out, size_t outLen) {
  if (in == nullptr) return false;
  while (*in == ' ') ++in;
  size_t len = strlen(in);
  while (len > 0 && in[len - 1] == ' ') --len;
  if (len > FANET_MAX_NAME_LEN || len >= outLen) return false;
  for (size_t i = 0; i < len; ++i) {
    const unsigned char c = (unsigned char)in[i];
    if (c < 0x20 || c > 0x7E) return false;
  }
  memcpy(out, in, len);
  out[len] = '\0';
  return true;
}

void loadFanetPilotName() {
  Preferences prefs;
  prefs.begin(FANET_NAME_NVS_NAMESPACE, /*readOnly=*/true);
  String stored = prefs.getString(FANET_NAME_NVS_KEY, "");
  prefs.end();

  char cleaned[FANET_MAX_NAME_LEN + 1];
  if (!cleanPilotName(stored.c_str(), cleaned, sizeof(cleaned))) cleaned[0] = '\0';

  portENTER_CRITICAL(&pilotNameMux);
  strcpy(pilotName, cleaned);
  portEXIT_CRITICAL(&pilotNameMux);
  if (cleaned[0] != '\0') Serial.printf("[FANET] Pilot name '%s'\n", cleaned);
}

bool setFanetPilotName(const char* name) {
  char cleaned[FANET_MAX_NAME_LEN + 1];
  if (!cleanPilotName(name, cleaned, sizeof(cleaned))) return false;

  Preferences prefs;
  prefs.begin(FANET_NAME_NVS_NAMESPACE, /*readOnly=*/false);
  if (cleaned[0] == '\0') {
    prefs.remove(FANET_NAME_NVS_KEY);
  } else {
    prefs.putString(FANET_NAME_NVS_KEY, cleaned);
  }
  prefs.end();

  portENTER_CRITICAL(&pilotNameMux);
  strcpy(pilotName, cleaned);
  portEXIT_CRITICAL(&pilotNameMux);
  pilotNameChanged = true;

  Serial.printf("[FANET] Pilot name set to '%s'\n", cleaned);
  return true;
}

void getFanetPilotName(char* out, size_t outLen) {
  if (out == nullptr || outLen == 0) return;
  portENTER_CRITICAL(&pilotNameMux);
  strlcpy(out, pilotName, outLen);
  portEXIT_CRITICAL(&pilotNameMux);
}

void updateFanetNameBeacon() {
  static bool started = false;
  static uint32_t nextSendMs = 0;

  const uint32_t now = millis();
  if (!started) {
    started = true;
    nextSendMs = now + FANET_NAME_FIRST_DELAY_MS;
  }
  if (pilotNameChanged) {
    pilotNameChanged = false;
    nextSendMs = now;
  }
  if ((int32_t)(now - nextSendMs) < 0) return;

  char name[FANET_MAX_NAME_LEN + 1];
  getFanetPilotName(name, sizeof(name));
  if (name[0] == '\0') {
    nextSendMs = now + FANET_NAME_BEACON_INTERVAL_MS;  // look again later
    return;
  }

  if (fanet.sendNameNow(name)) {
    nextSendMs = now + FANET_NAME_BEACON_INTERVAL_MS;
  } else {
    nextSendMs = now + (uint32_t)random(FANET_NAME_RETRY_MIN_MS, FANET_NAME_RETRY_MAX_MS + 1);
  }
}
