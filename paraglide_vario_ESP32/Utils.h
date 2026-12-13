#pragma once
// Utils -- stateless helpers (geo math, compass text, I2C probe). No state.
#include <Arduino.h>

float deg2rad(float deg);
float rad2deg(float rad);
float getBearing(float lat1, float lon1, float lat2, float lon2);
float getDistanceKM(float lat1, float lon1, float lat2, float lon2);
const char* getCompassDirection(float heading);
bool i2cDevicePresent(uint8_t addr);

// This device's 16-bit FANET ID: the last two bytes of its MAC address
// (ESP.getEfuseMac(), which holds MAC byte 0 in its lowest 8 bits), so it
// reads as the MAC's last four hex digits. 0x0000 and 0xFFFF are kept
// clear of, as FANET treats all-zero/all-one addresses specially.
uint16_t fanetIdFromMac(uint64_t efuseMac);
