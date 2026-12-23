#pragma once

#include <Arduino.h>

// Device finder: passively collects transmitters heard on one channel and
// turns their RSSI into a "hot / cold" tone, like a metal detector.
//
// The listener is shared with the serial commands (wt_serial.cpp), so the
// Windows application can drive the same radio without a second implementation.

struct WtDevice {
    uint8_t mac[6];
    int8_t rssi;
    int8_t peak;
    uint8_t channel;
    uint16_t frames;
    uint32_t lastSeen;
};

// Upper bound of the live table; also the buffer size callers of wtSnapshot need.
#define WT_MAX_DEVICES 32

String wtMacText(const uint8_t *mac);

// Parks the radio on one channel and starts collecting transmitters.
bool wtListenStart(uint8_t channel);
void wtListenStop();

// A consistent copy of the live table, stale entries removed.
int wtSnapshot(WtDevice *out, int max);

// Smoothed RSSI for one MAC; false when it has not been heard recently.
bool wtRssiOf(const uint8_t *mac, int &rssi);

void wtDeviceFinder();
