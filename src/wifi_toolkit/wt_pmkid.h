#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

// Locate the 802.2 LLC/SNAP EAPOL header (AA AA 03 00 00 00 88 8E) inside an
// 802.11 data frame. Returns 24 (non-QoS), 26 (QoS), or -1 if not EAPOL.
int wtEapolLlcOffset(const uint8_t *payload, int len);

// True if the 802.11 EAPOL-Key Message 1 frame carries a non-zero IEEE 802.11i
// PMKID KDE (tag 0xDD, len >= 0x14, OUI 00:0F:AC, data type 0x04, 16-byte PMKID).
// Pure function: zero heap allocation, safe in Wi-Fi RX callback.
bool wtHasEapolPmkid(const uint8_t *payload, int len);

// Send a minimal clientless PMKID trigger (Open System Auth Req + Assoc Req)
// to `bssid` using WIFI_IF_STA's hardware MAC so the ESP32 baseband ACKs the
// AP's responses and elicits EAPOL M1 (with PMKID) while promiscuous mode stays
// active. Extracts exact SSID and RSN IEs from `beaconFrame` when provided,
// falling back to `fallbackSsid` and a standard WPA2-PSK CCMP RSN IE.
bool wtSendPmkidProbe(const uint8_t bssid[6], const char *fallbackSsid,
                      const uint8_t *beaconFrame = nullptr, size_t beaconLen = 0);
