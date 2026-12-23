#pragma once

#include <Arduino.h>

// 2.4 GHz band activity from an nRF24 and deauth of the busiest Wi-Fi channel.
//
// The nRF24 has no 802.11 receiver: it only exposes the RPD carrier-detect bit
// per 1 MHz RF channel (2400..2479 MHz). Sweeping those 80 bins and folding
// them onto the Wi-Fi channels 1..13 gives a coarse activity estimate, not a
// calibrated dBm spectrum and not decoded frames. Channel 14 (2484 MHz centre)
// lies outside the sweep and is not reported.

#define WT_SPECTRUM_WIFI_CHANNELS 13

// Fills levels[0..12] with 0..100 energy estimates for Wi-Fi channels 1..13.
// Returns false when no nRF24 answers on SPI.
bool wtSpectrumScan(uint8_t levels[WT_SPECTRUM_WIFI_CHANNELS], int sweeps = 12);

// 1..13: strongest channel, or 0 when every level is zero.
int wtSpectrumBusiest(const uint8_t levels[WT_SPECTRUM_WIFI_CHANNELS]);

// Broadcast deauthentication flood on one 2.4 GHz channel (1..13) for
// `seconds`. Targets the access points found on that channel; when a scan
// finds none, only broadcast-BSSID deauth frames go out. outFrames receives
// frames handed to the driver; returns false when the radio could not be
// brought up on that channel.
bool wtDeauthChannel(uint8_t channel, uint16_t seconds, unsigned long &outFrames);

// Targeted broadcast deauthentication for one specific access point BSSID
// on a 2.4 GHz channel (1..13) for `seconds`.
bool wtDeauthTarget(const uint8_t bssid[6], uint8_t channel, uint16_t seconds, unsigned long &outFrames);

// On-device bars, re-scanning as it goes. Sel deauths the busiest channel,
// Esc leaves.
void wtSpectrumScreen();
