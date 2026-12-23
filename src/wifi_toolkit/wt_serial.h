#pragma once

#include <SimpleCLI.h>

// Serial surface of the WiFi Toolkit, so the Windows application can drive
// the same radio the on-device finder uses:
//
//   wtscan                      scan nearby 2.4 GHz Wi-Fi APs (WT_AP lines)
//   wtclients [dwell] [chs]     count active clients per BSSID via promiscuous RX
//   wtwep <mac> <ch> [secs]     stream WEP-encrypted DATA frames for one BSSID
//   wtdeauthap <mac> <ch> [s]   targeted deauth of one AP BSSID on ch 1..13
//   wtfind <mac> [channel]      stream RSSI for one device until "brkfind"
//                               (while running: raw "wtbeep 0"/"wtbeep 1" mutes
//                               or enables the finder tone on the stick)
//   wtdevices [channel] [secs]  list every transmitter heard for a while
//   wtspectrum [sweeps]         nRF24 2.4 GHz activity across Wi-Fi ch 1..13
//   wtdeauth <channel> [secs]   deauth flood on a 2.4 GHz channel
//   wtinfo                      board, memory, API version and capabilities
//
// Output lines start with WT_ so the host can tell them from console noise.
void createWifiToolkitCommands(SimpleCLI *cli);
