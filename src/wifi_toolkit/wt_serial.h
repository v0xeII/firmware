#pragma once

#include <SimpleCLI.h>

// Serial surface of the WiFi Toolkit, so the Windows application can drive
// the same radio the on-device finder uses:
//
//   wtfind <mac> [channel]      stream RSSI for one device until "brkfind"
//   wtdevices [channel] [secs]  list every transmitter heard for a while
//   wtinfo                      board, memory and firmware facts
//
// Output lines start with WT_ so the host can tell them from console noise.
void createWifiToolkitCommands(SimpleCLI *cli);
