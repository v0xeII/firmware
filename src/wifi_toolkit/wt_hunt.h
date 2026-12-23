#pragma once

#include <Arduino.h>
#include <stdint.h>

// Autonomous channel-hopping PMKID/handshake collector across 2.4 GHz ch 1..13.
// Emits WT_HUNT / WT_HUNT_END progress over Serial, listens for `brkhunt` or
// EscPress to stop cleanly, and saves captures into /BrucePCAP/handshakes/.
bool wtHuntRun(uint16_t seconds, bool activePmkidProbe = true);
