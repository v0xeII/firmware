#pragma once

#include <MenuItemInterface.h>

// WiFi Toolkit -- isolated diagnostic application for Bruce.
//
// Everything in this module lives under src/wifi_toolkit/ and is reachable
// through a single menu entry. It is compiled out with -DWIFI_TOOLKIT_DISABLED,
// which is the only switch the rest of the firmware knows about.

class WifiToolkitMenu : public MenuItemInterface {
public:
    WifiToolkitMenu() : MenuItemInterface("WiFi Toolkit") {}

    void optionsMenu(void) override;
    void drawIcon(float scale) override;
    bool hasTheme() override { return false; }
    const String &themePath() override;
};

// Screens, each implemented next to its own concern.
void wtDashboard();     // battery, memory, uptime, link state
void wtDeviceFinder();  // RSSI "hot / cold" finder with sound
void wtHistory();       // saved finder sessions

// One finished finder session: appended to LittleFS and printed on serial.
void wtHistoryAppend(const uint8_t *mac, int minRssi, int avgRssi, int maxRssi, uint32_t seconds);
