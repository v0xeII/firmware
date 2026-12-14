// WiFi Toolkit -- menu entry, dashboard and history.
//
// This file is the only part of the module the rest of the firmware touches:
// main_menu.h declares one member and main_menu.cpp puts it in the menu list.
// Everything else is reached from here.

#include "wifi_toolkit.h"
#include "wt_finder.h"

#include <LittleFS.h>
#include <WiFi.h>
#include <globals.h>
#include <time.h>

#include "core/display.h"
#include "core/sd_functions.h"
#include "core/utils.h"
#include "modules/others/audio.h"

// Defined in core/sd_functions.cpp; upstream has no header declaration for it.
void closeLittleFS();

const String &WifiToolkitMenu::themePath() {
    static const String empty;
    return empty;
}

void WifiToolkitMenu::optionsMenu() {
    returnToMenu = false;
    options.clear();
    options.push_back({"Dashboard", wtDashboard});
    options.push_back({"Find Device", wtDeviceFinder});
    options.push_back({"History", wtHistory});
    addOptionToMainMenu();
    loopOptions(options, MENU_TYPE_SUBMENU, "WiFi Toolkit");
    options.clear();
}

void WifiToolkitMenu::drawIcon(float scale) {
    clearIconArea();
    int cx = iconCenterX;
    int cy = iconCenterY + (int)(scale * 6);
    int radius = (int)(scale * 5);

    // A Wi-Fi source, a few signal arcs and one loud dot: the same visual
    // language the stock Wi-Fi menu uses, so the entry reads as part of Bruce.
    tft.fillCircle(cx, cy, radius, bruceConfig.priColor);
    for (int ring = 1; ring <= 2; ring++) {
        int r = radius + (int)(scale * 12 * ring);
        tft.drawArc(cx, cy, r, r - (int)(scale * 3), 130, 230, bruceConfig.priColor, bruceConfig.bgColor);
    }
    tft.fillCircle(cx + (int)(scale * 22), cy - (int)(scale * 22), (int)(scale * 4), bruceConfig.priColor);
}

// ---------------------------------------------------------------------------
// History: one CSV line per finished finder session, on LittleFS.
// ---------------------------------------------------------------------------

static const char *WT_DIR = "/wifi_toolkit";
static const char *WT_HISTORY = "/wifi_toolkit/sessions.csv";
static const size_t WT_HISTORY_LIMIT = 64 * 1024; // keep rewrites of flash small

static String wtMacText(const uint8_t *mac) {
    char text[18];
    snprintf(text, sizeof(text), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
             mac[5]);
    return String(text);
}

// Keeps the file bounded by rotating it once. Flash has a finite number of
// erase cycles, so appending forever is not an option on this device.
static void wtHistoryRotateIfNeeded() {
    File file = LittleFS.open(WT_HISTORY, FILE_READ);
    if (!file) return;
    size_t size = file.size();
    file.close();
    if (size < WT_HISTORY_LIMIT) return;
    LittleFS.remove("/wifi_toolkit/sessions.old.csv");
    LittleFS.rename(WT_HISTORY, "/wifi_toolkit/sessions.old.csv");
}

void wtHistoryAppend(const uint8_t *mac, int minRssi, int avgRssi, int maxRssi, uint32_t seconds) {
    if (!setupLittleFS()) return;
    if (!LittleFS.exists(WT_DIR)) LittleFS.mkdir(WT_DIR);
    wtHistoryRotateIfNeeded();

    File file = LittleFS.open(WT_HISTORY, FILE_APPEND);
    if (file) {
        unsigned long stamp = clock_set ? (unsigned long)time(nullptr) : 0;
        file.printf("%lu,%s,%d,%d,%d,%lu\n", stamp, wtMacText(mac).c_str(), minRssi, avgRssi, maxRssi,
                    seconds);
        file.close();
    }

    // The same record goes out on the serial line so the Windows side can
    // collect it without mounting the device's filesystem.
    Serial.printf("WT_SESSION mac=%s min=%d avg=%d max=%d secs=%lu\n", wtMacText(mac).c_str(), minRssi,
                  avgRssi, maxRssi, seconds);
    closeLittleFS();
}

static String wtLastHistoryLine() {
    if (!setupLittleFS()) return "";
    File file = LittleFS.open(WT_HISTORY, FILE_READ);
    String last;
    if (file) {
        while (file.available()) {
            String line = file.readStringUntil('\n');
            if (line.length()) last = line;
        }
        file.close();
    }
    closeLittleFS();
    return last;
}

// ---------------------------------------------------------------------------
// Dashboard
// ---------------------------------------------------------------------------

void wtDashboard() {
    drawMainBorderWithTitle("Dashboard");
    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    padprintln("");
    padprintln("Battery: " + String(getBattery()) + "%");

#if defined(BOARD_HAS_PSRAM)
    padprintln("PSRAM free: " + String(ESP.getFreePsram() / 1024) + " KB");
#endif
    padprintln("Heap free: " + String(ESP.getFreeHeap() / 1024) + " KB");

    unsigned long uptime = millis() / 1000;
    char clock[16];
    snprintf(clock, sizeof(clock), "%02lu:%02lu:%02lu", uptime / 3600, (uptime / 60) % 60, uptime % 60);
    padprintln("Uptime: " + String(clock));

    if (WiFi.isConnected()) {
        padprintln("Wi-Fi: " + WiFi.SSID());
        padprintln("Signal: " + String(WiFi.RSSI()) + " dBm  ch" + String(WiFi.channel()));
    } else {
        padprintln("Wi-Fi: off");
    }
    padprintln("USB: serial");

    String last = wtLastHistoryLine();
    padprintln("Last: " + (last.length() ? last.substring(0, 22) : String("none")));

    padprintln("");
    padprintln("Press any key");
    while (!check(AnyKeyPress)) { delay(20); }
}

// ---------------------------------------------------------------------------
// History screen
// ---------------------------------------------------------------------------

void wtHistory() {
    if (!setupLittleFS()) {
        displayError("LittleFS not available", true);
        return;
    }
    File file = LittleFS.open(WT_HISTORY, FILE_READ);
    std::vector<String> lines;
    if (file) {
        while (file.available()) {
            String line = file.readStringUntil('\n');
            line.trim();
            if (line.length()) lines.push_back(line);
        }
        file.close();
    }
    closeLittleFS();

    drawMainBorderWithTitle("History");
    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    if (lines.empty()) {
        padprintln("");
        padprintln("No saved sessions yet.");
        padprintln("Run Find Device first.");
        padprintln("");
        padprintln("Press any key");
        while (!check(AnyKeyPress)) { delay(20); }
        return;
    }

    // Only what fits on 240x135: the newest entries, oldest first.
    size_t shown = lines.size() < 6 ? lines.size() : 6;
    padprintln("");
    for (size_t i = lines.size() - shown; i < lines.size(); i++) {
        // epoch,mac,min,avg,max,secs -> show "MAC  avg dBm  secs"
        int first = lines[i].indexOf(',');
        int second = first < 0 ? -1 : lines[i].indexOf(',', first + 1);
        int third = second < 0 ? -1 : lines[i].indexOf(',', second + 1);
        if (first < 0 || second < 0 || third < 0) continue;
        String mac = lines[i].substring(first + 1, second);
        String avg = lines[i].substring(third + 1, lines[i].indexOf(',', third + 1));
        padprintln(mac + " " + avg + "dBm");
    }
    padprintln("");
    padprintln("A: clear all   B: back");

    while (true) {
        if (check(EscPress) || check(PrevPress)) break;
        if (check(SelPress)) {
            setupLittleFS();
            LittleFS.remove(WT_HISTORY);
            closeLittleFS();
            displayInfo("History cleared", true);
            break;
        }
        delay(20);
    }
}
