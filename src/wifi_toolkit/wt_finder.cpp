// Device finder: the "metal detector" for Wi-Fi devices.
//
// Pick a network, the radio is parked on its channel, every transmitter heard
// there is listed with its RSSI, and tracking one device turns the RSSI into a
// beep rate: near is fast and high, far is slow and low. Everything runs on the
// stick itself -- no cable, no PC -- which is the whole point of the mode.

#include "wt_finder.h"
#include "wifi_toolkit.h"

#include <WiFi.h>
#include <algorithm>
#include <esp_wifi.h>
#include <globals.h>
#include <nvs_flash.h>

#include "core/display.h"
#include "core/wifi/wifi_common.h"
#include "modules/others/audio.h"

#define WT_STALE_MS 20000  // a device not heard for this long leaves the list
#define WT_FRESH_MS 2000   // RSSI older than this is not used for the tone
#define WT_LIST_ROWS 5

static WtDevice s_devices[WT_MAX_DEVICES];
static volatile int s_deviceCount = 0;
static volatile bool s_listening = false;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

String wtMacText(const uint8_t *mac) {
    char text[18];
    snprintf(text, sizeof(text), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
             mac[5]);
    return String(text);
}

// Runs in the Wi-Fi task: no String, no display, no sound -- only the table.
static void wtRxCallback(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (!s_listening) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.sig_len < 24) return;

    const uint8_t *frame = pkt->payload;
    uint16_t fc = frame[0] | (frame[1] << 8);
    uint8_t ftype = (fc >> 2) & 0x03;
    if (ftype == 1) return; // control frames carry no identity worth listing

    const uint8_t *src = frame + 10;               // addr2: transmitter
    if (ftype == 2 && (fc & 0x0200)) src = frame + 16; // FromDS: addr3 is the source
    if (src[0] & 0x01) return;                     // group addresses are not devices

    int8_t rssi = pkt->rx_ctrl.rssi;
    uint8_t channel = pkt->rx_ctrl.channel;

    portENTER_CRITICAL(&s_mux);
    int count = s_deviceCount;
    int slot = -1;
    for (int i = 0; i < count; i++) {
        if (memcmp(s_devices[i].mac, src, 6) == 0) {
            slot = i;
            break;
        }
    }
    if (slot < 0 && count < WT_MAX_DEVICES) {
        slot = count;
        memcpy(s_devices[slot].mac, src, 6);
        s_devices[slot].rssi = rssi;
        s_devices[slot].peak = rssi;
        s_devices[slot].frames = 0;
        s_deviceCount = count + 1;
    }
    if (slot >= 0) {
        WtDevice &d = s_devices[slot];
        // Smooth value: one frame's RSSI jumps by several dBm on its own.
        d.rssi = d.frames ? (int8_t)((d.rssi * 3 + rssi) / 4) : rssi;
        if (rssi > d.peak) d.peak = rssi;
        d.channel = channel;
        if (d.frames < 0xFFFF) d.frames++;
        d.lastSeen = millis();
    }
    portEXIT_CRITICAL(&s_mux);
}

// Radio bring-up copied from the stock Channel Analyzer (channel_analyzer.cpp):
// raw esp_wifi_init with WIFI_STORAGE_RAM, tolerating an already initialised
// driver. Going through the Arduino WiFi layer or de-initialising the driver
// afterwards left the stick without a channel or wedged the console task.
static void wtRadioBegin() {
    ensureWifiPlatform();
    nvs_flash_init();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK && err != ESP_ERR_WIFI_INIT_STATE)
        Serial.printf("[wt] wifi_init: %s\n", esp_err_to_name(err));
    esp_wifi_set_storage(WIFI_STORAGE_RAM);

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) Serial.printf("[wt] wifi mode: %s\n", esp_err_to_name(err));
    err = esp_wifi_start();
    if (err != ESP_OK && err != ESP_ERR_WIFI_INIT_STATE)
        Serial.printf("[wt] wifi start: %s\n", esp_err_to_name(err));

    // A boot-time auto-connect keeps the station busy and blocks set_channel.
    esp_wifi_disconnect();
    // Allow channels 12-13 (RU domain) so wtfind/wtdevices work across the full 2.4 GHz band.
    wifiAllowFull24GHzBand();
}

bool wtListenStart(uint8_t channel) {
    wtRadioBegin();

    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(nullptr);

    portENTER_CRITICAL(&s_mux);
    s_deviceCount = 0; // every session starts with a clean table
    portEXIT_CRITICAL(&s_mux);

    wifi_promiscuous_filter_t filter = {};
    filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
    esp_err_t err = esp_wifi_set_promiscuous_filter(&filter);
    if (err != ESP_OK) { Serial.printf("[wt] promisc filter: %s\n", esp_err_to_name(err)); }
    esp_wifi_set_promiscuous_rx_cb(wtRxCallback);

    // Promiscuous mode first: stock modules switch it on before the channel.
    err = esp_wifi_set_promiscuous(true);
    if (err != ESP_OK) {
        Serial.printf("[wt] promisc on: %s\n", esp_err_to_name(err));
        esp_wifi_set_promiscuous_rx_cb(nullptr);
        return false;
    }
    err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) {
        Serial.printf("[wt] set_channel %u: %s\n", channel, esp_err_to_name(err));
        esp_wifi_set_promiscuous(false);
        esp_wifi_set_promiscuous_rx_cb(nullptr);
        return false;
    }
    s_listening = true;
    return true;
}

void wtListenStop() {
    s_listening = false;
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(nullptr);
    esp_wifi_stop();
}

// One consistent copy of the table for the UI, without stale entries. Stale
// entries are dropped from the shared table too: it is a fixed array, and
// keeping forgotten devices would eventually leave no slot for a real one.
int wtSnapshot(WtDevice *out, int max) {
    portENTER_CRITICAL(&s_mux);
    uint32_t now = millis();
    int kept = 0;
    for (int i = 0; i < s_deviceCount; i++) {
        if (now - s_devices[i].lastSeen > WT_STALE_MS) continue;
        s_devices[kept++] = s_devices[i];
    }
    s_deviceCount = kept;
    if (kept > max) kept = max;
    for (int i = 0; i < kept; i++) out[i] = s_devices[i];
    portEXIT_CRITICAL(&s_mux);
    return kept;
}

bool wtRssiOf(const uint8_t *mac, int &rssi) {
    bool fresh = false;
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < s_deviceCount; i++) {
        if (memcmp(s_devices[i].mac, mac, 6) == 0) {
            rssi = s_devices[i].rssi;
            fresh = millis() - s_devices[i].lastSeen <= WT_FRESH_MS;
            break;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    return fresh;
}

static uint16_t wtSignalColor(int rssi) {
    if (rssi >= -55) return TFT_GREEN;
    if (rssi >= -67) return TFT_GREENYELLOW;
    if (rssi >= -75) return TFT_YELLOW;
    if (rssi >= -85) return TFT_ORANGE;
    return TFT_RED;
}

static void wtDrawDeviceList(const WtDevice *list, int count, int sel, const String &net, uint8_t channel) {
    drawMainBorderWithTitle("Devices ch" + String(channel));
    tft.setTextSize(FP);
    if (count == 0) {
        tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
        tft.setCursor(8, 44);
        tft.print("Listening...");
        tft.setCursor(8, 60);
        tft.print("Nothing heard yet.");
    }

    int first = 0;
    if (sel >= WT_LIST_ROWS) first = sel - WT_LIST_ROWS + 1;
    for (int row = 0; row < WT_LIST_ROWS && first + row < count; row++) {
        int index = first + row;
        const WtDevice &d = list[index];
        int y = 34 + row * 17;
        bool selected = index == sel;
        if (selected) {
            tft.fillRoundRect(4, y - 2, tftWidth - 8, 16, 2, bruceConfig.priColor);
        }
        uint16_t fg = selected ? bruceConfig.bgColor : bruceConfig.priColor;
        tft.setTextColor(fg, selected ? bruceConfig.priColor : bruceConfig.bgColor);
        tft.setCursor(8, y);
        tft.print(wtMacText(d.mac));
        String right = String(d.rssi) + "dBm";
        tft.setCursor(tftWidth - 8 - right.length() * LW * FP, y);
        tft.print(right);
    }

    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    tft.setCursor(4, tftHeight - 12);
    tft.print("A: track   B: back");
    (void)net;
}

static void wtDrawFinder(const uint8_t *mac, int rssi, bool fresh, int minR, int avgR, int maxR,
                         bool sound) {
    drawMainBorderWithTitle("Signal Finder");

    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    tft.setTextSize(FP);
    tft.drawCentreString(wtMacText(mac), tftWidth / 2, 33, 1);

    tft.setTextSize(3);
    tft.setTextColor(fresh ? wtSignalColor(rssi) : bruceConfig.priColor, bruceConfig.bgColor);
    String big = fresh ? String(rssi) + " dBm" : String("-- dBm");
    tft.drawCentreString(big, tftWidth / 2, 48, 1);

    int barX = 18;
    int barW = tftWidth - 2 * barX;
    int barY = 82;
    int fill = fresh ? map(constrain(rssi, -95, -35), -95, -35, 0, barW) : 0;
    tft.drawRect(barX, barY, barW, 12, bruceConfig.priColor);
    if (fill > 0) tft.fillRect(barX + 1, barY + 1, fill - 1, 10, wtSignalColor(rssi));

    tft.setTextSize(FP);
    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    tft.setCursor(6, 99);
    tft.printf("min %d  avg %d  max %d", minR, avgR, maxR);

    tft.setCursor(4, tftHeight - 12);
    tft.print(sound ? "Sound ON  (A)  B: back" : "Sound OFF (A)  B: back");
}

static void wtTrackDevice(const uint8_t *mac) {
    int minR = 127, maxR = -127;
    long sum = 0;
    int samples = 0;
    int shown = 0;
    bool haveShown = false;
    bool sound = bruceConfig.soundEnabled;
    unsigned long started = millis();
    unsigned long lastBeep = 0;
    int lastDrawn = 127;

    while (true) {
        int rssi = 0;
        bool fresh = wtRssiOf(mac, rssi);
        if (fresh) {
            shown = rssi;
            haveShown = true;
            if (rssi < minR) minR = rssi;
            if (rssi > maxR) maxR = rssi;
            sum += rssi;
            samples++;

            if (sound) {
                int prox = map(constrain(rssi, -95, -35), -95, -35, 0, 100);
                unsigned long interval = map(prox, 0, 100, 1200, 80);
                unsigned int freq = map(prox, 0, 100, 300, 2000);
                if (lastBeep == 0 || millis() - lastBeep >= interval) {
                    _tone(freq, 30);
                    lastBeep = millis();
                }
            }
        }

        int drawValue = fresh ? shown : 127;
        if (drawValue != lastDrawn) {
            int avg = samples ? (int)(sum / samples) : 0;
            wtDrawFinder(mac, shown, fresh, minR == 127 ? 0 : minR, avg, maxR == -127 ? 0 : maxR, sound);
            lastDrawn = drawValue;
        }

        if (check(SelPress)) {
            sound = !sound;
            if (!bruceConfig.soundEnabled) displayInfo("Sound is off in Bruce Config", false);
            lastDrawn = 127;
        }
        if (check(PrevPress) || check(EscPress)) break;
        delay(15);
    }

    int avg = samples ? (int)(sum / samples) : 0;
    wtHistoryAppend(mac, minR == 127 ? 0 : minR, avg, maxR == -127 ? 0 : maxR,
                    (millis() - started) / 1000);
    (void)haveShown;
}

#define WT_SCAN_MAX 24
static wifi_ap_record_t s_scan[WT_SCAN_MAX];

// Network listing through the same raw driver the listener uses: mixing in the
// Arduino WiFi layer after a raw session initialised the driver makes its
// mode() fail with ESP_ERR_WIFI_INIT_STATE.
static int wtScanNetworks() {
    wifi_scan_config_t scan = {};
    scan.show_hidden = true;
    if (esp_wifi_scan_start(&scan, true) != ESP_OK) return 0;
    uint16_t count = 0;
    esp_wifi_scan_get_ap_num(&count);
    if (count > WT_SCAN_MAX) count = WT_SCAN_MAX;
    if (esp_wifi_scan_get_ap_records(&count, s_scan) != ESP_OK) count = 0;
    esp_wifi_clear_ap_list();
    return (int)count;
}

void wtDeviceFinder() {
    drawMainBorderWithTitle("Wi-Fi networks");
    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    padprintln("");
    padprintln("Scanning...");
    wtRadioBegin();
    int found = wtScanNetworks();

    if (found <= 0) {
        displayInfo("No networks found", true);
        return;
    }

    std::vector<Option> nets;
    int picked = -1;
    for (int i = 0; i < found; i++) {
        String ssid = String((const char *)s_scan[i].ssid);
        if (ssid.isEmpty()) ssid = "<hidden>";
        String label = ssid + " ch" + String(s_scan[i].primary) + " " + String(s_scan[i].rssi) + "dBm";
        nets.emplace_back(label, [i, &picked]() { picked = i; });
    }
    nets.emplace_back("Back", []() {});
    loopOptions(nets, MENU_TYPE_REGULAR, "Pick network");

    if (picked < 0) return;
    uint8_t channel = s_scan[picked].primary;

    if (!wtListenStart(channel)) {
        displayError("Cannot start Wi-Fi listen", true);
        wtListenStop();
        return;
    }

    int sel = 0;
    unsigned long lastDraw = 0;
    while (true) {
        WtDevice list[WT_MAX_DEVICES];
        int count = wtSnapshot(list, WT_MAX_DEVICES);
        if (sel >= count) sel = count > 0 ? count - 1 : 0;
        if (sel < 0) sel = 0;

        if (millis() - lastDraw > 250) {
            wtDrawDeviceList(list, count, sel, "", channel);
            lastDraw = millis();
        }

        if (check(NextPress)) { if (count) sel = (sel + 1) % count; }
        if (check(PrevPress)) { if (count) sel = (sel - 1 + count) % count; }
        if (check(EscPress)) break;
        if (check(SelPress) && count > 0) {
            uint8_t mac[6];
            memcpy(mac, list[sel].mac, 6);
            wtTrackDevice(mac);
            lastDraw = 0;
        }
        delay(15);
    }

    wtListenStop();
}
