// Serial commands of the WiFi Toolkit.
//
// They run on the console task, exactly like capture_handshake: while wtfind
// runs the command parser is busy, so the stop word is read from the raw line
// here instead of arriving as a command.

#include "wt_serial.h"
#include "wt_finder.h"
#include "wt_hunt.h"
#include "wt_spectrum.h"
#include "wifi_toolkit.h"

#include <LittleFS.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <globals.h>
#include <nvs_flash.h>

#include "core/display.h"
#include "core/sd_functions.h"
#include "core/utils.h"
#include "core/wifi/webInterface.h"
#include "core/wifi/wifi_common.h"
#include "modules/others/audio.h"

// Defined in modules/wifi/wifi_atks.cpp / core/sd_functions.cpp; no header decl.
void wifi_complete_cleanup(bool wait);
void closeLittleFS();

static uint32_t wtCrc32Update(uint32_t crc, const uint8_t *data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320UL & (uint32_t)(-(int32_t)(crc & 1)));
        }
    }
    return ~crc;
}

static const char *wtAuthName(wifi_auth_mode_t mode) {
    switch (mode) {
        case WIFI_AUTH_OPEN: return "Open";
        case WIFI_AUTH_WEP: return "WEP";
        case WIFI_AUTH_WPA_PSK: return "WPA-Personal";
        case WIFI_AUTH_WPA2_PSK: return "WPA2-Personal";
        case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2-Personal";
        case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-Enterprise";
        case WIFI_AUTH_WPA3_PSK: return "WPA3-Personal";
        case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3-Personal";
        default: return "Unknown";
    }
}

static String wtHexEncode(const String &value) {
    static const char kHex[] = "0123456789abcdef";
    String out;
    out.reserve(value.length() * 2);
    for (size_t i = 0; i < value.length(); i++) {
        uint8_t byte = (uint8_t)value[i];
        out += kHex[(byte >> 4) & 0x0F];
        out += kHex[byte & 0x0F];
    }
    return out;
}

static bool wtParseMac(const String &text, uint8_t out[6]) {
    String normalized = text;
    normalized.replace("-", ":");
    unsigned int parts[6];
    if (sscanf(normalized.c_str(), "%x:%x:%x:%x:%x:%x", &parts[0], &parts[1], &parts[2], &parts[3], &parts[4],
               &parts[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; i++) out[i] = (uint8_t)parts[i];
    return true;
}

static void wtDrawHostFinder(const uint8_t *mac, int rssi, bool fresh, int &lastDrawn) {
    if (lastDrawn == 0) {
        drawMainBorderWithTitle("Host Finder");
        tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
        tft.setTextSize(FP);
        tft.setCursor(6, 36);
        tft.print(mac ? wtMacText(mac) : String("searching..."));
        tft.setCursor(6, tftHeight - 14);
        tft.print("Serial: brkfind to stop");
        lastDrawn = -1;
    }
    int shown = fresh ? rssi : -127;
    if (shown == lastDrawn) return;
    lastDrawn = shown;
    tft.setTextSize(3);
    tft.fillRect(0, 54, tftWidth, 32, bruceConfig.bgColor);
    tft.setTextColor(fresh ? (rssi >= -70 ? TFT_GREEN : TFT_YELLOW) : bruceConfig.priColor,
                     bruceConfig.bgColor);
    tft.drawCentreString(fresh ? String(rssi) + "dBm" : String("--"), tftWidth / 2, 54, 1);
}

static uint32_t wtFindCallback(cmd *c) {
    Command cmd(c);
    String macText = cmd.getArgument("mac").getValue();
    int channel = cmd.getArgument("channel").getValue().toInt();

    uint8_t mac[6];
    if (!wtParseMac(macText, mac)) {
        Serial.println("WT_ERR bad mac");
        return 0;
    }
    if (channel < 1 || channel > 14) {
        Serial.println("WT_ERR channel must be 1..14");
        return 0;
    }
    if (!wtListenStart((uint8_t)channel)) {
        Serial.println("WT_ERR cannot start listener");
        return 0;
    }

    Serial.printf("WT_FIND mac=%s channel=%d\n", wtMacText(mac).c_str(), channel);

    char line[24] = {0};
    size_t lineLen = 0;
    bool stop = false;
    bool beep = true;
    unsigned long lastPrint = 0;
    unsigned long lastBeep = 0;
    int lastDrawn = 0;

    while (!stop) {
        while (Serial.available()) {
            char ch = (char)Serial.read();
            if (ch == '\n' || ch == '\r') {
                if (lineLen > 0) {
                    line[lineLen] = '\0';
                    if (strcmp(line, "brkfind") == 0) {
                        stop = true;
                    } else if (strcmp(line, "wtbeep 0") == 0) {
                        beep = false;
                        Serial.println("WT_BEEP 0");
                    } else if (strcmp(line, "wtbeep 1") == 0) {
                        beep = true;
                        Serial.println("WT_BEEP 1");
                    }
                    lineLen = 0;
                }
            } else if (lineLen < sizeof(line) - 1) {
                line[lineLen++] = ch;
            }
        }

        int rssi = 0;
        bool fresh = wtRssiOf(mac, rssi);
        // Same hot/cold mapping as the on-device finder: near is fast and
        // high, far is slow and low. The host can silence it with wtbeep 0.
        if (fresh && beep) {
            int prox = map(constrain(rssi, -95, -35), -95, -35, 0, 100);
            unsigned long interval = map(prox, 0, 100, 1200, 80);
            unsigned int freq = map(prox, 0, 100, 300, 2000);
            if (lastBeep == 0 || millis() - lastBeep >= interval) {
                _tone(freq, 30);
                lastBeep = millis();
            }
        }
        if (millis() - lastPrint >= 200) {
            Serial.printf("WT_RSSI %d\n", fresh ? rssi : -127);
            lastPrint = millis();
        }
        wtDrawHostFinder(mac, rssi, fresh, lastDrawn);
        delay(5);
    }

    wtListenStop();
    Serial.println("WT_DONE");
    return 1;
}

static uint32_t wtDevicesCallback(cmd *c) {
    Command cmd(c);
    int channel = cmd.getArgument("channel").getValue().toInt();
    int seconds = cmd.getArgument("secs").getValue().toInt();
    if (channel < 1 || channel > 14) {
        Serial.println("WT_ERR channel must be 1..14");
        return 0;
    }
    if (seconds < 3) seconds = 3;
    if (seconds > 60) seconds = 60;

    if (!wtListenStart((uint8_t)channel)) {
        Serial.println("WT_ERR cannot start listener");
        return 0;
    }

    Serial.printf("WT_SCAN channel=%d secs=%d\n", channel, seconds);
    unsigned long end = millis() + (unsigned long)seconds * 1000UL;
    int lastDrawn = 0;
    char brkBuf[24] = {0};
    size_t brkLen = 0;
    bool cancelled = false;
    while (!cancelled && (long)(millis() - end) < 0) {
        while (Serial.available()) {
            char ch = (char)Serial.read();
            if (ch == '\n' || ch == '\r') {
                if (brkLen > 0) {
                    brkBuf[brkLen] = '\0';
                    if (strcmp(brkBuf, "brkdev") == 0) cancelled = true;
                    brkLen = 0;
                }
            } else if (brkLen + 1 < sizeof(brkBuf)) {
                brkBuf[brkLen++] = ch;
            }
        }
        if (cancelled) break;
        WtDevice list[WT_MAX_DEVICES];
        int count = wtSnapshot(list, WT_MAX_DEVICES);
        wtDrawHostFinder(count ? list[0].mac : nullptr, count ? list[0].rssi : 0, count > 0, lastDrawn);
        delay(100);
    }

    WtDevice list[WT_MAX_DEVICES];
    int count = wtSnapshot(list, WT_MAX_DEVICES);
    for (int i = 0; i < count; i++) {
        Serial.printf("WT_DEV mac=%s rssi=%d peak=%d frames=%u channel=%u\n",
                      wtMacText(list[i].mac).c_str(), list[i].rssi, list[i].peak, list[i].frames,
                      list[i].channel);
    }
    Serial.printf("WT_SCAN_END count=%d\n", count);
    wtListenStop();
    return 1;
}

static uint32_t wtInfoCallback(cmd *c) {
    (void)c;
    int bat = getBattery();
    unsigned long uptime = millis() / 1000UL;
    unsigned long fsFree = 0;
    if (setupLittleFS()) {
        size_t total = LittleFS.totalBytes();
        size_t used = LittleFS.usedBytes();
        fsFree = (total >= used) ? (unsigned long)(total - used) : 0UL;
        closeLittleFS();
    }
#if defined(DEVICE_NAME)
    Serial.printf("WT_INFO board=%s", DEVICE_NAME);
#else
    Serial.print("WT_INFO board=unknown");
#endif
    Serial.printf(" heap=%lu", (unsigned long)ESP.getFreeHeap());
#if defined(BOARD_HAS_PSRAM)
    Serial.printf(" psram=%lu", (unsigned long)ESP.getFreePsram());
#endif
    Serial.printf(
        " flash=%lu bat=%d uptime=%lu fs_free=%lu api=2 caps=scan,clients,wep,capture,pmkid,hunt,find,spectrum,deauth,deauthap,caps build=%s %s\n",
        (unsigned long)ESP.getFlashChipSize(), bat, uptime, fsFree, __DATE__, __TIME__);
    return 1;
}

static uint32_t wtCapsCallback(cmd *c) {
    (void)c;
    FS *fs = nullptr;
    bool openedLittleFs = false;
    if (sdcardMounted) {
        fs = &SD;
    } else if (setupLittleFS()) {
        fs = &LittleFS;
        openedLittleFs = true;
    } else {
        Serial.println("WT_ERR storage unavailable");
        return 0;
    }

    int count = 0;
    File dir = fs->open("/BrucePCAP/handshakes");
    if (dir && dir.isDirectory()) {
        uint8_t buf[256];
        File entry = dir.openNextFile();
        while (entry) {
            if (!entry.isDirectory()) {
                String fullName = String(entry.name());
                int slash = fullName.lastIndexOf('/');
                String baseName = (slash >= 0) ? fullName.substring(slash + 1) : fullName;
                size_t total = entry.size();
                uint32_t crc = 0;
                while (entry.available()) {
                    int n = entry.read(buf, sizeof(buf));
                    if (n <= 0) break;
                    crc = wtCrc32Update(crc, buf, (size_t)n);
                }
                Serial.printf("WT_CAP name=%s size=%lu crc32=%08lx\n",
                              baseName.c_str(), (unsigned long)total, (unsigned long)crc);
                count++;
            }
            entry.close();
            entry = dir.openNextFile();
        }
        dir.close();
    }
    if (openedLittleFs) closeLittleFS();
    Serial.printf("WT_CAPS_END count=%d\n", count);
    return 1;
}

#define WT_MAX_CLIENT_PAIRS 256
#define WT_MAX_CLIENT_APS 64

struct WtClientPair {
    uint8_t bssid[6];
    uint8_t sta[6];
};

static WtClientPair s_clientPairs[WT_MAX_CLIENT_PAIRS];
static volatile int s_clientPairCount = 0;
static volatile bool s_countingClients = false;
static portMUX_TYPE s_clientsMux = portMUX_INITIALIZER_UNLOCKED;

// Runs in the Wi-Fi task: no String, no heap allocation, no Serial I/O.
static void wtClientsRxCallback(void *buf, wifi_promiscuous_pkt_type_t type) {
    (void)type;
    if (!s_countingClients) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.sig_len < 16) return;

    const uint8_t *frame = pkt->payload;
    uint16_t fc = (uint16_t)frame[0] | ((uint16_t)frame[1] << 8);
    uint8_t ftype = (fc >> 2) & 0x03;
    uint8_t subtype = (fc >> 4) & 0x0F;

    const uint8_t *bssid = nullptr;
    const uint8_t *sta = nullptr;

    if (ftype == 2) {
        if (pkt->rx_ctrl.sig_len < 24) return;
        // DATA frames: DS bits identify BSSID and STA unambiguously.
        bool toDS = (fc & 0x0100) != 0;
        bool fromDS = (fc & 0x0200) != 0;
        if (toDS && !fromDS) {
            bssid = frame + 4;  // addr1
            sta = frame + 10;   // addr2
        } else if (!toDS && fromDS) {
            bssid = frame + 10; // addr2
            sta = frame + 4;    // addr1
        } else {
            return;
        }
    } else if (ftype == 0) {
        if (pkt->rx_ctrl.sig_len < 24) return;
        // MGMT frames: only client association/auth/deauth exchanges (no beacons/probes).
        if (subtype != 0 && subtype != 2 && subtype != 10 && subtype != 11 && subtype != 12) {
            return;
        }
        bssid = frame + 16; // addr3
        if (memcmp(frame + 4, bssid, 6) == 0) {
            sta = frame + 10;
        } else if (memcmp(frame + 10, bssid, 6) == 0) {
            sta = frame + 4;
        } else {
            return;
        }
    } else if (ftype == 1 && subtype == 10) {
        // CTRL PS-Poll: sleeping client waking up to pull buffered frames from its AP.
        bssid = frame + 4;  // addr1 (RA = BSSID)
        sta = frame + 10;   // addr2 (TA = STA)
    } else {
        return;
    }

    if ((bssid[0] & 0x01) || (sta[0] & 0x01)) return;
    if (memcmp(bssid, sta, 6) == 0) return;

    portENTER_CRITICAL(&s_clientsMux);
    int count = s_clientPairCount;
    bool exists = false;
    for (int i = 0; i < count; i++) {
        if (memcmp(s_clientPairs[i].bssid, bssid, 6) == 0 &&
            memcmp(s_clientPairs[i].sta, sta, 6) == 0) {
            exists = true;
            break;
        }
    }
    if (!exists && count < WT_MAX_CLIENT_PAIRS) {
        memcpy(s_clientPairs[count].bssid, bssid, 6);
        memcpy(s_clientPairs[count].sta, sta, 6);
        s_clientPairCount = count + 1;
    }
    portEXIT_CRITICAL(&s_clientsMux);
}

static uint32_t wtClientsCallback(cmd *c) {
    Command cmd(c);
    int dwellMs = cmd.getArgument("dwell").getValue().toInt();
    if (dwellMs < 100) dwellMs = 350;
    if (dwellMs > 10000) dwellMs = 10000;

    String chArg = cmd.getArgument("channels").getValue();
    chArg.trim();
    uint8_t chList[WT_SPECTRUM_WIFI_CHANNELS];
    int chCount = 0;
    if (chArg.length() > 0 && !chArg.equalsIgnoreCase("all")) {
        int start = 0;
        while (start < (int)chArg.length() && chCount < WT_SPECTRUM_WIFI_CHANNELS) {
            int comma = chArg.indexOf(',', start);
            String token = (comma < 0) ? chArg.substring(start) : chArg.substring(start, comma);
            token.trim();
            int ch = token.toInt();
            if (ch >= 1 && ch <= WT_SPECTRUM_WIFI_CHANNELS) {
                bool dup = false;
                for (int i = 0; i < chCount; i++) {
                    if (chList[i] == (uint8_t)ch) {
                        dup = true;
                        break;
                    }
                }
                if (!dup) chList[chCount++] = (uint8_t)ch;
            }
            if (comma < 0) break;
            start = comma + 1;
        }
    }
    if (chCount == 0) {
        for (int ch = 1; ch <= WT_SPECTRUM_WIFI_CHANNELS; ch++) {
            chList[chCount++] = (uint8_t)ch;
        }
    }

    cleanlyStopWebUiForWiFiFeature();
    ensureWifiPlatform();
    nvs_flash_init();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK && err != ESP_ERR_WIFI_INIT_STATE) {
        Serial.printf("WT_ERR wifi_init failed: %s\n", esp_err_to_name(err));
        return 0;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);
    err = esp_wifi_start();
    if (err != ESP_OK && err != ESP_ERR_WIFI_INIT_STATE) {
        Serial.printf("WT_ERR wifi_start failed: %s\n", esp_err_to_name(err));
        return 0;
    }
    esp_wifi_disconnect();
    wifiAllowFull24GHzBand();

    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(nullptr);

    portENTER_CRITICAL(&s_clientsMux);
    s_clientPairCount = 0;
    portEXIT_CRITICAL(&s_clientsMux);

    wifi_promiscuous_filter_t filter = {};
    filter.filter_mask = WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_CTRL;
    esp_wifi_set_promiscuous_filter(&filter);
    esp_wifi_set_promiscuous_rx_cb(wtClientsRxCallback);

    err = esp_wifi_set_promiscuous(true);
    if (err != ESP_OK) {
        esp_wifi_set_promiscuous_rx_cb(nullptr);
        Serial.printf("WT_ERR promisc failed: %s\n", esp_err_to_name(err));
        return 0;
    }

    s_countingClients = true;
    for (int i = 0; i < chCount; i++) {
        esp_wifi_set_channel(chList[i], WIFI_SECOND_CHAN_NONE);
        vTaskDelay(pdMS_TO_TICKS(dwellMs));
    }
    s_countingClients = false;
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(nullptr);
    esp_wifi_stop();

    struct ApCount {
        uint8_t bssid[6];
        int count;
    };
    ApCount aps[WT_MAX_CLIENT_APS];
    int apCount = 0;
    int totalPairs = 0;

    portENTER_CRITICAL(&s_clientsMux);
    totalPairs = s_clientPairCount;
    for (int i = 0; i < totalPairs; i++) {
        const uint8_t *b = s_clientPairs[i].bssid;
        int slot = -1;
        for (int j = 0; j < apCount; j++) {
            if (memcmp(aps[j].bssid, b, 6) == 0) {
                slot = j;
                break;
            }
        }
        if (slot < 0 && apCount < WT_MAX_CLIENT_APS) {
            slot = apCount++;
            memcpy(aps[slot].bssid, b, 6);
            aps[slot].count = 0;
        }
        if (slot >= 0) aps[slot].count++;
    }
    portEXIT_CRITICAL(&s_clientsMux);

    for (int i = 0; i < apCount; i++) {
        Serial.printf("WT_CLIENTS bssid=%s count=%d\n", wtMacText(aps[i].bssid).c_str(), aps[i].count);
    }
    Serial.printf("WT_CLIENTS_END total_aps=%d total_clients=%d channels=%d dwell_ms=%d\n",
                  apCount, totalPairs, chCount, dwellMs);
    return 1;
}

#define WT_WEP_QUEUE_LEN 8
#define WT_WEP_MAX_CIPHER 160
#define WT_WEP_IV_RING 256

struct WtWepFrame {
    uint8_t iv[3];
    uint8_t keyId;
    uint16_t len;
    uint8_t cipher[WT_WEP_MAX_CIPHER];
};

static WtWepFrame s_wepQueue[WT_WEP_QUEUE_LEN];
static volatile int s_wepHead = 0;
static volatile int s_wepTail = 0;
static volatile bool s_capturingWep = false;
static uint8_t s_wepTarget[6];
static uint8_t s_wepSeenIvs[WT_WEP_IV_RING][3];
static volatile int s_wepSeenPos = 0;
static volatile int s_wepSeenCount = 0;
static portMUX_TYPE s_wepMux = portMUX_INITIALIZER_UNLOCKED;

// Runs in the Wi-Fi task: no String, no heap allocation, no Serial I/O.
static void wtWepRxCallback(void *buf, wifi_promiscuous_pkt_type_t type) {
    (void)type;
    if (!s_capturingWep) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    uint16_t sigLen = pkt->rx_ctrl.sig_len;
    if (sigLen < 24 + 4 + 12) return;

    const uint8_t *frame = pkt->payload;
    uint16_t fc = (uint16_t)frame[0] | ((uint16_t)frame[1] << 8);
    if (((fc >> 2) & 0x03) != 2) return;          // DATA frames only
    if ((fc & 0x4000) == 0) return;               // Protected frame bit must be 1

    bool toDS = (fc & 0x0100) != 0;
    bool fromDS = (fc & 0x0200) != 0;
    const uint8_t *bssid = nullptr;
    if (toDS && !fromDS) {
        bssid = frame + 4;
    } else if (!toDS && fromDS) {
        bssid = frame + 10;
    } else if (!toDS && !fromDS) {
        bssid = frame + 16;
    } else {
        return;
    }
    if (memcmp(bssid, s_wepTarget, 6) != 0) return;

    uint16_t hdrLen = 24;
    if (fc & 0x0080) hdrLen += 2;                 // QoS Control
    if (fc & 0x8000) hdrLen += 4;                 // HT Control (Order bit)
    if (sigLen < hdrLen + 4 + 12) return;

    const uint8_t *body = frame + hdrLen;
    if (body[3] & 0x20) return;                   // ExtIV=1 means WPA/TKIP/CCMP, not WEP

    uint16_t cipherLen = sigLen - hdrLen - 4;
    if (cipherLen > 4) cipherLen -= 4;            // Strip trailing 4-byte FCS if present
    if (cipherLen < 12 || cipherLen > WT_WEP_MAX_CIPHER) return;

    portENTER_CRITICAL(&s_wepMux);
    for (int i = 0; i < s_wepSeenCount; i++) {
        if (s_wepSeenIvs[i][0] == body[0] &&
            s_wepSeenIvs[i][1] == body[1] &&
            s_wepSeenIvs[i][2] == body[2]) {
            portEXIT_CRITICAL(&s_wepMux);
            return;
        }
    }
    int nextHead = (s_wepHead + 1) % WT_WEP_QUEUE_LEN;
    if (nextHead != s_wepTail) {
        WtWepFrame &slot = s_wepQueue[s_wepHead];
        slot.iv[0] = body[0];
        slot.iv[1] = body[1];
        slot.iv[2] = body[2];
        slot.keyId = (body[3] >> 6) & 0x03;
        slot.len = cipherLen;
        memcpy(slot.cipher, body + 4, cipherLen);
        s_wepHead = nextHead;

        s_wepSeenIvs[s_wepSeenPos][0] = body[0];
        s_wepSeenIvs[s_wepSeenPos][1] = body[1];
        s_wepSeenIvs[s_wepSeenPos][2] = body[2];
        s_wepSeenPos = (s_wepSeenPos + 1) % WT_WEP_IV_RING;
        if (s_wepSeenCount < WT_WEP_IV_RING) s_wepSeenCount++;
    }
    portEXIT_CRITICAL(&s_wepMux);
}

static uint32_t wtWepCallback(cmd *c) {
    Command cmd(c);
    String macText = cmd.getArgument("mac").getValue();
    int channel = cmd.getArgument("channel").getValue().toInt();
    int secs = cmd.getArgument("secs").getValue().toInt();
    if (!wtParseMac(macText, s_wepTarget)) {
        Serial.println("WT_ERR bad mac");
        return 0;
    }
    if (channel < 1 || channel > WT_SPECTRUM_WIFI_CHANNELS) {
        Serial.println("WT_ERR channel must be 1..13");
        return 0;
    }
    if (secs < 5) secs = 30;
    if (secs > 300) secs = 300;

    cleanlyStopWebUiForWiFiFeature();
    ensureWifiPlatform();
    nvs_flash_init();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK && err != ESP_ERR_WIFI_INIT_STATE) {
        Serial.printf("WT_ERR wifi_init failed: %s\n", esp_err_to_name(err));
        return 0;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);
    err = esp_wifi_start();
    if (err != ESP_OK && err != ESP_ERR_WIFI_INIT_STATE) {
        Serial.printf("WT_ERR wifi_start failed: %s\n", esp_err_to_name(err));
        return 0;
    }
    esp_wifi_disconnect();
    wifiAllowFull24GHzBand();

    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(nullptr);

    portENTER_CRITICAL(&s_wepMux);
    s_wepHead = 0;
    s_wepTail = 0;
    s_wepSeenPos = 0;
    s_wepSeenCount = 0;
    portEXIT_CRITICAL(&s_wepMux);

    wifi_promiscuous_filter_t filter = {};
    filter.filter_mask = WIFI_PROMIS_FILTER_MASK_DATA;
    esp_wifi_set_promiscuous_filter(&filter);
    esp_wifi_set_promiscuous_rx_cb(wtWepRxCallback);

    err = esp_wifi_set_promiscuous(true);
    if (err != ESP_OK) {
        esp_wifi_set_promiscuous_rx_cb(nullptr);
        Serial.printf("WT_ERR promisc failed: %s\n", esp_err_to_name(err));
        return 0;
    }
    err = esp_wifi_set_channel((uint8_t)channel, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) {
        esp_wifi_set_promiscuous(false);
        esp_wifi_set_promiscuous_rx_cb(nullptr);
        Serial.printf("WT_ERR set_channel failed: %s\n", esp_err_to_name(err));
        return 0;
    }

    Serial.printf("WT_WEP_START mac=%s ch=%d secs=%d\n", wtMacText(s_wepTarget).c_str(), channel, secs);
    s_capturingWep = true;

    char line[24] = {0};
    size_t lineLen = 0;
    bool stop = false;
    unsigned long total = 0;
    unsigned long end = millis() + (unsigned long)secs * 1000UL;
    unsigned long lastStat = millis();
    static const char kHex[] = "0123456789abcdef";

    while (!stop && (long)(millis() - end) < 0) {
        while (Serial.available()) {
            char ch = (char)Serial.read();
            if (ch == '\n' || ch == '\r') {
                if (lineLen > 0) {
                    line[lineLen] = '\0';
                    if (strcmp(line, "brkwep") == 0) stop = true;
                    lineLen = 0;
                }
            } else if (lineLen < sizeof(line) - 1) {
                line[lineLen++] = ch;
            }
        }

        WtWepFrame local;
        bool hasFrame = false;
        portENTER_CRITICAL(&s_wepMux);
        if (s_wepTail != s_wepHead) {
            local = s_wepQueue[s_wepTail];
            s_wepTail = (s_wepTail + 1) % WT_WEP_QUEUE_LEN;
            hasFrame = true;
        }
        portEXIT_CRITICAL(&s_wepMux);

        if (hasFrame) {
            char hexBuf[WT_WEP_MAX_CIPHER * 2 + 1];
            for (uint16_t i = 0; i < local.len; i++) {
                hexBuf[i * 2] = kHex[(local.cipher[i] >> 4) & 0x0F];
                hexBuf[i * 2 + 1] = kHex[local.cipher[i] & 0x0F];
            }
            hexBuf[local.len * 2] = '\0';
            Serial.printf("WT_WEP iv=%02x%02x%02x keyid=%u hex=%s\n",
                          local.iv[0], local.iv[1], local.iv[2], local.keyId, hexBuf);
            total++;
        } else {
            delay(5);
        }

        if (millis() - lastStat >= 2000) {
            Serial.printf("WT_WEP_STAT count=%lu\n", total);
            lastStat = millis();
        }
    }

    s_capturingWep = false;
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(nullptr);
    esp_wifi_stop();
    Serial.printf("WT_WEP_END count=%lu\n", total);
    return 1;
}

static uint32_t wtScanCallback(cmd *c) {
    (void)c;
    cleanlyStopWebUiForWiFiFeature();
    wifi_complete_cleanup(true);
    if (!WiFi.mode(WIFI_MODE_STA)) {
        Serial.println("WT_ERR wifi sta mode failed");
        return 0;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    wifiAllowFull24GHzBand();

    int count = WiFi.scanNetworks(false, true);
    if (count < 0) {
        Serial.printf("WT_ERR scan failed code=%d\n", count);
        WiFi.scanDelete();
        return 0;
    }
    for (int i = 0; i < count; i++) {
        const uint8_t *bssid = WiFi.BSSID(i);
        String mac = bssid ? wtMacText(bssid) : String("00:00:00:00:00:00");
        int ch = WiFi.channel(i);
        int rssi = WiFi.RSSI(i);
        const char *enc = wtAuthName(WiFi.encryptionType(i));
        String ssidHex = wtHexEncode(WiFi.SSID(i));
        Serial.printf("WT_AP bssid=%s ch=%d rssi=%d enc=%s ssid_hex=%s\n",
                      mac.c_str(), ch, rssi, enc, ssidHex.c_str());
    }
    Serial.printf("WT_SCAN_AP_END count=%d\n", count);
    WiFi.scanDelete();
    return 1;
}

static uint32_t wtDeauthApCallback(cmd *c) {
    Command cmd(c);
    String macText = cmd.getArgument("mac").getValue();
    int channel = cmd.getArgument("channel").getValue().toInt();
    int secs = cmd.getArgument("secs").getValue().toInt();
    uint8_t bssid[6];
    if (!wtParseMac(macText, bssid)) {
        Serial.println("WT_ERR bad mac");
        return 0;
    }
    if (channel < 1 || channel > WT_SPECTRUM_WIFI_CHANNELS) {
        Serial.println("WT_ERR channel must be 1..13");
        return 0;
    }
    if (secs < 1) secs = 10;
    if (secs > 120) secs = 120;
    unsigned long frames = 0;
    if (!wtDeauthTarget(bssid, (uint8_t)channel, (uint16_t)secs, frames)) {
        Serial.println("WT_ERR deauthap failed");
        return 0;
    }
    Serial.printf("WT_DEAUTH_AP mac=%s channel=%d frames=%lu secs=%d\n",
                  wtMacText(bssid).c_str(), channel, frames, secs);
    return 1;
}

static uint32_t wtSpectrumCallback(cmd *c) {
    Command cmd(c);
    int sweeps = cmd.getArgument("sweeps").getValue().toInt();
    if (sweeps < 1) sweeps = 12;
    uint8_t levels[WT_SPECTRUM_WIFI_CHANNELS] = {0};
    if (!wtSpectrumScan(levels, sweeps)) {
        Serial.println("WT_ERR nrf24 not found");
        return 0;
    }
    int busiest = wtSpectrumBusiest(levels);
    Serial.print("WT_SPEC levels=");
    for (int i = 0; i < WT_SPECTRUM_WIFI_CHANNELS; i++) {
        if (i) Serial.print(',');
        Serial.print(levels[i]);
    }
    Serial.printf(" busiest=%d\n", busiest);
    return 1;
}

static uint32_t wtDeauthCallback(cmd *c) {
    Command cmd(c);
    int channel = cmd.getArgument("channel").getValue().toInt();
    int secs = cmd.getArgument("secs").getValue().toInt();
    if (channel < 1 || channel > WT_SPECTRUM_WIFI_CHANNELS) {
        Serial.println("WT_ERR channel must be 1..13");
        return 0;
    }
    if (secs < 1) secs = 10;
    if (secs > 120) secs = 120;
    Serial.printf("WT_DEAUTH_START channel=%d secs=%d\n", channel, secs);
    unsigned long frames = 0;
    if (!wtDeauthChannel((uint8_t)channel, (uint16_t)secs, frames)) {
        Serial.println("WT_ERR deauth failed");
        return 0;
    }
    Serial.printf("WT_DEAUTH channel=%d frames=%lu secs=%d\n", channel, frames, secs);
    return 1;
}

static uint32_t wtHuntCallback(cmd *c) {
    Command cmd(c);
    int secs = cmd.getArgument("secs").getValue().toInt();
    if (secs < 5) secs = 60;
    if (secs > 600) secs = 600;
    return wtHuntRun((uint16_t)secs, true) ? 1 : 0;
}

void createWifiToolkitCommands(SimpleCLI *cli) {
    Command find = cli->addCommand("wtfind", wtFindCallback);
    find.addPosArg("mac");
    find.addPosArg("channel", "1");

    Command devices = cli->addCommand("wtdevices", wtDevicesCallback);
    devices.addPosArg("channel", "1");
    devices.addPosArg("secs", "10");

    Command spectrum = cli->addCommand("wtspectrum", wtSpectrumCallback);
    spectrum.addPosArg("sweeps", "12");

    Command deauth = cli->addCommand("wtdeauth", wtDeauthCallback);
    deauth.addPosArg("channel");
    deauth.addPosArg("secs", "10");

    Command deauthAp = cli->addCommand("wtdeauthap", wtDeauthApCallback);
    deauthAp.addPosArg("mac");
    deauthAp.addPosArg("channel");
    deauthAp.addPosArg("secs", "10");

    cli->addCommand("wtscan", wtScanCallback);
    Command clients = cli->addCommand("wtclients", wtClientsCallback);
    clients.addPosArg("dwell", "350");
    clients.addPosArg("channels", "all");
    Command wep = cli->addCommand("wtwep", wtWepCallback);
    wep.addPosArg("mac");
    wep.addPosArg("channel");
    wep.addPosArg("secs", "30");
    cli->addCommand("wtinfo", wtInfoCallback);
    cli->addCommand("wtcaps", wtCapsCallback);
    Command hunt = cli->addCommand("wthunt", wtHuntCallback);
    hunt.addPosArg("secs", "60");
}
