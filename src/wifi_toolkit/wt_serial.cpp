// Serial commands of the WiFi Toolkit.
//
// They run on the console task, exactly like capture_handshake: while wtfind
// runs the command parser is busy, so the stop word is read from the raw line
// here instead of arriving as a command.

#include "wt_serial.h"
#include "wt_finder.h"
#include "wt_spectrum.h"
#include "wifi_toolkit.h"

#include <WiFi.h>
#include <globals.h>

#include "core/display.h"
#include "modules/others/audio.h"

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
    while ((long)(millis() - end) < 0) {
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
#if defined(DEVICE_NAME)
    Serial.printf("WT_INFO board=%s", DEVICE_NAME);
#else
    Serial.print("WT_INFO board=unknown");
#endif
    Serial.printf(" heap=%lu", (unsigned long)ESP.getFreeHeap());
#if defined(BOARD_HAS_PSRAM)
    Serial.printf(" psram=%lu", (unsigned long)ESP.getFreePsram());
#endif
    Serial.printf(" flash=%lu build=%s %s\n", (unsigned long)ESP.getFlashChipSize(), __DATE__, __TIME__);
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

    cli->addCommand("wtinfo", wtInfoCallback);
}
