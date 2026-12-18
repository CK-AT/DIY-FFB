// WiFi reception bisect for PCB 13 -- see README.md.
//
// Prints every network a plain STA scan finds (SSID, BSSID, channel, RSSI,
// security), sorted by signal, every few seconds on UART0 (CH343, 115200).
// The first scans run with the stack's default country setting; after that the
// country is set to AT (channels 1-13) so a difference on channels 12/13 shows.
// Nothing else runs: no USB stack, no CAN, no FFB tasks.

#include <Arduino.h>
#include <WiFi.h>

#include "esp_idf_version.h"
#include "esp_system.h"
#include "esp_wifi.h"

static constexpr int kScansWithDefaultCountry = 3;
static constexpr uint32_t kScanPeriodMs = 5000;

static const char *auth_name(wifi_auth_mode_t mode) {
    switch (mode) {
        case WIFI_AUTH_OPEN: return "open";
        case WIFI_AUTH_WEP: return "WEP";
        case WIFI_AUTH_WPA_PSK: return "WPA";
        case WIFI_AUTH_WPA2_PSK: return "WPA2";
        case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2";
        case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-Ent";
        case WIFI_AUTH_WPA3_PSK: return "WPA3";
        case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3";
        default: return "other";
    }
}

static void print_country() {
    wifi_country_t c = {};
    if (esp_wifi_get_country(&c) == ESP_OK) {
        Serial.printf("country: cc=%c%c schan=%u nchan=%u policy=%s\n", c.cc[0] ? c.cc[0] : '?', c.cc[1] ? c.cc[1] : '?',
                      (unsigned)c.schan, (unsigned)c.nchan, c.policy == WIFI_COUNTRY_POLICY_AUTO ? "AUTO" : "MANUAL");
    } else {
        Serial.println("country: (esp_wifi_get_country failed)");
    }
}

static void set_country_at() {
    wifi_country_t c = {};
    c.cc[0] = 'A';
    c.cc[1] = 'T';
    c.cc[2] = ' ';
    c.schan = 1;
    c.nchan = 13;
    c.policy = WIFI_COUNTRY_POLICY_MANUAL;
    esp_err_t err = esp_wifi_set_country(&c);
    Serial.printf("\n>>> country set to AT, channels 1-13 (%s)\n", esp_err_to_name(err));
}

static void scan_once(int index) {
    Serial.printf("\n--- scan %d (uptime %lu s) ---\n", index, (unsigned long)(millis() / 1000));
    print_country();
    uint32_t t0 = millis();
    // Blocking, active, hidden networks included, 300 ms per channel.
    int16_t n = WiFi.scanNetworks(false, true, false, 300);
    uint32_t dt = millis() - t0;
    if (n < 0) {
        Serial.printf("scan failed (%d) after %lu ms\n", (int)n, (unsigned long)dt);
        return;
    }
    Serial.printf("%d networks in %lu ms\n", (int)n, (unsigned long)dt);

    // Sort indices by RSSI, strongest first.
    int16_t order[64];
    int16_t count = n < 64 ? n : 64;
    for (int16_t i = 0; i < count; i++) order[i] = i;
    for (int16_t i = 1; i < count; i++) {
        int16_t k = order[i], j = i - 1;
        while (j >= 0 && WiFi.RSSI(order[j]) < WiFi.RSSI(k)) {
            order[j + 1] = order[j];
            j--;
        }
        order[j + 1] = k;
    }
    for (int16_t r = 0; r < count; r++) {
        int16_t i = order[r];
        String ssid = WiFi.SSID(i);
        Serial.printf("  %4d dBm  ch %2d  %-10s  %s  %s\n", (int)WiFi.RSSI(i), (int)WiFi.channel(i),
                      auth_name(WiFi.encryptionType(i)), WiFi.BSSIDstr(i).c_str(),
                      ssid.length() ? ssid.c_str() : "(hidden)");
    }
    WiFi.scanDelete();
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n\n=== PCB 13 WiFi scan test ===");
    Serial.printf("arduino-esp32 %d.%d.%d, IDF %s\n", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR,
                  ESP_ARDUINO_VERSION_PATCH, esp_get_idf_version());
    Serial.printf("reset reason %d, MAC %s\n", (int)esp_reset_reason(), WiFi.macAddress().c_str());

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(100);
    Serial.printf("STA MAC %s, TX power setting %d (x0.25 dBm)\n", WiFi.macAddress().c_str(), (int)WiFi.getTxPower());
}

void loop() {
    static int index = 0;
    if (index == kScansWithDefaultCountry) set_country_at();
    scan_once(++index);
    delay(kScanPeriodMs);
}
