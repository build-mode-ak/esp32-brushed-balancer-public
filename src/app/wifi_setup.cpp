#include "app/wifi_setup.h"

#include <Preferences.h>
#include <WiFi.h>

#include "config.h"

#if WIFI_JOIN_HOME_NETWORK
#include "wifi_secrets.h"       // WIFI_HOME_NAME and WIFI_HOME_PASSWORD
#endif

static WifiInfo info = {};
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static void setInfo(const WifiInfo &now) {
    portENTER_CRITICAL(&lock);
    info = now;
    portEXIT_CRITICAL(&lock);
}

void wifiGetInfo(WifiInfo &out) {
    portENTER_CRITICAL(&lock);
    out = info;
    portEXIT_CRITICAL(&lock);
}

#if WIFI_JOIN_HOME_NETWORK

constexpr uint32_t REJOIN_MS = 15000;       // a home network that stays lost is asked for again this often

void wifiStart() {
    WiFi.persistent(false);                 // the Wi-Fi driver must not write to flash: that stalls the CPU
    WiFi.setHostname("balancer");
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);                   // a sleeping radio hears a command only at the next beacon
    WiFi.begin(WIFI_HOME_NAME, WIFI_HOME_PASSWORD);

    WifiInfo now = {};
    strlcpy(now.network, WIFI_HOME_NAME, sizeof(now.network));
    setInfo(now);
}

void wifiKeepJoined(uint32_t nowMs) {
    static uint32_t lostSince = 0;          // 0: joined
    const bool joined = WiFi.status() == WL_CONNECTED;
    if (joined) {
        lostSince = 0;
    } else if (lostSince == 0) {
        lostSince = nowMs | 1;              // never 0
    } else if (nowMs - lostSince >= REJOIN_MS) {
        lostSince = nowMs | 1;
        WiFi.reconnect();
    }

    WifiInfo now;
    wifiGetInfo(now);
    now.started = joined;
    now.address[0] = '\0';
    if (joined) {
        strlcpy(now.address, WiFi.localIP().toString().c_str(), sizeof(now.address));
    }
    setInfo(now);
}

#else

constexpr int    AP_CHANNEL      = 6;
constexpr int    AP_CLIENTS_MAX  = 3;
constexpr size_t PASSWORD_LENGTH = 8;

// A random password from letters and digits that are easy to tell apart on a small screen.
static String makePassword() {
    static const char ALPHABET[] = "abcdefghjkmnpqrstuvwxyz23456789";
    String password;
    for (size_t i = 0; i < PASSWORD_LENGTH; i++) {
        password += ALPHABET[esp_random() % (sizeof(ALPHABET) - 1)];
    }
    return password;
}

// The one from config.h, or the robot's own: made at the first start and kept in flash. Only somebody who can see the
// robot's screen gets in.
static void getPassword(char *out, size_t size) {
    if (strlen(WIFI_AP_PASSWORD) >= PASSWORD_LENGTH) {
        strlcpy(out, WIFI_AP_PASSWORD, size);
        return;
    }
    Preferences flash;
    flash.begin("bal_wifi", false);
    String password = flash.getString("ap_pass", "");
    if (password.length() != PASSWORD_LENGTH) {
        password = makePassword();
        flash.putString("ap_pass", password);
    }
    flash.end();
    strlcpy(out, password.c_str(), size);
}

void wifiStart() {
    WiFi.persistent(false);                 // the Wi-Fi driver must not write to flash: that stalls the CPU
    WiFi.mode(WIFI_AP);

    WifiInfo now = {};
    uint8_t mac[6];
    WiFi.softAPmacAddress(mac);
    snprintf(now.network, sizeof(now.network), "balancer-%02X%02X", mac[4], mac[5]);
    getPassword(now.password, sizeof(now.password));
    WiFi.softAP(now.network, now.password, AP_CHANNEL, 0, AP_CLIENTS_MAX);

    now.accessPoint = true;
    now.started = true;
    strlcpy(now.address, WiFi.softAPIP().toString().c_str(), sizeof(now.address));
    setInfo(now);
}

void wifiKeepJoined(uint32_t) {}

#endif
