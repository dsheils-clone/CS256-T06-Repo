#pragma once
typedef enum { WIFI_OFF = 0, WIFI_STA = 1 } wifi_mode_t;
struct WiFiClass { bool mode(wifi_mode_t) { return true; } };
extern WiFiClass WiFi;
