/*
  Quake Desk — Freenove FNK0115B, 4.3 inch TN, 480x272.
  Drawing stays 800x480. SkyGfx scales it onto this glass.
  Touch is XPT2046, scaled back up so the same hit boxes match.
  Own prefs name quake43. First boot copies wifi and place from skywx,
  then from ult43, read-only. It does not clear those desks.
  USGS earthquakes. Not a warning alarm.
*/

#include <Arduino_GFX_Library.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Update.h>
#include "esp_ota_ops.h"
#include <Preferences.h>
#include <SPI.h>
#include "XPT2046_Touchscreen.h"
#include <TJpg_Decoder.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "world_map.h"
#include "usa_states.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define PW 800
#define PH 480
#define LCD_W 480
#define LCD_H 272
#define GFX_BL 2
#define PIN_DE 40
#define PIN_VSYNC 41
#define PIN_HSYNC 39
#define PIN_PCLK 42
#define TOUCH_SCK 12
#define TOUCH_MISO 13
#define TOUCH_MOSI 11
#define TOUCH_CS 38
#define TOUCH_IRQ 18
XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);
#define KW 80
#define SKY_VER "1.0"
#define SKY_GH_USER "stefi01"
#define SKY_GH_REPO "Earthquake-world-Monitor-4.3-"
#define Q_MAX 120
#define Q_LOCAL_MAX 36
#define Q_USA_MAX 48
#define Q_WORLD_MAX 36
#define NEAR_MI 150
#define NEAR_KM 241.4f
#define ISS_Y0 72
#define ISS_H 200
#define ISS_SRC_W 320
#define ISS_SRC_H 119

enum {
  PG_HOME = 0,
  PG_LIST,
  PG_DETAIL,
  PG_USA,
  PG_WORLD,
  PG_WIFI,
  PG_PLACE,
  PG_SET,
  PG_ABOUT
};
enum { NET_NONE = 0, NET_PACK, NET_FIND, NET_INFO, NET_OTA };
enum { FILT_ALL = 0, FILT_NEAR, FILT_BIG };

struct ZoneRow {
  const char *iana;
  const char *posix;
};
struct Quake {
  float mag;
  float depth;
  float lat;
  float lon;
  time_t when;
  int miles;
  int felt;
  int nst;
  int gap;
  int mmi10;
  bool local;
  bool tsunami;
  bool detailTried;
  char place[40];
  char id[20];
  char magType[8];
  char status[12];
  char alert[8];
  char region[32];
  char fault[56];
};

static const ZoneRow ZONES[] = {
    {"America/New_York", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Detroit", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Kentucky/Louisville", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Kentucky/Monticello", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Indiana/Indianapolis", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Indiana/Marengo", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Indiana/Petersburg", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Indiana/Vevay", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Indiana/Vincennes", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Indiana/Winamac", "EST5EDT,M3.2.0,M11.1.0"},
    {"America/Chicago", "CST6CDT,M3.2.0,M11.1.0"},
    {"America/Indiana/Knox", "CST6CDT,M3.2.0,M11.1.0"},
    {"America/Indiana/Tell_City", "CST6CDT,M3.2.0,M11.1.0"},
    {"America/Menominee", "CST6CDT,M3.2.0,M11.1.0"},
    {"America/North_Dakota/Beulah", "CST6CDT,M3.2.0,M11.1.0"},
    {"America/North_Dakota/Center", "CST6CDT,M3.2.0,M11.1.0"},
    {"America/North_Dakota/New_Salem", "CST6CDT,M3.2.0,M11.1.0"},
    {"America/Denver", "MST7MDT,M3.2.0,M11.1.0"},
    {"America/Boise", "MST7MDT,M3.2.0,M11.1.0"},
    {"America/Phoenix", "MST7"},
    {"America/Los_Angeles", "PST8PDT,M3.2.0,M11.1.0"},
    {"America/Anchorage", "AKST9AKDT,M3.2.0,M11.1.0"},
    {"America/Juneau", "AKST9AKDT,M3.2.0,M11.1.0"},
    {"America/Sitka", "AKST9AKDT,M3.2.0,M11.1.0"},
    {"America/Yakutat", "AKST9AKDT,M3.2.0,M11.1.0"},
    {"America/Nome", "AKST9AKDT,M3.2.0,M11.1.0"},
    {"America/Metlakatla", "AKST9AKDT,M3.2.0,M11.1.0"},
    {"America/Adak", "HST10HDT,M3.2.0,M11.1.0"},
    {"Pacific/Honolulu", "HST10"},
    {"America/Puerto_Rico", "AST4"},
    {"America/Virgin", "AST4"},
    {"America/St_Thomas", "AST4"},
    {"Pacific/Guam", "ChST-10"},
    {"Pacific/Saipan", "ChST-10"},
    {"Pacific/Pago_Pago", "SST11"},
};
static const char *MON[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                            "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
static const char *WDAY[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
static const uint16_t INK = RGB565(80, 220, 255);
static const uint16_t SUN_C = RGB565(255, 210, 40);
static const int16_t COASTS[][56] = {
    {-168, 66, -155, 61, -141, 70, -130, 69, -125, 72, -105, 68, -95, 72, -88, 68, -80, 73, -70, 62, -66, 58, -56, 54, -68, 46, -75, 35, -81, 25, -90, 29, -97, 26, -105, 22, -111, 24, -117, 33, -125, 40, -125, 49, -135, 55, -154, 59, -168, 62, -127, 0},
    {-81, 12, -70, 12, -62, 10, -51, 8, -35, 0, -35, -10, -40, -23, -48, -35, -55, -45, -62, -50, -71, -55, -75, -40, -77, -22, -80, 2, -127, 0},
    {-17, 32, -9, 37, 10, 37, 32, 31, 43, 11, 51, 12, 48, 0, 40, -26, 32, -30, 18, -35, 12, -18, 9, 4, -5, 5, -17, 16, -127, 0},
    {-10, 36, -9, 44, -6, 51, 2, 59, 12, 61, 24, 70, 30, 60, 40, 48, 29, 41, 18, 40, 10, 38, -127, 0},
    {28, 36, 44, 40, 60, 50, 75, 55, 90, 62, 110, 68, 135, 71, 170, 66, 160, 50, 145, 42, 130, 38, 120, 30, 100, 20, 88, 22, 78, 28, 68, 25, 50, 25, 40, 36, -127, 0},
    {114, -22, 129, -14, 146, -16, 153, -28, 146, -36, 136, -35, 116, -34, -127, 0},
    {-62, 76, -45, 83, -20, 80, -22, 70, -44, 60, -53, 67, -127, 0},
    {-8, 58, 2, 58, 1, 50, -6, 50, -127, 0},
    {131, 45, 145, 44, 142, 35, 131, 33, -127, 0},
    {43, -12, 50, -16, 47, -25, 43, -25, -127, 0},
    {95, 6, 119, 5, 131, -3, 115, -8, 105, -6, -127, 0},
};

Arduino_ESP32RGBPanel *rgbBus = nullptr;
Arduino_RGB_Display *panel = nullptr;

struct SkyGfx {
  int sx(int v) const { return (int)((int32_t)v * LCD_W / PW); }
  int sy(int v) const { return (int)((int32_t)v * LCD_H / PH); }
  int sw(int v) const {
    int n = sx(v);
    return v > 0 && n < 1 ? 1 : n;
  }
  int sh(int v) const {
    int n = sy(v);
    return v > 0 && n < 1 ? 1 : n;
  }
  void fillScreen(uint16_t c) { if (panel) panel->fillScreen(c); }
  void fillRect(int x, int y, int w, int h, uint16_t c) {
    if (panel) panel->fillRect(sx(x), sy(y), sw(w), sh(h), c);
  }
  void fillRoundRect(int x, int y, int w, int h, int r, uint16_t c) {
    if (panel) panel->fillRoundRect(sx(x), sy(y), sw(w), sh(h), sh(r), c);
  }
  void drawRoundRect(int x, int y, int w, int h, int r, uint16_t c) {
    if (panel) panel->drawRoundRect(sx(x), sy(y), sw(w), sh(h), sh(r), c);
  }
  void fillCircle(int x, int y, int r, uint16_t c) {
    if (panel) panel->fillCircle(sx(x), sy(y), sh(r), c);
  }
  void drawCircle(int x, int y, int r, uint16_t c) {
    if (panel) panel->drawCircle(sx(x), sy(y), sh(r), c);
  }
  void drawFastHLine(int x, int y, int w, uint16_t c) {
    if (panel) panel->drawFastHLine(sx(x), sy(y), sw(w), c);
  }
  void drawFastVLine(int x, int y, int h, uint16_t c) {
    if (panel) panel->drawFastVLine(sx(x), sy(y), sh(h), c);
  }
  void drawLine(int x0, int y0, int x1, int y1, uint16_t c) {
    if (panel) panel->drawLine(sx(x0), sy(y0), sx(x1), sy(y1), c);
  }
  void drawPixel(int x, int y, uint16_t c) {
    if (panel) panel->drawPixel(sx(x), sy(y), c);
  }
  void drawRect(int x, int y, int w, int h, uint16_t c) {
    if (panel) panel->drawRect(sx(x), sy(y), sw(w), sh(h), c);
  }
  void fillTriangle(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c) {
    if (panel)
      panel->fillTriangle(sx(x0), sy(y0), sx(x1), sy(y1), sx(x2), sy(y2), c);
  }
  void setCursor(int x, int y) { if (panel) panel->setCursor(sx(x), sy(y)); }
  void setTextColor(uint16_t c) { if (panel) panel->setTextColor(c); }
  void setTextColor(uint16_t c, uint16_t bg) { if (panel) panel->setTextColor(c, bg); }
  void setTextSize(uint8_t n) {
    if (!panel) return;
    int s = ((int)n * LCD_H + (PH / 2)) / PH;
    if (s < 1) s = 1;
    panel->setTextSize((uint8_t)s);
  }
  void setTextWrap(bool wrap) { if (panel) panel->setTextWrap(wrap); }
  void getTextBounds(const char *s, int16_t, int16_t, int16_t *x1, int16_t *y1, uint16_t *w,
                     uint16_t *h) {
    if (!panel) return;
    panel->getTextBounds(s, 0, 0, x1, y1, w, h);
    if (w) *w = (uint16_t)((int32_t)*w * PW / LCD_W);
    if (h) *h = (uint16_t)((int32_t)*h * PH / LCD_H);
  }
  template <typename T>
  size_t print(T v) {
    return panel ? panel->print(v) : 0;
  }
  void draw16bitRGBBitmap(int x, int y, uint16_t *src, int w, int h) {
    if (!panel || !src || w <= 0 || h <= 0) return;
    int x0 = sx(x);
    int y0 = sy(y);
    int dw = sx(x + w) - x0;
    int dh = sy(y + h) - y0;
    if (dw < 1) dw = 1;
    if (dh < 1) dh = 1;
    if (dw > LCD_W) dw = LCD_W;
    static uint16_t line[LCD_W];
    for (int row = 0; row < dh; row++) {
      int srcY = (int)((int32_t)row * h / dh);
      if (srcY >= h) srcY = h - 1;
      const uint16_t *srow = src + (size_t)srcY * (size_t)w;
      for (int col = 0; col < dw; col++) {
        int srcX = (int)((int32_t)col * w / dw);
        if (srcX >= w) srcX = w - 1;
        line[col] = srow[srcX];
      }
      int dy = y0 + row;
      if (dy < 0 || dy >= LCD_H) continue;
      int dx = x0;
      int copy = dw;
      uint16_t *p = line;
      if (dx < 0) {
        p += -dx;
        copy += dx;
        dx = 0;
      }
      if (dx + copy > LCD_W) copy = LCD_W - dx;
      if (copy > 0) panel->draw16bitRGBBitmap(dx, dy, p, copy, 1);
    }
  }
};


SkyGfx skyGfx;
SkyGfx *gfx = nullptr;
Preferences prefs;
uint16_t COL_BG, COL_DIM, COL_MID, COL_HOT, COL_TXT, COL_UP, COL_DN, COL_AMB;

int page = PG_HOME;
int blLevel = 2;
bool dayMode = false;
bool useC = false;
bool wifiOk = false;
bool placeSet = false;
float placeLat = 0, placeLon = 0;
char placeName[40] = "";
char placeZip[8] = "";
char placeTz[56] = "";
char zipBuf[8] = "";
char placeMsg[28] = "";
char wifiSsid[34] = "";
char wifiPass[64] = "";
char wifiMsg[20] = "";
char wifiScan[16][33];
int nWifiScan = 0, wifiScanTop = 0;
int wifiFocus = 0;
bool wifiShift = false, wifiSym = false, wifiScanBusy = false;
char *keyDest = nullptr;
int keyCap = 0;
bool *keyShift = nullptr;
bool *keySym = nullptr;

bool wxOk = false;
int wxCode = 0, wxDay = 1, wxTemp = 0, wxHi = 0, wxLo = 0;
uint8_t otaKind = 0;
char otaLatest[12] = "";
char otaMsg[48] = "";
volatile int otaPct = -1;
volatile bool otaBusy = false;
bool otaNewer = false;
uint32_t lastOtaDraw = 0;

Quake quakes[Q_MAX];
int nQuake = 0;
bool quakeOk = false;
int listFilt = FILT_ALL;
int listPage = 0;
int pick = -1;
bool pickBanner = false;
Quake banner;
bool bannerOn = false;
char infoMsg[28] = "";

struct QDot {
  int x, y, i;
};
QDot qDots[Q_MAX];
int nQDots = 0;
int mapPick = -1;
int jpgClipY = 470;

uint16_t *worldFb = nullptr;
bool worldReady = false;

volatile bool netHold = false;
volatile bool netBusy = false;
volatile bool netDone = false;
volatile int netDoneJob = NET_NONE;
int netJob = 0;
int netPend = 0;
uint32_t lastPack = 0;
uint32_t lastTap = 0;
uint32_t lastPulse = 0;
int shownMin = -1;
int httpWaitMs = 20000;

void cols();
void drawHome();
void drawList();
void drawDetail();
void drawUsa();
void drawWorld();
void drawWifi();
void drawPlace();
void drawSet();
void drawAbout();
void askNet(int job);
bool usaPoint(float lat, float lon, int *sx, int *sy);

void cols() {
  if (dayMode) {
    COL_BG = RGB565(232, 226, 214);
    COL_DIM = RGB565(210, 202, 186);
    COL_MID = RGB565(90, 94, 102);
    COL_HOT = RGB565(196, 132, 8);
    COL_TXT = RGB565(28, 30, 34);
    COL_UP = RGB565(20, 120, 60);
    COL_DN = RGB565(170, 40, 40);
    COL_AMB = RGB565(176, 90, 16);
  } else {
    COL_BG = RGB565(8, 12, 18);
    COL_DIM = RGB565(16, 28, 40);
    COL_MID = RGB565(150, 170, 186);
    COL_HOT = RGB565(255, 210, 40);
    COL_TXT = RGB565(236, 242, 246);
    COL_UP = RGB565(40, 210, 120);
    COL_DN = RGB565(230, 60, 70);
    COL_AMB = RGB565(255, 170, 40);
  }
}

void centre(const char *s, int cx, int y) {
  int16_t x1, y1;
  uint16_t w, h;
  gfx->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  gfx->setCursor(cx - (int)w / 2, y);
  gfx->print(s);
}

bool hit(int x, int y, int x0, int y0, int x1, int y1) {
  return x >= x0 && x <= x1 && y >= y0 && y <= y1;
}

void chip(int x, int y, int w, int h, const char *t, bool on) {
  gfx->fillRoundRect(x, y, w, h, 6, on ? COL_HOT : COL_DIM);
  gfx->setTextColor(on ? COL_BG : COL_TXT, on ? COL_HOT : COL_DIM);
  gfx->setTextSize(2);
  centre(t, x + w / 2, y + h / 2 - 8);
}

void applyPlaceTz() {
  if (!placeTz[0]) return;
  setenv("TZ", placeTz, 1);
  tzset();
}

void applyBl() {
  pinMode(GFX_BL, OUTPUT);
  if (blLevel >= 2) {
    digitalWrite(GFX_BL, HIGH);
    return;
  }
  analogWrite(GFX_BL, blLevel == 0 ? 70 : 150);
}

int showDeg(int f) {
  if (!useC) return f;
  float c = (f - 32) * 5.0f / 9.0f;
  if (c >= 0) return (int)(c + 0.5f);
  return (int)(c - 0.5f);
}

void borrowNs(const char *ns) {
  if (wifiSsid[0] && placeSet) return;
  prefs.begin(ns, true);
  if (!wifiSsid[0]) {
    String s = prefs.getString("ssid", "");
    if (s.length()) {
      strlcpy(wifiSsid, s.c_str(), sizeof(wifiSsid));
      strlcpy(wifiPass, prefs.getString("pass", "").c_str(), sizeof(wifiPass));
    }
  }
  if (!placeSet) {
    String name = prefs.getString("name", "");
    if (prefs.getBool("set", false) && name.length()) {
      placeSet = true;
      placeLat = prefs.getFloat("lat", 0);
      placeLon = prefs.getFloat("lon", 0);
      strlcpy(placeName, name.c_str(), sizeof(placeName));
      strlcpy(placeTz, prefs.getString("tzp", "").c_str(), sizeof(placeTz));
    }
  }
  prefs.end();
}

void saveBanner();

void savePrefs() {
  prefs.begin("quake43", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.putBool("set", placeSet);
  prefs.putFloat("lat", placeLat);
  prefs.putFloat("lon", placeLon);
  prefs.putString("name", placeName);
  prefs.putString("zip", placeZip);
  prefs.putString("tzp", placeTz);
  prefs.putInt("bl", blLevel);
  prefs.putBool("day", dayMode);
  prefs.putBool("c", useC);
  prefs.end();
}

void loadBanner() {
  prefs.begin("quake43", true);
  bannerOn = prefs.getBool("bon", false);
  if (bannerOn) {
    memset(&banner, 0, sizeof(banner));
    banner.mag = prefs.getFloat("bmag", 0);
    banner.lat = prefs.getFloat("blat", 0);
    banner.lon = prefs.getFloat("blon", 0);
    banner.depth = prefs.getFloat("bdep", 0);
    banner.when = (time_t)prefs.getUInt("bwhen", 0);
    banner.miles = prefs.getInt("bmi", -1);
    strlcpy(banner.place, prefs.getString("bplace", "").c_str(), sizeof(banner.place));
    strlcpy(banner.id, prefs.getString("bid", "").c_str(), sizeof(banner.id));
    banner.local = false;
    banner.felt = -1;
    banner.nst = -1;
    banner.gap = -1;
    banner.mmi10 = -1;
    if (banner.mag < 5 || !banner.place[0]) bannerOn = false;
  }
  prefs.end();
}

void saveBanner() {
  prefs.begin("quake43", false);
  prefs.putBool("bon", bannerOn);
  if (bannerOn) {
    prefs.putFloat("bmag", banner.mag);
    prefs.putFloat("blat", banner.lat);
    prefs.putFloat("blon", banner.lon);
    prefs.putFloat("bdep", banner.depth);
    prefs.putUInt("bwhen", (uint32_t)banner.when);
    prefs.putInt("bmi", banner.miles);
    prefs.putString("bplace", banner.place);
    prefs.putString("bid", banner.id);
  }
  prefs.end();
}

void loadPrefs() {
  prefs.begin("quake43", true);
  strlcpy(wifiSsid, prefs.getString("ssid", "").c_str(), sizeof(wifiSsid));
  strlcpy(wifiPass, prefs.getString("pass", "").c_str(), sizeof(wifiPass));
  placeSet = prefs.getBool("set", false);
  placeLat = prefs.getFloat("lat", 0);
  placeLon = prefs.getFloat("lon", 0);
  strlcpy(placeName, prefs.getString("name", "").c_str(), sizeof(placeName));
  strlcpy(placeZip, prefs.getString("zip", "").c_str(), sizeof(placeZip));
  strlcpy(placeTz, prefs.getString("tzp", "").c_str(), sizeof(placeTz));
  blLevel = prefs.getInt("bl", 2);
  dayMode = prefs.getBool("day", false);
  useC = prefs.getBool("c", false);
  prefs.end();
  if (!placeSet || !placeName[0]) placeSet = false;
  if (!wifiSsid[0] || !placeSet) {
    borrowNs("skywx");
    borrowNs("ult43");
    if (wifiSsid[0] || placeSet) savePrefs();
  }
  if (blLevel < 0 || blLevel > 2) blLevel = 2;
  applyPlaceTz();
  cols();
  loadBanner();
}

void factoryReset() {
  prefs.begin("quake43", false);
  prefs.clear();
  prefs.end();
}

bool liveClock(time_t *out) {
  time_t now = time(nullptr);
  if (now < 1700000000) return false;
  if (out) *out = now;
  return true;
}

void fmtHm(int h24, int mi, char *out, int n) {
  int h = h24 % 12;
  if (h == 0) h = 12;
  snprintf(out, n, "%d:%02d %s", h, mi, h24 >= 12 ? "PM" : "AM");
}

uint16_t magColor(float m) {
  if (m >= 6.0f) return COL_DN;
  if (m >= 4.5f) return COL_AMB;
  if (m >= 2.5f) return SUN_C;
  return COL_UP;
}

void quakeAge(time_t when, char *out, int n) {
  time_t now = time(nullptr);
  if (!when || now < 1700000000) {
    strlcpy(out, "--", n);
    return;
  }
  int s = now > when ? (int)(now - when) : 0;
  if (s < 90) strlcpy(out, "now", n);
  else if (s < 3600) snprintf(out, n, "%dm ago", s / 60);
  else if (s < 86400) snprintf(out, n, "%dh ago", s / 3600);
  else snprintf(out, n, "%dd ago", s / 86400);
}

float kmBetween(float lat1, float lon1, float lat2, float lon2) {
  const float d = 0.0174532925f;
  float p1 = lat1 * d, p2 = lat2 * d;
  float dp = (lat2 - lat1) * d, dl = (lon2 - lon1) * d;
  float a = sinf(dp / 2) * sinf(dp / 2) + cosf(p1) * cosf(p2) * sinf(dl / 2) * sinf(dl / 2);
  return 6371.0f * 2 * atan2f(sqrtf(a), sqrtf(1 - a));
}

int milesBetween(float lat, float lon) {
  if (!placeSet) return -1;
  return (int)(kmBetween(placeLat, placeLon, lat, lon) * 0.621371f + 0.5f);
}

const char *compassWord(float lat, float lon) {
  if (!placeSet) return "--";
  float d = 0.0174532925f;
  float y = sinf((lon - placeLon) * d) * cosf(lat * d);
  float x = cosf(placeLat * d) * sinf(lat * d) - sinf(placeLat * d) * cosf(lat * d) * cosf((lon - placeLon) * d);
  int deg = (int)(atan2f(y, x) * 57.2957795f);
  if (deg < 0) deg += 360;
  const char *w[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  return w[((deg + 22) / 45) & 7];
}

const char *wxWord() {
  int c = wxCode;
  if (c >= 95) return "THUNDER";
  if ((c >= 71 && c <= 77) || c == 85 || c == 86) return "SNOW";
  if (c >= 51 || (c >= 80 && c <= 82)) return "RAIN";
  if (c == 45 || c == 48) return "FOG";
  if (c >= 3) return "CLOUDY";
  if (c == 2) return "PARTLY";
  if (!wxDay) return "NIGHT";
  return "SUN";
}

void drawWxIcon(int cx, int cy) {
  const char *w = wxWord();
  if (!strcmp(w, "THUNDER")) {
    gfx->fillCircle(cx - 8, cy - 6, 8, COL_MID);
    gfx->fillCircle(cx + 4, cy - 8, 10, COL_MID);
    gfx->fillTriangle(cx - 2, cy + 2, cx + 8, cy + 2, cx, cy + 18, SUN_C);
  } else if (!strcmp(w, "RAIN") || !strcmp(w, "SNOW")) {
    gfx->fillCircle(cx - 8, cy - 8, 8, COL_MID);
    gfx->fillCircle(cx + 4, cy - 10, 10, COL_MID);
    uint16_t drop = !strcmp(w, "SNOW") ? COL_TXT : INK;
    gfx->fillCircle(cx - 8, cy + 8, 2, drop);
    gfx->fillCircle(cx, cy + 12, 2, drop);
    gfx->fillCircle(cx + 8, cy + 8, 2, drop);
  } else if (!strcmp(w, "CLOUDY") || !strcmp(w, "FOG")) {
    gfx->fillCircle(cx - 10, cy, 10, COL_MID);
    gfx->fillCircle(cx + 4, cy - 6, 12, COL_MID);
    gfx->fillCircle(cx + 16, cy + 2, 8, COL_MID);
  } else if (!strcmp(w, "PARTLY")) {
    gfx->fillCircle(cx - 8, cy - 4, 8, SUN_C);
    gfx->fillCircle(cx + 6, cy + 4, 10, COL_MID);
  } else if (!strcmp(w, "NIGHT")) {
    gfx->drawCircle(cx, cy, 14, COL_TXT);
    gfx->fillCircle(cx + 6, cy - 4, 12, COL_BG);
  } else {
    gfx->fillCircle(cx, cy, 10, SUN_C);
    for (int a = 0; a < 8; a++) {
      float r = a * 0.785398f;
      gfx->drawLine(cx + (int)(cosf(r) * 14), cy + (int)(sinf(r) * 14), cx + (int)(cosf(r) * 22),
                    cy + (int)(sinf(r) * 22), SUN_C);
    }
  }
}

void drawPulse(int cx, int cy, uint16_t col) {
  int phase = (int)((millis() / 90) % 20);
  gfx->fillCircle(cx, cy, 32, COL_DIM);
  gfx->drawCircle(cx, cy, 8 + phase, col);
  gfx->fillCircle(cx, cy, 4, col);
}

int countLocal() {
  int n = 0;
  for (int i = 0; i < nQuake; i++)
    if (quakes[i].local) n++;
  return n;
}

int newestLocal() {
  int best = -1;
  for (int i = 0; i < nQuake; i++) {
    if (!quakes[i].local) continue;
    if (best < 0 || quakes[i].when > quakes[best].when) best = i;
  }
  return best;
}

Quake *shownQuake() {
  if (pickBanner) return bannerOn ? &banner : nullptr;
  if (pick >= 0 && pick < nQuake) return &quakes[pick];
  return nullptr;
}

void adoptZone(const char *iana, int offsetSec) {
  char next[56];
  next[0] = 0;
  if (iana && iana[0]) {
    for (unsigned i = 0; i < sizeof(ZONES) / sizeof(ZONES[0]); i++) {
      if (!strcmp(ZONES[i].iana, iana)) {
        strlcpy(next, ZONES[i].posix, sizeof(next));
        break;
      }
    }
  }
  if (!next[0]) {
    int west = -offsetSec;
    int neg = west < 0;
    int a = neg ? -west : west;
    int h = a / 3600;
    int m = (a % 3600) / 60;
    if (m) snprintf(next, sizeof(next), "XXX%d:%02d", neg ? -h : h, m);
    else snprintf(next, sizeof(next), "XXX%d", neg ? -h : h);
  }
  if (strcmp(next, placeTz)) {
    strlcpy(placeTz, next, sizeof(placeTz));
    applyPlaceTz();
    savePrefs();
  }
}

bool copyQuoted(const char *p, const char *end, char *out, int n, const char **after) {
  while (p < end && (*p == ' ' || *p == '\n' || *p == '\r' || *p == ':')) p++;
  if (p + 4 <= end && !strncmp(p, "null", 4)) {
    out[0] = 0;
    if (after) *after = p + 4;
    return true;
  }
  if (p >= end || *p != '"') return false;
  p++;
  int i = 0;
  while (p < end && *p != '"') {
    if (i < n - 1) out[i++] = *p;
    p++;
  }
  out[i] = 0;
  if (p >= end || *p != '"') return false;
  if (after) *after = p + 1;
  return true;
}

bool jsonNum(const char *s, const char *end, const char *key, float *out, bool *present) {
  const char *p = strstr(s, key);
  if (!p || p >= end) return false;
  p += strlen(key);
  while (*p == ' ' || *p == ':') p++;
  if (!strncmp(p, "null", 4)) {
    if (present) *present = false;
    *out = 0;
    return true;
  }
  if (present) *present = true;
  *out = (float)atof(p);
  return true;
}

bool jsonLong(const char *s, const char *key, long long *out) {
  const char *p = strstr(s, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == ':') p++;
  if (*p == '-') p++;
  if (!isdigit((unsigned char)*p)) return false;
  long long v = 0;
  while (isdigit((unsigned char)*p)) {
    v = v * 10 + (*p - '0');
    p++;
  }
  *out = v;
  return true;
}

void noteHttp(HTTPClient &http) {
  http.setTimeout(20000);
  http.setConnectTimeout(5000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setReuse(false);
  http.setUserAgent("QuakeDesk/1.0 (desk display)");
}

bool httpGetBuf(const char *url, char *body, int cap, bool stopOnHold) {
  body[0] = 0;
  if (page == PG_WIFI) return false;
  if (WiFi.status() != WL_CONNECTED || cap < 8) return false;
  WiFiClientSecure cli;
  cli.setInsecure();
  HTTPClient http;
  noteHttp(http);
  bool ok = false;
  if (http.begin(cli, url)) {
    http.addHeader("Accept", "application/json");
    int code = http.GET();
    if (code == 200) {
      int got = 0;
      uint32_t t0 = millis();
      while (got < cap - 1 && millis() - t0 < (uint32_t)httpWaitMs) {
        if (page == PG_WIFI || (stopOnHold && netHold)) break;
        int n = http.getStream().available();
        if (n > 0) {
          if (n > 2048) n = 2048;
          if (got + n > cap - 1) n = cap - 1 - got;
          int r = http.getStream().readBytes(body + got, n);
          if (r <= 0) break;
          got += r;
          delay(1);
          continue;
        }
        if (!http.connected()) break;
        delay(2);
      }
      body[got] = 0;
      ok = got > 8 && page != PG_WIFI && !(stopOnHold && netHold);
    }
    http.end();
  }
  cli.stop();
  return ok;
}

bool httpGetText(const char *url, char *body, int cap) {
  body[0] = 0;
  if (page == PG_WIFI) return false;
  if (WiFi.status() != WL_CONNECTED || cap < 8) return false;
  WiFiClientSecure cli;
  cli.setInsecure();
  HTTPClient http;
  noteHttp(http);
  bool ok = false;
  if (http.begin(cli, url)) {
    http.addHeader("Accept", "text/plain");
    int code = http.GET();
    if (code == 200) {
      int got = 0;
      uint32_t t0 = millis();
      while (got < cap - 1 && millis() - t0 < 15000) {
        if (page == PG_WIFI) break;
        int n = http.getStream().available();
        if (n > 0) {
          if (got + n > cap - 1) n = cap - 1 - got;
          int r = http.getStream().readBytes(body + got, n);
          if (r <= 0) break;
          got += r;
          continue;
        }
        if (!http.connected()) break;
        delay(2);
      }
      body[got] = 0;
      ok = got > 0 && page != PG_WIFI;
    }
    http.end();
  }
  cli.stop();
  return ok;
}

void keepFault(Quake *dst, const Quake *oldq) {
  if (!oldq->detailTried || !oldq->id[0] || strcmp(oldq->id, dst->id)) return;
  dst->detailTried = true;
  strlcpy(dst->region, oldq->region, sizeof(dst->region));
  strlcpy(dst->fault, oldq->fault, sizeof(dst->fault));
}

int quakeBin(const Quake &q) {
  if (q.local) return 0;
  int x, y;
  if (usaPoint(q.lat, q.lon, &x, &y)) return 1;
  return 2;
}

int binCap(int bin) {
  if (bin == 0) return Q_LOCAL_MAX;
  if (bin == 1) return Q_USA_MAX;
  return Q_WORLD_MAX;
}

int oldestOf(int bin) {
  int idx = -1;
  for (int i = 0; i < nQuake; i++) {
    if (quakeBin(quakes[i]) != bin) continue;
    if (idx < 0 || quakes[i].when < quakes[idx].when) idx = i;
  }
  return idx;
}

int countBin(int bin) {
  int n = 0;
  for (int i = 0; i < nQuake; i++)
    if (quakeBin(quakes[i]) == bin) n++;
  return n;
}

void addQuake(const Quake &in) {
  for (int i = 0; i < nQuake; i++) {
    if (quakes[i].id[0] && !strcmp(quakes[i].id, in.id)) {
      Quake kept = quakes[i];
      quakes[i] = in;
      if (kept.local) quakes[i].local = true;
      keepFault(&quakes[i], &kept);
      return;
    }
  }
  int bin = quakeBin(in);
  int cap = binCap(bin);
  if (countBin(bin) < cap && nQuake < Q_MAX) {
    quakes[nQuake++] = in;
    return;
  }
  int idx = oldestOf(bin);
  if (idx < 0) return;
  if (in.when <= quakes[idx].when) return;
  quakes[idx] = in;
}

void considerBanner(const Quake &q) {
  if (q.mag < 5.0f) return;
  bool same = bannerOn && banner.id[0] && !strcmp(banner.id, q.id);
  if (!bannerOn || q.when > banner.when || same) {
    bool changed = !bannerOn || strcmp(banner.id, q.id) || banner.mag != q.mag;
    Quake kept = banner;
    banner = q;
    banner.local = false;
    if (same) keepFault(&banner, &kept);
    bannerOn = true;
    if (changed) saveBanner();
  }
}

void takeFeature(const char *slice, bool localFeed, float minMag) {
  if (!strstr(slice, "\"type\":\"earthquake\"")) return;
  float mag = 0;
  bool magOk = false;
  if (!jsonNum(slice, slice + strlen(slice), "\"mag\":", &mag, &magOk) || !magOk) return;
  if (mag < minMag) return;
  const char *c = strstr(slice, "\"coordinates\":[");
  if (!c) return;
  c += 15;
  float lon = (float)atof(c);
  const char *comma = strchr(c, ',');
  if (!comma) return;
  float lat = (float)atof(comma + 1);
  comma = strchr(comma + 1, ',');
  float depth = comma ? (float)atof(comma + 1) : 0;
  long long ms = 0;
  if (!jsonLong(slice, "\"time\":", &ms)) return;
  Quake q;
  memset(&q, 0, sizeof(q));
  q.mag = mag;
  q.depth = depth;
  q.lat = lat;
  q.lon = lon;
  q.when = (time_t)(ms / 1000LL);
  q.miles = milesBetween(lat, lon);
  q.local = localFeed;
  q.felt = -1;
  q.nst = -1;
  q.gap = -1;
  q.mmi10 = -1;
  float felt = 0, nst = 0, gap = 0, mmi = 0, tsunami = 0;
  bool present = false;
  if (jsonNum(slice, slice + strlen(slice), "\"felt\":", &felt, &present) && present) q.felt = (int)felt;
  if (jsonNum(slice, slice + strlen(slice), "\"nst\":", &nst, &present) && present) q.nst = (int)nst;
  if (jsonNum(slice, slice + strlen(slice), "\"gap\":", &gap, &present) && present) q.gap = (int)gap;
  if (jsonNum(slice, slice + strlen(slice), "\"mmi\":", &mmi, &present) && present) q.mmi10 = (int)(mmi * 10 + 0.5f);
  if (jsonNum(slice, slice + strlen(slice), "\"tsunami\":", &tsunami, &present) && present) q.tsunami = tsunami > 0;
  const char *end = slice + strlen(slice);
  const char *pk = strstr(slice, "\"place\":");
  if (pk) copyQuoted(pk + 8, end, q.place, sizeof(q.place), nullptr);
  const char *sk = strstr(slice, "\"status\":");
  if (sk) copyQuoted(sk + 9, end, q.status, sizeof(q.status), nullptr);
  const char *ak = strstr(slice, "\"alert\":");
  if (ak) copyQuoted(ak + 8, end, q.alert, sizeof(q.alert), nullptr);
  const char *mk = strstr(slice, "\"magType\":");
  if (mk) copyQuoted(mk + 10, end, q.magType, sizeof(q.magType), nullptr);
  const char *id = nullptr;
  for (const char *s = slice; (s = strstr(s, "\"id\":\"")); s += 6) id = s + 6;
  if (id) {
    int i = 0;
    while (id[i] && id[i] != '"' && i < (int)sizeof(q.id) - 1) {
      q.id[i] = id[i];
      i++;
    }
    q.id[i] = 0;
  }
  if (!q.id[0] || !q.place[0]) return;
  if (!localFeed) considerBanner(q);
  if (q.miles >= 0 && q.miles <= NEAR_MI) q.local = true;
  if (localFeed && !q.local) return;
  time_t now;
  if (liveClock(&now) && q.when + 3 * 86400 < now) return;
  addQuake(q);
}

void parseFeatures(const char *body, bool localFeed, float minMag) {
  const char *p = body;
  while ((p = strstr(p, "\"properties\":"))) {
    const char *next = strstr(p + 14, "\"properties\":");
    int n = next ? (int)(next - p) : (int)strlen(p);
    if (n > 2200) n = 2200;
    char slice[2208];
    memcpy(slice, p, n);
    slice[n] = 0;
    if (strstr(slice, "\"coordinates\":[")) takeFeature(slice, localFeed, minMag);
    if (!next) break;
    p = next;
  }
}

bool pullFeed(const char *url, bool localFeed, float minMag) {
  char *body = (char *)ps_malloc(110000);
  if (!body) return false;
  bool ok = httpGetBuf(url, body, 110000, true);
  if (ok) parseFeatures(body, localFeed, minMag);
  free(body);
  return ok;
}

void isoStart(char *out, int n) {
  time_t now = time(nullptr) - 3 * 86400;
  struct tm g;
  gmtime_r(&now, &g);
  snprintf(out, n, "%04d-%02d-%02dT%02d:%02d:%02d", g.tm_year + 1900, g.tm_mon + 1, g.tm_mday, g.tm_hour,
           g.tm_min, g.tm_sec);
}

void dropOld() {
  time_t now;
  if (!liveClock(&now)) return;
  time_t cut = now - 3 * 86400;
  int w = 0;
  for (int i = 0; i < nQuake; i++) {
    if (quakes[i].when >= cut) quakes[w++] = quakes[i];
  }
  nQuake = w;
}

bool pullQuakes() {
  if (!liveClock(nullptr)) return false;
  dropOld();
  char start[24];
  isoStart(start, sizeof(start));
  char url[360];
  bool any = false;
  if (placeSet) {
    snprintf(url, sizeof(url),
             "https://earthquake.usgs.gov/fdsnws/event/1/query?format=geojson&latitude=%.4f&longitude=%.4f"
             "&maxradiuskm=%.1f&minmagnitude=0.5&starttime=%s&orderby=time&limit=40",
             placeLat, placeLon, NEAR_KM, start);
    if (pullFeed(url, true, 0.5f)) any = true;
  }
  snprintf(url, sizeof(url),
           "https://earthquake.usgs.gov/fdsnws/event/1/query?format=geojson"
           "&minlatitude=18.7&maxlatitude=71.5&minlongitude=-170&maxlongitude=-66.5"
           "&minmagnitude=2.5&starttime=%s&orderby=time&limit=48",
           start);
  if (pullFeed(url, false, 2.5f)) any = true;
  snprintf(url, sizeof(url),
           "https://earthquake.usgs.gov/fdsnws/event/1/query?format=geojson&minmagnitude=5&starttime=%s"
           "&orderby=time&limit=36",
           start);
  if (pullFeed(url, false, 5.0f)) any = true;
  if (any) quakeOk = true;
  return any;
}

bool pullWeather() {
  if (!placeSet) return false;
  char url[360];
  snprintf(url, sizeof(url),
           "https://api.open-meteo.com/v1/forecast?latitude=%.4f&longitude=%.4f"
           "&current=temperature_2m,weather_code,is_day"
           "&daily=weather_code,temperature_2m_max,temperature_2m_min"
           "&temperature_unit=fahrenheit&timezone=auto&forecast_days=1",
           placeLat, placeLon);
  char body[2400];
  if (!httpGetBuf(url, body, sizeof(body), true)) return false;
  char iana[48];
  iana[0] = 0;
  const char *tz = strstr(body, "\"timezone\":");
  if (tz) copyQuoted(tz + 11, body + strlen(body), iana, sizeof(iana), nullptr);
  float off = 0;
  jsonNum(body, body + strlen(body), "\"utc_offset_seconds\":", &off, nullptr);
  adoptZone(iana, (int)off);
  float code = 0, day = 1, temp = 0, hi = 0, lo = 0;
  const char *cur = strstr(body, "\"current\":");
  if (!cur) return false;
  jsonNum(cur, body + strlen(body), "\"weather_code\":", &code, nullptr);
  jsonNum(cur, body + strlen(body), "\"is_day\":", &day, nullptr);
  jsonNum(cur, body + strlen(body), "\"temperature_2m\":", &temp, nullptr);
  const char *daily = strstr(body, "\"daily\":");
  if (daily) {
    const char *khi = strstr(daily, "\"temperature_2m_max\":");
    const char *klo = strstr(daily, "\"temperature_2m_min\":");
    const char *kc = strstr(daily, "\"weather_code\":");
    if (khi) {
      const char *b = strchr(khi, '[');
      if (b) hi = (float)atof(b + 1);
    }
    if (klo) {
      const char *b = strchr(klo, '[');
      if (b) lo = (float)atof(b + 1);
    }
    if (kc && (!khi || kc < khi)) {
      const char *b = strchr(kc, '[');
      if (b) code = (float)atof(b + 1);
    }
  }
  wxCode = (int)(code + 0.5f);
  wxDay = (int)day;
  wxTemp = (int)(temp >= 0 ? temp + 0.5f : temp - 0.5f);
  wxHi = (int)(hi >= 0 ? hi + 0.5f : hi - 0.5f);
  wxLo = (int)(lo >= 0 ? lo + 0.5f : lo - 0.5f);
  wxOk = true;
  return true;
}

bool pullZip() {
  if (strlen(zipBuf) != 5) {
    strlcpy(placeMsg, "5 digit zip", sizeof(placeMsg));
    return false;
  }
  char url[64];
  snprintf(url, sizeof(url), "https://api.zippopotam.us/us/%s", zipBuf);
  char body[700];
  if (!httpGetBuf(url, body, sizeof(body), false)) {
    strlcpy(placeMsg, "zip not found", sizeof(placeMsg));
    return false;
  }
  const char *nk = strstr(body, "\"place name\":");
  const char *lak = strstr(body, "\"latitude\":");
  const char *lok = strstr(body, "\"longitude\":");
  const char *st = strstr(body, "\"state abbreviation\":");
  if (!nk || !lak || !lok) {
    strlcpy(placeMsg, "zip not found", sizeof(placeMsg));
    return false;
  }
  char city[28], state[8], la[16], lo[16];
  const char *end = body + strlen(body);
  if (!copyQuoted(nk + 13, end, city, sizeof(city), nullptr)) return false;
  if (!copyQuoted(lak + 11, end, la, sizeof(la), nullptr)) return false;
  if (!copyQuoted(lok + 12, end, lo, sizeof(lo), nullptr)) return false;
  state[0] = 0;
  if (st) copyQuoted(st + 21, end, state, sizeof(state), nullptr);
  placeLat = (float)atof(la);
  placeLon = (float)atof(lo);
  if (state[0]) snprintf(placeName, sizeof(placeName), "%s, %s", city, state);
  else strlcpy(placeName, city, sizeof(placeName));
  strlcpy(placeZip, zipBuf, sizeof(placeZip));
  placeSet = true;
  snprintf(placeMsg, sizeof(placeMsg), "%s", placeName);
  return true;
}

void grabFault(const char *s, char *out, int n) {
  out[0] = 0;
  const char *f = strstr(s, " Fault");
  if (!f) f = strstr(s, " fault");
  if (!f) return;
  const char *a = f;
  int guard = 42;
  while (a > s && guard--) {
    char c = a[-1];
    if (c == '"' || c == '>' || c == '<' || c == '\n' || c == '{' || c == '}') break;
    a--;
  }
  while (*a == ' ') a++;
  int len = (int)(f + 6 - a);
  if (len < 6 || len > 80) return;
  if (len > n - 1) {
    a += len - (n - 1);
    len = n - 1;
  }
  memcpy(out, a, len);
  out[len] = 0;
}

void pullInfo() {
  Quake *q = shownQuake();
  if (!q) return;
  infoMsg[0] = 0;
  char url[180];
  char body[900];
  snprintf(url, sizeof(url),
           "https://earthquake.usgs.gov/ws/geoserve/regions.json?latitude=%.4f&longitude=%.4f&type=fe", q->lat,
           q->lon);
  if (httpGetBuf(url, body, sizeof(body), true)) {
    const char *fe = strstr(body, "\"fe\":");
    const char *nm = fe ? strstr(fe, "\"name\":") : nullptr;
    if (nm) copyQuoted(nm + 7, body + strlen(body), q->region, sizeof(q->region), nullptr);
  }
  if (q->id[0]) {
    snprintf(url, sizeof(url), "https://earthquake.usgs.gov/fdsnws/event/1/query?eventid=%s&format=geojson", q->id);
    WiFiClientSecure cli;
    cli.setInsecure();
    HTTPClient http;
    noteHttp(http);
    if (http.begin(cli, url)) {
      int code = http.GET();
      if (code == 200) {
        char win[240];
        int fill = 0;
        uint32_t t0 = millis();
        while (page != PG_WIFI && !netHold && millis() - t0 < 15000) {
          int n = http.getStream().available();
          if (n <= 0) {
            if (!http.connected()) break;
            delay(2);
            continue;
          }
          if (n > 80) n = 80;
          if (fill + n > (int)sizeof(win) - 1) {
            memmove(win, win + 80, fill - 80);
            fill -= 80;
          }
          int r = http.getStream().readBytes(win + fill, n);
          if (r <= 0) break;
          fill += r;
          win[fill] = 0;
          if (!q->fault[0]) grabFault(win, q->fault, sizeof(q->fault));
        }
      }
      http.end();
    }
    cli.stop();
  }
  q->detailTried = true;
  if (pickBanner && bannerOn) banner = *q;
  if (!q->fault[0]) strlcpy(infoMsg, "USGS did not name the fault", sizeof(infoMsg));
}

bool worldPlot(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t *bitmap) {
  if (!worldFb || !bitmap) return 0;
  for (uint16_t j = 0; j < h; j++) {
    int yy = y + j;
    if (yy < 0 || yy >= ISS_H) continue;
    for (uint16_t i = 0; i < w; i++) {
      int xx = x + i;
      if (xx < 0 || xx >= PW) continue;
      worldFb[yy * PW + xx] = bitmap[j * w + i];
    }
  }
  return 1;
}

bool jpgPlot(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t *bitmap) {
  if (!gfx || !bitmap || y >= jpgClipY) return 1;
  int hh = h;
  if (y + hh > jpgClipY) hh = jpgClipY - y;
  if (hh <= 0 || x >= PW) return 1;
  gfx->draw16bitRGBBitmap(x, y, bitmap, w, hh);
  return 1;
}

void buildWorld() {
  if (worldReady) return;
  if (!worldFb) worldFb = (uint16_t *)ps_malloc((size_t)PW * ISS_H * 2);
  if (!worldFb) return;
  memset(worldFb, 0, (size_t)PW * ISS_H * 2);
  TJpgDec.setJpgScale(1);
  TJpgDec.setCallback(worldPlot);
  TJpgDec.setSwapBytes(false);
  bool ok = TJpgDec.drawJpg(0, 0, WORLD_MAP_JPG, WORLD_MAP_JPG_LEN) == 0;
  if (!ok) {
    TJpgDec.setSwapBytes(true);
    ok = TJpgDec.drawJpg(0, 0, WORLD_MAP_JPG, WORLD_MAP_JPG_LEN) == 0;
    TJpgDec.setSwapBytes(false);
  }
  TJpgDec.setCallback(jpgPlot);
  if (!ok) return;
  worldReady = true;
}

int mapX(float lon) { return (int)((lon + 180.0f) * (PW / 360.0f)); }
int mapY(float lat, int y0, int h) { return y0 + (int)((72.0f - lat) * ((float)h / 134.0f)); }

void drawCoasts(int y0, int h, uint16_t edge) {
  for (unsigned s = 0; s < sizeof(COASTS) / sizeof(COASTS[0]); s++) {
    int px = -999, py = -999;
    for (int i = 0; i < 56; i += 2) {
      int lon = COASTS[s][i];
      int lat = COASTS[s][i + 1];
      if (lon == -127) break;
      int x = mapX((float)lon);
      int y = mapY((float)lat, y0, h);
      if (px > -900) gfx->drawLine(px, py, x, y, edge);
      px = x;
      py = y;
    }
  }
}

void drawWorldPhoto() {
  if (!worldReady || !worldFb) {
    gfx->fillRect(0, ISS_Y0, PW, ISS_H, RGB565(12, 38, 72));
    drawCoasts(ISS_Y0, ISS_H, RGB565(210, 210, 180));
    return;
  }
  for (int y = 0; y < ISS_H; y += 8) {
    int rows = 8;
    if (y + rows > ISS_H) rows = ISS_H - y;
    gfx->draw16bitRGBBitmap(0, ISS_Y0 + y, worldFb + y * PW, PW, rows);
  }
}

void drawWorldStrip(int y0, int h) {
  gfx->fillRect(0, y0, PW, h, RGB565(12, 38, 72));
  if (!worldReady || !worldFb || h <= 0) return;
  for (int y = 0; y < h; y++) {
    int src = y * ISS_H / h;
    if (src >= ISS_H) src = ISS_H - 1;
    gfx->draw16bitRGBBitmap(0, y0 + y, worldFb + src * PW, PW, 1);
  }
}

bool usaPoint(float lat, float lon, int *sx, int *sy) {
  float ix, iy;
  if (lat >= 51.0f && lat <= 71.5f && lon >= -170.0f && lon <= -129.0f) {
    ix = 16.0f + (lon + 170.0f) / 41.0f * 152.0f;
    iy = 16.0f + (71.5f - lat) / 20.5f * 112.0f;
  } else if (lat >= 18.7f && lat <= 22.4f && lon >= -160.3f && lon <= -154.7f) {
    ix = 16.0f + (lon + 160.3f) / 5.6f * 152.0f;
    iy = 156.0f + (22.4f - lat) / 3.7f * 108.0f;
  } else if (lat >= 24.2f && lat <= 49.6f && lon >= -125.0f && lon <= -66.5f) {
    ix = 188.0f + (lon + 125.0f) / 58.5f * 604.0f;
    iy = 8.0f + (49.6f - lat) / 25.4f * 264.0f;
  } else
    return false;
  int x = (int)ix;
  int y = 52 + (int)iy;
  if (x < 4 || x >= PW - 4 || y < 56 || y >= 340) return false;
  *sx = x;
  *sy = y;
  return true;
}

void dash(int x0, int y0, int x1, int y1, uint16_t c) {
  for (int i = 0; i < 16; i += 2) {
    float a = i / 16.0f;
    float b = (i + 1) / 16.0f;
    gfx->drawLine(x0 + (int)((x1 - x0) * a), y0 + (int)((y1 - y0) * a), x0 + (int)((x1 - x0) * b),
                  y0 + (int)((y1 - y0) * b), c);
  }
}

void drawLegend(int y) {
  gfx->setTextSize(2);
  int x = 16;
  float ms[4] = {1.2f, 3.0f, 5.0f, 6.5f};
  const char *ws[4] = {"<2.5", "2.5+", "4.5+", "6+"};
  for (int i = 0; i < 4; i++) {
    gfx->fillCircle(x + 8, y + 8, 6, magColor(ms[i]));
    gfx->setTextColor(COL_TXT, COL_BG);
    gfx->setCursor(x + 20, y);
    gfx->print(ws[i]);
    x += 120;
  }
  gfx->setTextColor(COL_MID, COL_BG);
  gfx->setCursor(520, y);
  gfx->print("3 days");
}

void plotStored(bool usa, int y0) {
  nQDots = 0;
  int hx = -1, hy = -1;
  if (placeSet) {
    if (usa) usaPoint(placeLat, placeLon, &hx, &hy);
    else {
      hx = mapX(placeLon);
      hy = mapY(placeLat, y0, ISS_H);
    }
    if (hx >= 0) gfx->fillCircle(hx, hy, 5, RGB565(255, 70, 180));
  }
  int hi = pick >= 0 && pick < nQuake ? pick : newestLocal();
  int hx2 = -1, hy2 = -1;
  for (int i = 0; i < nQuake; i++) {
    int x, y;
    bool on = usa ? usaPoint(quakes[i].lat, quakes[i].lon, &x, &y)
                  : (x = mapX(quakes[i].lon), y = mapY(quakes[i].lat, y0, ISS_H), y >= y0 && y < y0 + ISS_H);
    if (!on) continue;
    uint16_t mc = magColor(quakes[i].mag);
    gfx->fillCircle(x, y, quakes[i].mag >= 6 ? 12 : 8, mc);
    if (i == hi) {
      gfx->drawCircle(x, y, 16, COL_HOT);
      hx2 = x;
      hy2 = y;
    }
    if (nQDots < Q_MAX) {
      qDots[nQDots].x = x;
      qDots[nQDots].y = y;
      qDots[nQDots].i = i;
      nQDots++;
    }
  }
  if (hx >= 0 && hx2 >= 0) dash(hx, hy, hx2, hy2, COL_TXT);
}

int dotAt(int x, int y) {
  int near[Q_MAX];
  int n = 0;
  int best = -1;
  int bestD = 48 * 48;
  for (int i = 0; i < nQDots; i++) {
    int dx = x - qDots[i].x;
    int dy = y - qDots[i].y;
    int d = dx * dx + dy * dy;
    if (d > 48 * 48) continue;
    if (n < Q_MAX) near[n++] = qDots[i].i;
    if (best < 0 || d < bestD) {
      bestD = d;
      best = qDots[i].i;
    }
  }
  if (n == 0) return -1;
  int at = -1;
  for (int i = 0; i < n; i++)
    if (near[i] == mapPick) at = i;
  int pick = at < 0 ? best : near[(at + 1) % n];
  mapPick = pick;
  return pick;
}

void drawTop(const char *title) {
  chip(8, 8, 120, 36, "< BACK", false);
  chip(640, 8, 152, 36, "HOME", true);
  gfx->setTextColor(SUN_C, COL_BG);
  gfx->setTextSize(2);
  centre(title, 390, 16);
}

void drawClockBlock() {
  gfx->fillRect(0, 44, 800, 112, COL_BG);
  if (!placeTz[0]) {
    gfx->setTextColor(COL_MID, COL_BG);
    gfx->setTextSize(3);
    centre(placeSet ? "internet clock" : "set a zip", 400, 78);
    return;
  }
  if (!liveClock(nullptr)) {
    gfx->setTextColor(COL_MID, COL_BG);
    gfx->setTextSize(3);
    centre("internet clock", 400, 78);
    return;
  }
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  char line[24];
  fmtHm(t.tm_hour, t.tm_min, line, sizeof(line));
  gfx->setTextColor(COL_TXT, COL_BG);
  gfx->setTextSize(8);
  centre(line, 400, 46);
  snprintf(line, sizeof(line), "%s %s %d", WDAY[t.tm_wday], MON[t.tm_mon], t.tm_mday);
  gfx->setTextColor(INK, COL_BG);
  gfx->setTextSize(3);
  centre(line, 400, 118);
  shownMin = t.tm_hour * 60 + t.tm_min;
}

void drawNearCard() {
  gfx->fillRoundRect(12, 164, 380, 156, 8, COL_DIM);
  gfx->setTextColor(INK, COL_DIM);
  gfx->setTextSize(2);
  gfx->setCursor(24, 172);
  gfx->print("WITHIN 150 MILES");
  int n = countLocal();
  int i = newestLocal();
  char line[48];
  if (!placeSet) {
    gfx->setTextColor(COL_MID, COL_DIM);
    gfx->setCursor(24, 214);
    gfx->print("set a zip");
  } else if (!quakeOk) {
    gfx->setTextColor(COL_MID, COL_DIM);
    gfx->setCursor(24, 214);
    gfx->print("loading usgs");
  } else if (i < 0) {
    gfx->setTextColor(COL_UP, COL_DIM);
    gfx->setTextSize(3);
    gfx->setCursor(24, 210);
    gfx->print("NONE");
    gfx->setTextSize(2);
    gfx->setTextColor(COL_MID, COL_DIM);
    gfx->setCursor(24, 248);
    gfx->print("in the last 3 days");
  } else {
    uint16_t mc = magColor(quakes[i].mag);
    gfx->setTextColor(mc, COL_DIM);
    gfx->setTextSize(4);
    snprintf(line, sizeof(line), "M%.1f", quakes[i].mag);
    gfx->setCursor(24, 204);
    gfx->print(line);
    gfx->setTextSize(2);
    gfx->setTextColor(COL_TXT, COL_DIM);
    gfx->setCursor(150, 214);
    snprintf(line, sizeof(line), "%d", n);
    gfx->print(line);
    gfx->setCursor(24, 252);
    char shortp[22];
    strlcpy(shortp, quakes[i].place, sizeof(shortp));
    gfx->print(shortp);
    char age[16];
    quakeAge(quakes[i].when, age, sizeof(age));
    gfx->setTextColor(COL_MID, COL_DIM);
    gfx->setCursor(24, 278);
    snprintf(line, sizeof(line), "%d mi   %s", quakes[i].miles, age);
    gfx->print(line);
    drawPulse(330, 242, mc);
  }
}

void drawWorldCard() {
  gfx->fillRoundRect(408, 164, 380, 156, 8, COL_DIM);
  gfx->setTextColor(COL_AMB, COL_DIM);
  gfx->setTextSize(2);
  gfx->setCursor(420, 172);
  gfx->print("WORLD  M5 AND UP");
  char line[48];
  if (!bannerOn) {
    gfx->setTextColor(COL_MID, COL_DIM);
    gfx->setCursor(420, 220);
    gfx->print(quakeOk ? "none yet" : "loading usgs");
  } else {
    uint16_t mc = magColor(banner.mag);
    gfx->setTextColor(mc, COL_DIM);
    gfx->setTextSize(4);
    snprintf(line, sizeof(line), "M%.1f", banner.mag);
    gfx->setCursor(420, 204);
    gfx->print(line);
    gfx->setTextSize(2);
    gfx->setTextColor(COL_TXT, COL_DIM);
    char shortp[22];
    strlcpy(shortp, banner.place, sizeof(shortp));
    gfx->setCursor(420, 252);
    gfx->print(shortp);
    char age[16];
    quakeAge(banner.when, age, sizeof(age));
    gfx->setTextColor(COL_MID, COL_DIM);
    gfx->setCursor(420, 278);
    int mi = banner.miles >= 0 ? banner.miles : milesBetween(banner.lat, banner.lon);
    if (mi >= 0) snprintf(line, sizeof(line), "%d mi   %s", mi, age);
    else snprintf(line, sizeof(line), "%s", age);
    gfx->print(line);
    drawPulse(726, 242, mc);
  }
}

void drawWxStrip() {
  gfx->fillRoundRect(12, 332, 776, 78, 8, COL_DIM);
  if (!wxOk) {
    gfx->setTextColor(COL_MID, COL_DIM);
    gfx->setTextSize(2);
    gfx->setCursor(28, 358);
    gfx->print(placeSet ? "today's forecast" : "set a zip for the forecast");
    return;
  }
  drawWxIcon(56, 370);
  char line[24];
  snprintf(line, sizeof(line), "%d", showDeg(wxTemp));
  gfx->setTextColor(COL_TXT, COL_DIM);
  gfx->setTextSize(5);
  gfx->setCursor(100, 348);
  gfx->print(line);
  gfx->setTextSize(2);
  gfx->setCursor(210, 356);
  gfx->print(useC ? "C" : "F");
  gfx->setTextColor(COL_DN, COL_DIM);
  snprintf(line, sizeof(line), "HI %d", showDeg(wxHi));
  gfx->setCursor(280, 348);
  gfx->print(line);
  gfx->setTextColor(INK, COL_DIM);
  snprintf(line, sizeof(line), "LO %d", showDeg(wxLo));
  gfx->setCursor(400, 348);
  gfx->print(line);
  gfx->setTextColor(SUN_C, COL_DIM);
  gfx->setCursor(540, 348);
  gfx->print(wxWord());
  gfx->setTextColor(COL_MID, COL_DIM);
  gfx->setCursor(280, 376);
  gfx->print("TODAY");
}

void drawHome() {
  netHold = false;
  page = PG_HOME;
  gfx->setTextWrap(false);
  gfx->fillScreen(COL_BG);
  gfx->setTextColor(SUN_C, COL_BG);
  gfx->setTextSize(2);
  gfx->setCursor(12, 12);
  gfx->print(placeSet ? placeName : "SET ZIP");
  chip(620, 6, 168, 34, "WIFI", false);
  drawClockBlock();
  drawNearCard();
  drawWorldCard();
  drawWxStrip();
  chip(12, 424, 180, 46, "LIST", false);
  chip(206, 424, 180, 46, "USA", false);
  chip(400, 424, 180, 46, "WORLD", false);
  chip(594, 424, 194, 46, "SET", false);
}

void filtered(int *idx, int *n) {
  *n = 0;
  for (int i = 0; i < nQuake; i++) {
    if (listFilt == FILT_NEAR && !quakes[i].local) continue;
    if (listFilt == FILT_BIG && quakes[i].mag < 5.0f) continue;
    idx[*n] = i;
    (*n)++;
  }
  for (int a = 0; a < *n; a++) {
    for (int b = a + 1; b < *n; b++) {
      if (quakes[idx[b]].when > quakes[idx[a]].when) {
        int t = idx[a];
        idx[a] = idx[b];
        idx[b] = t;
      }
    }
  }
}

void drawList() {
  page = PG_LIST;
  gfx->fillScreen(COL_BG);
  chip(8, 8, 110, 36, "< BACK", false);
  chip(128, 8, 100, 36, "ALL", listFilt == FILT_ALL);
  chip(236, 8, 110, 36, "NEAR", listFilt == FILT_NEAR);
  chip(354, 8, 90, 36, "M5+", listFilt == FILT_BIG);
  int idx[Q_MAX];
  int n = 0;
  filtered(idx, &n);
  int pages = n > 0 ? (n + 7) / 8 : 1;
  if (pages > 4) pages = 4;
  if (listPage >= pages) listPage = pages - 1;
  if (listPage < 0) listPage = 0;
  char pg[16];
  snprintf(pg, sizeof(pg), "PAGE %d", listPage + 1);
  chip(560, 8, 230, 36, n > 8 ? pg : "3 DAYS", n > 8);
  if (!n) {
    gfx->setTextColor(COL_MID, COL_BG);
    gfx->setTextSize(2);
    centre(quakeOk ? "none in this list" : "loading usgs", 400, 220);
    return;
  }
  int start = listPage * 8;
  int rows = n - start;
  if (rows > 8) rows = 8;
  for (int r = 0; r < rows; r++) {
    int i = idx[start + r];
    int y = 54 + r * 52;
    uint16_t row = (r % 2) ? COL_BG : COL_DIM;
    gfx->fillRect(12, y, 776, 48, row);
    char line[72];
    gfx->setTextSize(3);
    gfx->setTextColor(magColor(quakes[i].mag), row);
    gfx->setCursor(20, y + 10);
    snprintf(line, sizeof(line), "M%.1f", quakes[i].mag);
    gfx->print(line);
    int bar = (int)(quakes[i].mag * 16);
    if (bar > 120) bar = 120;
    gfx->fillRect(130, y + 40, bar, 4, magColor(quakes[i].mag));
    gfx->setTextSize(2);
    gfx->setTextColor(COL_TXT, row);
    char shortp[28];
    strlcpy(shortp, quakes[i].place, sizeof(shortp));
    gfx->setCursor(150, y + 4);
    gfx->print(shortp);
    char age[16];
    quakeAge(quakes[i].when, age, sizeof(age));
    if (quakes[i].miles >= 0)
      snprintf(line, sizeof(line), "%d mi   %.0f km   %s%s", quakes[i].miles, quakes[i].depth, age,
               quakes[i].tsunami ? "   TSUNAMI" : "");
    else
      snprintf(line, sizeof(line), "%.0f km deep   %s%s", quakes[i].depth, age, quakes[i].tsunami ? "   TSUNAMI" : "");
    gfx->setTextColor(quakes[i].tsunami ? COL_DN : COL_MID, row);
    gfx->setCursor(150, y + 24);
    gfx->print(line);
  }
}

void fact(int x, int y, const char *k, const char *v) {
  gfx->setTextSize(2);
  gfx->setTextColor(COL_MID, COL_BG);
  gfx->setCursor(x, y);
  gfx->print(k);
  gfx->setTextColor(COL_TXT, COL_BG);
  gfx->setCursor(x + 130, y);
  gfx->print(v);
}

void drawDetail() {
  page = PG_DETAIL;
  gfx->fillScreen(COL_BG);
  chip(8, 8, 120, 36, "< BACK", false);
  chip(140, 8, 120, 36, "USA", false);
  chip(272, 8, 150, 36, "WORLD", false);
  chip(640, 8, 152, 36, "HOME", true);
  Quake *q = shownQuake();
  if (!q) {
    gfx->setTextColor(COL_MID, COL_BG);
    gfx->setTextSize(2);
    centre("pick a quake", 400, 200);
    return;
  }
  char line[80];
  char age[16];
  quakeAge(q->when, age, sizeof(age));
  gfx->setTextColor(magColor(q->mag), COL_BG);
  gfx->setTextSize(5);
  snprintf(line, sizeof(line), "M%.1f", q->mag);
  gfx->setCursor(16, 54);
  gfx->print(line);
  gfx->setTextSize(2);
  gfx->setTextColor(COL_TXT, COL_BG);
  gfx->setCursor(220, 62);
  gfx->print(age);
  if (q->magType[0]) {
    gfx->setCursor(360, 62);
    gfx->print(q->magType);
  }
  gfx->setCursor(16, 112);
  gfx->print(q->place);
  if (liveClock(nullptr) && q->when) {
    struct tm t;
    localtime_r(&q->when, &t);
    char hm[16];
    fmtHm(t.tm_hour, t.tm_min, hm, sizeof(hm));
    snprintf(line, sizeof(line), "%s %s %d  %s", WDAY[t.tm_wday], MON[t.tm_mon], t.tm_mday, hm);
    gfx->setTextColor(INK, COL_BG);
    gfx->setCursor(16, 138);
    gfx->print(line);
  }
  char coord[40], depth[28], dist[24], wave[24], felt[16], stat[24];
  snprintf(coord, sizeof(coord), "%.3f%c %.3f%c", fabsf(q->lat), q->lat >= 0 ? 'N' : 'S', fabsf(q->lon),
           q->lon >= 0 ? 'E' : 'W');
  const char *deep = q->depth < 70 ? "shallow" : (q->depth < 300 ? "mid" : "deep");
  snprintf(depth, sizeof(depth), "%.0f km %s", q->depth, deep);
  int mi = q->miles >= 0 ? q->miles : milesBetween(q->lat, q->lon);
  if (mi >= 0) snprintf(dist, sizeof(dist), "%d mi %s", mi, compassWord(q->lat, q->lon));
  else strlcpy(dist, "--", sizeof(dist));
  if (mi >= 0) {
    int mins = (int)((mi * 1.60934f) / 3.5f / 60.0f + 0.5f);
    if (mins < 1) strlcpy(wave, "under 1 min EST", sizeof(wave));
    else snprintf(wave, sizeof(wave), "%d min EST", mins);
  } else
    strlcpy(wave, "--", sizeof(wave));
  if (q->felt >= 0) snprintf(felt, sizeof(felt), "%d reports", q->felt);
  else strlcpy(felt, "--", sizeof(felt));
  if (q->nst >= 0) snprintf(stat, sizeof(stat), "%d stations", q->nst);
  else strlcpy(stat, "--", sizeof(stat));
  fact(16, 170, "WHERE", coord);
  fact(420, 170, "DEPTH", depth);
  fact(16, 198, "FROM YOU", dist);
  fact(420, 198, "WAVE", wave);
  fact(16, 226, "FELT", felt);
  fact(420, 226, "STATUS", q->status[0] ? q->status : "--");
  fact(16, 254, "REGION", q->region[0] ? q->region : (q->detailTried ? "--" : "looking up"));
  fact(420, 254, "SHAKING", q->mmi10 >= 0 ? "" : "--");
  if (q->mmi10 >= 0) {
    snprintf(line, sizeof(line), "MMI %.1f", q->mmi10 / 10.0f);
    gfx->setTextColor(COL_TXT, COL_BG);
    gfx->setCursor(550, 254);
    gfx->print(line);
  }
  gfx->setTextColor(COL_MID, COL_BG);
  gfx->setCursor(16, 286);
  gfx->print("FAULT");
  gfx->setTextColor(q->fault[0] ? COL_TXT : COL_MID, COL_BG);
  gfx->setCursor(146, 286);
  if (q->fault[0]) gfx->print(q->fault);
  else gfx->print(q->detailTried ? "USGS did not name the fault" : "looking up");
  gfx->setTextColor(q->tsunami ? COL_DN : COL_MID, COL_BG);
  gfx->setCursor(16, 314);
  gfx->print(q->tsunami ? "TSUNAMI FLAG" : "no tsunami flag");
  if (q->alert[0]) {
    gfx->setCursor(280, 314);
    snprintf(line, sizeof(line), "alert %s", q->alert);
    gfx->print(line);
  }
  drawWorldStrip(344, 136);
  int x = mapX(q->lon);
  int y = mapY(q->lat, 344, 136);
  gfx->fillCircle(x, y, 6, magColor(q->mag));
  gfx->drawCircle(x, y, 11, COL_HOT);
  if (placeSet) {
    int hx = mapX(placeLon);
    int hy = mapY(placeLat, 344, 136);
    gfx->fillCircle(hx, hy, 4, RGB565(255, 70, 180));
    dash(hx, hy, x, y, COL_TXT);
  }
}

void drawUsa() {
  page = PG_USA;
  gfx->fillScreen(COL_BG);
  drawTop("USA");
  jpgClipY = 348;
  TJpgDec.setJpgScale(1);
  TJpgDec.setCallback(jpgPlot);
  TJpgDec.setSwapBytes(false);
  bool ok = TJpgDec.drawJpg(0, 52, USA_MAP_JPG, USA_MAP_JPG_LEN) == 0;
  if (!ok) {
    TJpgDec.setSwapBytes(true);
    ok = TJpgDec.drawJpg(0, 52, USA_MAP_JPG, USA_MAP_JPG_LEN) == 0;
    TJpgDec.setSwapBytes(false);
  }
  jpgClipY = 470;
  if (!ok) gfx->fillRect(0, 52, PW, 280, RGB565(12, 48, 90));
  plotStored(true, 0);
  drawLegend(400);
  gfx->setTextColor(COL_MID, COL_BG);
  gfx->setTextSize(2);
  centre("tap a dot", 400, 440);
}

void drawWorld() {
  page = PG_WORLD;
  gfx->fillScreen(COL_BG);
  drawTop("WORLD");
  drawWorldPhoto();
  plotStored(false, ISS_Y0);
  drawLegend(300);
  gfx->setTextColor(COL_MID, COL_BG);
  gfx->setTextSize(2);
  centre("tap a dot", 400, 440);
}

void drawKey(int x, int y, int w, int h, const char *t) {
  gfx->fillRoundRect(x, y, w, h, 4, COL_DIM);
  gfx->setTextColor(COL_TXT, COL_DIM);
  gfx->setTextSize(2);
  centre(t, x + w / 2, y + h / 2 - 8);
}

void drawRow(const char *s, int y) {
  int n = (int)strlen(s);
  for (int i = 0; i < n; i++) {
    char t[2] = {s[i], 0};
    drawKey(i * KW + 2, y, KW - 6, 40, t);
  }
}

void drawKeys() {
  bool sh = keyShift && *keyShift;
  bool sy = keySym && *keySym;
  drawRow("1234567890", 200);
  drawRow(sy ? "!@#$%^&*()" : (sh ? "QWERTYUIOP" : "qwertyuiop"), 248);
  drawRow(sy ? "-_=+[]{};'" : (sh ? "ASDFGHJKL" : "asdfghjkl"), 296);
  drawRow(sy ? ",.<>/?\\|~`" : (sh ? "ZXCVBNM.@-" : "zxcvbnm.@-"), 344);
  drawKey(722, 296, 70, 40, "DEL");
  chip(8, 392, 120, 36, sh ? "ABC" : "abc", sh);
  chip(140, 392, 400, 36, "SPACE", false);
  chip(552, 392, 120, 36, sy ? "ABC" : "!#", sy);
}

void keyAppend(char ch) {
  if (!keyDest || keyCap < 2) return;
  int L = (int)strlen(keyDest);
  if (L < keyCap - 1) {
    keyDest[L] = ch;
    keyDest[L + 1] = 0;
  }
}

void keyDel() {
  if (!keyDest) return;
  int L = (int)strlen(keyDest);
  if (L) keyDest[L - 1] = 0;
}

bool hitRow(int x, int y, const char *s, int y0) {
  if (y < y0 || y >= y0 + 44) return false;
  int i = x / KW;
  int n = (int)strlen(s);
  if (i < 0 || i >= n) return false;
  keyAppend(s[i]);
  if (keyShift && *keyShift && s[i] >= 'A' && s[i] <= 'Z') *keyShift = false;
  return true;
}

bool hitKeys(int x, int y) {
  bool sh = keyShift && *keyShift;
  bool sy = keySym && *keySym;
  const char *r0 = "1234567890";
  const char *r1 = sy ? "!@#$%^&*()" : (sh ? "QWERTYUIOP" : "qwertyuiop");
  const char *r2 = sy ? "-_=+[]{};'" : (sh ? "ASDFGHJKL" : "asdfghjkl");
  const char *r3 = sy ? ",.<>/?\\|~`" : (sh ? "ZXCVBNM.@-" : "zxcvbnm.@-");
  if (hit(x, y, 722, 296, 792, 336)) {
    keyDel();
    return true;
  }
  if (hit(x, y, 8, 392, 128, 428)) {
    if (keyShift) *keyShift = !*keyShift;
    if (keySym) *keySym = false;
    return true;
  }
  if (hit(x, y, 140, 392, 540, 428)) {
    keyAppend(' ');
    return true;
  }
  if (hit(x, y, 552, 392, 672, 428)) {
    if (keySym) *keySym = !*keySym;
    if (keyShift) *keyShift = false;
    return true;
  }
  return hitRow(x, y, r0, 200) || hitRow(x, y, r1, 248) || hitRow(x, y, r2, 296) || hitRow(x, y, r3, 344);
}

void startWifiScan() {
  nWifiScan = 0;
  wifiScanTop = 0;
  wifiScanBusy = true;
  strlcpy(wifiMsg, "scanning", sizeof(wifiMsg));
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, false);
  WiFi.scanDelete();
  WiFi.scanNetworks(true, false);
}

void pollWifiScan() {
  if (!wifiScanBusy) return;
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) return;
  wifiScanBusy = false;
  if (n < 0) n = 0;
  nWifiScan = 0;
  for (int i = 0; i < n && nWifiScan < 16; i++) {
    String s = WiFi.SSID(i);
    if (!s.length()) continue;
    strlcpy(wifiScan[nWifiScan], s.c_str(), 33);
    nWifiScan++;
  }
  WiFi.scanDelete();
  wifiScanTop = 0;
  if (nWifiScan) wifiMsg[0] = 0;
  else strlcpy(wifiMsg, "none found", sizeof(wifiMsg));
  if (page == PG_WIFI) drawWifi();
}

void drawWifi() {
  netHold = true;
  netPend = NET_NONE;
  page = PG_WIFI;
  gfx->fillScreen(COL_BG);
  chip(8, 8, 140, 36, "< BACK", false);
  gfx->setTextColor(SUN_C, COL_BG);
  gfx->setTextSize(2);
  centre("JOIN WIFI", 400, 16);
  chip(660, 8, 132, 36, "SCAN", wifiScanBusy);
  chip(8, 52, 56, 36, "<", false);
  chip(736, 52, 56, 36, ">", false);
  for (int i = 0; i < 2; i++) {
    int idx = wifiScanTop + i;
    if (idx >= nWifiScan) break;
    char shown[18];
    strlcpy(shown, wifiScan[idx], sizeof(shown));
    chip(72 + i * 328, 52, 320, 36, shown, !strcmp(wifiScan[idx], wifiSsid));
  }
  if (wifiMsg[0] && nWifiScan == 0) {
    gfx->setTextColor(COL_HOT, COL_BG);
    centre(wifiMsg, 400, 60);
  }
  gfx->setTextColor(COL_MID, COL_BG);
  gfx->setCursor(16, 110);
  gfx->print("NAME");
  gfx->setCursor(16, 158);
  gfx->print("PASS");
  gfx->fillRoundRect(120, 100, 660, 40, 6, wifiFocus ? COL_DIM : COL_HOT);
  gfx->fillRoundRect(120, 148, 660, 40, 6, wifiFocus ? COL_HOT : COL_DIM);
  gfx->setTextSize(2);
  gfx->setTextColor(wifiFocus ? COL_TXT : COL_BG, wifiFocus ? COL_DIM : COL_HOT);
  gfx->setCursor(132, 110);
  gfx->print(wifiSsid[0] ? wifiSsid : "network");
  gfx->setTextColor(wifiFocus ? COL_BG : COL_TXT, wifiFocus ? COL_HOT : COL_DIM);
  gfx->setCursor(132, 158);
  if (!wifiPass[0]) gfx->print("password");
  else {
    int L = (int)strlen(wifiPass);
    gfx->print(L > 36 ? wifiPass + (L - 36) : wifiPass);
  }
  keyDest = wifiFocus ? wifiPass : wifiSsid;
  keyCap = wifiFocus ? (int)sizeof(wifiPass) : (int)sizeof(wifiSsid);
  keyShift = &wifiShift;
  keySym = &wifiSym;
  drawKeys();
  chip(8, 436, 240, 36, "SAVE", false);
  chip(270, 436, 240, 36, "CLEAR", false);
  gfx->setTextColor(COL_MID, COL_BG);
  if (wifiMsg[0]) centre(wifiMsg, 640, 444);
}

void drawPlace() {
  netHold = true;
  netPend = NET_NONE;
  page = PG_PLACE;
  gfx->fillScreen(COL_BG);
  chip(8, 8, 140, 36, "< BACK", false);
  gfx->setTextColor(SUN_C, COL_BG);
  gfx->setTextSize(2);
  centre("ZIP CODE", 400, 16);
  gfx->fillRoundRect(200, 60, 400, 48, 6, COL_DIM);
  gfx->setTextColor(COL_TXT, COL_DIM);
  gfx->setTextSize(4);
  centre(zipBuf[0] ? zipBuf : "-----", 400, 70);
  const char *rows[4] = {"123", "456", "789", "0"};
  for (int r = 0; r < 4; r++) {
    int n = (int)strlen(rows[r]);
    for (int c = 0; c < n; c++) {
      char t[2] = {rows[r][c], 0};
      int x = n == 1 ? 300 : 180 + c * 150;
      drawKey(x, 130 + r * 58, 130, 50, t);
    }
  }
  chip(40, 370, 200, 48, "DEL", false);
  chip(280, 370, 220, 48, "SEARCH", false);
  chip(530, 370, 230, 48, "SAVE", false);
  gfx->setTextColor(COL_TXT, COL_BG);
  gfx->setTextSize(2);
  centre(placeMsg[0] ? placeMsg : "US zip.", 400, 440);
  keyDest = zipBuf;
  keyCap = 6;
}

void drawSet() {
  page = PG_SET;
  gfx->fillScreen(COL_BG);
  drawTop("SETUP");
  gfx->setTextColor(COL_MID, COL_BG);
  gfx->setTextSize(2);
  gfx->setCursor(24, 70);
  gfx->print("LOOK");
  chip(160, 58, 180, 44, "DARK", !dayMode);
  chip(360, 58, 180, 44, "LIGHT", dayMode);
  gfx->setCursor(24, 130);
  gfx->print("LAMP");
  chip(160, 118, 140, 44, "DIM", blLevel == 0);
  chip(320, 118, 140, 44, "MID", blLevel == 1);
  chip(480, 118, 180, 44, "BRIGHT", blLevel == 2);
  gfx->setCursor(24, 190);
  gfx->print("TEMP");
  chip(160, 178, 180, 44, "F", !useC);
  chip(360, 178, 180, 44, "C", useC);
  chip(160, 250, 220, 48, "ABOUT", false);
  chip(400, 250, 220, 48, "WIFI", false);
  chip(160, 320, 460, 48, "ZIP CODE", false);
  chip(160, 390, 460, 48, "FACTORY RESET", false);
  gfx->setTextColor(COL_MID, COL_BG);
  centre("clears this desk only", 400, 448);
}

void drawOtaStatus() {
  if (page != PG_ABOUT) return;
  gfx->fillRect(20, 300, 760, 140, COL_BG);
  gfx->setTextColor(COL_MID, COL_BG);
  gfx->setTextSize(2);
  centre(otaMsg[0] ? otaMsg : "check for updates", 400, 320);
  if (otaPct >= 0) {
    int w = (720 * constrain(otaPct, 0, 100)) / 100;
    gfx->drawRect(40, 370, 720, 18, COL_DIM);
    if (w > 0) gfx->fillRect(40, 370, w, 18, COL_HOT);
  }
  gfx->setTextColor(COL_MID, COL_BG);
  centre("USGS reports after the quake. Not a warning alarm.", 400, 420);
}

void drawAbout() {
  page = PG_ABOUT;
  gfx->fillScreen(COL_BG);
  drawTop("ABOUT");
  gfx->setTextColor(COL_TXT, COL_BG);
  gfx->setTextSize(3);
  char ver[24];
  snprintf(ver, sizeof(ver), "version  %s", SKY_VER);
  centre(ver, 400, 80);
  gfx->setTextSize(2);
  gfx->setTextColor(COL_MID, COL_BG);
  centre("Quake Desk  4.3 inch", 400, 130);
  chip(170, 180, 460, 48, "CHECK FOR UPDATES", false);
  chip(170, 244, 460, 48, "INSTALL", otaNewer);
  drawOtaStatus();
}

void openDetail(int index, bool isBanner) {
  pick = index;
  pickBanner = isBanner;
  Quake *q = shownQuake();
  if (q && !q->detailTried) askNet(NET_INFO);
  drawDetail();
}

void redraw() {
  if (page == PG_HOME) drawHome();
  else if (page == PG_LIST) drawList();
  else if (page == PG_DETAIL) drawDetail();
  else if (page == PG_USA) drawUsa();
  else if (page == PG_WORLD) drawWorld();
  else if (page == PG_WIFI) drawWifi();
  else if (page == PG_PLACE) drawPlace();
  else if (page == PG_SET) drawSet();
  else if (page == PG_ABOUT) drawAbout();
}

bool onQuietPage() { return page == PG_WIFI || page == PG_PLACE; }

void askNet(int job) {
  if (!job) return;
  if (page == PG_WIFI) return;
  if (onQuietPage() && job != NET_FIND) return;
  if (netBusy || netJob) {
    netPend = job;
    return;
  }
  netJob = job;
}

int verPack(const char *s) {
  if (!s || !s[0]) return 0;
  int a = 0, b = 0;
  while (*s && !isdigit((unsigned char)*s)) s++;
  while (*s && isdigit((unsigned char)*s)) a = a * 10 + (*s++ - '0');
  if (*s == '.') s++;
  while (*s && isdigit((unsigned char)*s)) b = b * 10 + (*s++ - '0');
  return a * 100 + b;
}

void trimWord(char *s) {
  if (!s) return;
  char *a = s;
  while (*a && isspace((unsigned char)*a)) a++;
  char *e = a + strlen(a);
  while (e > a && isspace((unsigned char)e[-1])) e--;
  *e = 0;
  if (a != s) memmove(s, a, (size_t)(e - a) + 1);
}

void otaCheckGithub() {
  otaNewer = false;
  otaLatest[0] = 0;
  if (WiFi.status() != WL_CONNECTED) {
    strlcpy(otaMsg, "join wifi first", sizeof(otaMsg));
    return;
  }
  char url[180];
  snprintf(url, sizeof(url), "https://raw.githubusercontent.com/%s/%s/main/ota/version.txt", SKY_GH_USER, SKY_GH_REPO);
  char body[64];
  if (!httpGetText(url, body, sizeof(body))) {
    strlcpy(otaMsg, "could not reach github", sizeof(otaMsg));
    return;
  }
  trimWord(body);
  if (!body[0] || strlen(body) > 10) {
    strlcpy(otaMsg, "bad version file", sizeof(otaMsg));
    return;
  }
  strlcpy(otaLatest, body, sizeof(otaLatest));
  if (verPack(otaLatest) > verPack(SKY_VER)) {
    otaNewer = true;
    snprintf(otaMsg, sizeof(otaMsg), "version  %s  tap INSTALL", otaLatest);
  } else
    strlcpy(otaMsg, "newest firmware already installed", sizeof(otaMsg));
}

void otaFlashGithub() {
  if (WiFi.status() != WL_CONNECTED) {
    strlcpy(otaMsg, "join wifi first", sizeof(otaMsg));
    return;
  }
  if (!esp_ota_get_next_update_partition(NULL)) {
    strlcpy(otaMsg, "no update slot", sizeof(otaMsg));
    return;
  }
  strlcpy(otaMsg, "downloading  do not unplug", sizeof(otaMsg));
  otaPct = 0;
  char url[180];
  snprintf(url, sizeof(url), "https://raw.githubusercontent.com/%s/%s/main/ota/quake_43.bin", SKY_GH_USER, SKY_GH_REPO);
  WiFiClientSecure cli;
  cli.setInsecure();
  HTTPClient http;
  noteHttp(http);
  http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
  http.setTimeout(180000);
  if (!http.begin(cli, url)) {
    strlcpy(otaMsg, "download fail", sizeof(otaMsg));
    return;
  }
  int code = http.GET();
  int len = http.getSize();
  if (code != 200 || len < 100000) {
    http.end();
    strlcpy(otaMsg, code != 200 ? "download fail" : "file too small", sizeof(otaMsg));
    return;
  }
  if (!Update.begin((size_t)len)) {
    http.end();
    strlcpy(otaMsg, "flash begin fail", sizeof(otaMsg));
    return;
  }
  WiFiClient *stream = http.getStreamPtr();
  size_t got = 0;
  uint8_t buf[1024];
  while (got < (size_t)len) {
    if (page == PG_WIFI) break;
    int n = stream->readBytes(buf, sizeof(buf));
    if (n <= 0) {
      if (!http.connected()) break;
      delay(2);
      continue;
    }
    if (Update.write(buf, (size_t)n) != (size_t)n) {
      Update.abort();
      http.end();
      strlcpy(otaMsg, "flash write fail", sizeof(otaMsg));
      return;
    }
    got += (size_t)n;
    otaPct = (int)((got * 100UL) / (size_t)len);
  }
  http.end();
  if (got != (size_t)len || !Update.end(true)) {
    strlcpy(otaMsg, "download fail", sizeof(otaMsg));
    return;
  }
  otaPct = 100;
  strlcpy(otaMsg, "done  rebooting", sizeof(otaMsg));
  delay(800);
  ESP.restart();
}

void runOtaJob() {
  otaBusy = true;
  if (otaKind == 1) otaCheckGithub();
  else if (otaKind == 2) otaFlashGithub();
  otaBusy = false;
  if (otaKind != 2) otaPct = -1;
  otaKind = 0;
}

void netTask(void *pv) {
  (void)pv;
  for (;;) {
    int job = netJob;
    if (job) {
      if (page == PG_WIFI || (netHold && job != NET_FIND)) {
        netJob = NET_NONE;
        continue;
      }
      netBusy = true;
      netJob = NET_NONE;
      if (job == NET_PACK) {
        if (placeSet) pullWeather();
        pullQuakes();
      } else if (job == NET_FIND)
        pullZip();
      else if (job == NET_INFO)
        pullInfo();
      else if (job == NET_OTA)
        runOtaJob();
      netDoneJob = job;
      netDone = true;
      netBusy = false;
        }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void takeNetResult() {
  if (!netDone) return;
  netDone = false;
  int j = netDoneJob;
  if (onQuietPage() && j != NET_FIND) return;
  if (j == NET_PACK) {
    if (page == PG_HOME) drawHome();
    else if (page == PG_LIST) drawList();
    else if (page == PG_USA) drawUsa();
    else if (page == PG_WORLD) drawWorld();
  } else if (j == NET_FIND && page == PG_PLACE)
    drawPlace();
  else if (j == NET_INFO && page == PG_DETAIL)
    drawDetail();
  else if (j == NET_OTA && page == PG_ABOUT)
    drawAbout();
}

void onTap(int x, int y) {
  if (page == PG_HOME) {
    if (hit(x, y, 620, 6, 788, 40)) {
      wifiMsg[0] = 0;
      drawWifi();
      return;
    }
    bool zipWord = !placeSet && (hit(x, y, 12, 8, 500, 40) || hit(x, y, 80, 44, 720, 156) ||
                                 hit(x, y, 12, 164, 392, 320) || hit(x, y, 12, 332, 788, 410));
    if (zipWord || hit(x, y, 12, 8, 500, 40)) {
      strlcpy(zipBuf, placeZip, sizeof(zipBuf));
      placeMsg[0] = 0;
      drawPlace();
      return;
    }
    if (hit(x, y, 12, 164, 392, 320) && newestLocal() >= 0) {
      openDetail(newestLocal(), false);
      return;
    }
    if (hit(x, y, 408, 164, 788, 320) && bannerOn) {
      openDetail(-1, true);
      return;
    }
    if (hit(x, y, 12, 424, 192, 470)) {
      listPage = 0;
      drawList();
      return;
    }
    if (hit(x, y, 206, 424, 386, 470)) {
      drawUsa();
      return;
    }
    if (hit(x, y, 400, 424, 580, 470)) {
      drawWorld();
      return;
    }
    if (hit(x, y, 594, 424, 788, 470)) drawSet();
    return;
  }
  if (page == PG_LIST) {
    if (hit(x, y, 8, 8, 118, 44)) {
      drawHome();
      return;
    }
    if (hit(x, y, 128, 8, 228, 44)) {
      listFilt = FILT_ALL;
      listPage = 0;
      drawList();
      return;
    }
    if (hit(x, y, 236, 8, 346, 44)) {
      listFilt = FILT_NEAR;
      listPage = 0;
      drawList();
      return;
    }
    if (hit(x, y, 354, 8, 444, 44)) {
      listFilt = FILT_BIG;
      listPage = 0;
      drawList();
      return;
    }
    if (hit(x, y, 560, 8, 790, 44)) {
      int idx[Q_MAX];
      int n = 0;
      filtered(idx, &n);
      int pages = n > 0 ? (n + 7) / 8 : 1;
      if (pages > 4) pages = 4;
      if (n > 8) {
        listPage++;
        if (listPage >= pages) listPage = 0;
        drawList();
      }
      return;
    }
    if (y >= 54 && y < 470) {
      int row = (y - 54) / 52;
      int idx[Q_MAX];
      int n = 0;
      filtered(idx, &n);
      int i = listPage * 8 + row;
      if (row < 8 && i < n) openDetail(idx[i], false);
    }
    return;
  }
  if (page == PG_DETAIL) {
    if (hit(x, y, 8, 8, 128, 44)) {
      drawList();
      return;
    }
    if (hit(x, y, 140, 8, 260, 44)) {
      drawUsa();
      return;
    }
    if (hit(x, y, 272, 8, 422, 44)) {
      drawWorld();
      return;
    }
    if (hit(x, y, 640, 8, 792, 44)) drawHome();
    return;
  }
  if (page == PG_USA || page == PG_WORLD) {
    if (hit(x, y, 8, 8, 128, 44)) {
      drawHome();
      return;
    }
    if (hit(x, y, 640, 8, 792, 44)) {
      drawHome();
      return;
    }
    int i = dotAt(x, y);
    if (i >= 0) openDetail(i, false);
    return;
  }
  if (page == PG_SET) {
    if (hit(x, y, 8, 8, 128, 44) || hit(x, y, 640, 8, 792, 44)) {
      drawHome();
      return;
    }
    if (hit(x, y, 160, 58, 340, 102)) {
      dayMode = false;
      cols();
      drawSet();
      savePrefs();
      return;
    }
    if (hit(x, y, 360, 58, 540, 102)) {
      dayMode = true;
      cols();
      drawSet();
      savePrefs();
      return;
    }
    if (hit(x, y, 160, 118, 300, 162)) blLevel = 0;
    else if (hit(x, y, 320, 118, 460, 162)) blLevel = 1;
    else if (hit(x, y, 480, 118, 660, 162)) blLevel = 2;
    else if (hit(x, y, 160, 178, 340, 222)) useC = false;
    else if (hit(x, y, 360, 178, 540, 222)) useC = true;
    else if (hit(x, y, 160, 250, 380, 298)) {
      otaMsg[0] = 0;
      drawAbout();
      return;
    } else if (hit(x, y, 400, 250, 620, 298)) {
      wifiMsg[0] = 0;
      drawWifi();
      return;
    } else if (hit(x, y, 160, 320, 620, 368)) {
      strlcpy(zipBuf, placeZip, sizeof(zipBuf));
      placeMsg[0] = 0;
      drawPlace();
      return;
    } else if (hit(x, y, 160, 390, 620, 438)) {
      factoryReset();
      delay(200);
      ESP.restart();
      return;
    } else
      return;
    applyBl();
    savePrefs();
    drawSet();
    return;
  }
  if (page == PG_ABOUT) {
    if (hit(x, y, 8, 8, 128, 44) || hit(x, y, 640, 8, 792, 44)) {
      drawSet();
      return;
    }
    if (hit(x, y, 170, 180, 630, 228)) {
      otaKind = 1;
      strlcpy(otaMsg, "check for updates", sizeof(otaMsg));
      askNet(NET_OTA);
      drawAbout();
      return;
    }
    if (hit(x, y, 170, 244, 630, 292) && otaNewer) {
      otaKind = 2;
      otaPct = 0;
      strlcpy(otaMsg, "starting update", sizeof(otaMsg));
      askNet(NET_OTA);
      drawAbout();
    }
    return;
  }
  if (page == PG_WIFI) {
    if (hit(x, y, 8, 8, 148, 44)) {
      drawHome();
      return;
    }
    if (hit(x, y, 660, 8, 792, 44)) {
      startWifiScan();
      drawWifi();
      return;
    }
    if (hit(x, y, 8, 52, 64, 88)) {
      if (wifiScanTop > 0) wifiScanTop--;
      drawWifi();
      return;
    }
    if (hit(x, y, 736, 52, 792, 88)) {
      if (wifiScanTop + 2 < nWifiScan) wifiScanTop++;
      drawWifi();
      return;
    }
    for (int i = 0; i < 2; i++) {
      int idx = wifiScanTop + i;
      if (idx < nWifiScan && hit(x, y, 72 + i * 328, 52, 392 + i * 328, 88)) {
        strlcpy(wifiSsid, wifiScan[idx], sizeof(wifiSsid));
        wifiFocus = 1;
        drawWifi();
        return;
      }
    }
    if (hit(x, y, 120, 100, 780, 140)) {
      wifiFocus = 0;
      drawWifi();
      return;
    }
    if (hit(x, y, 120, 148, 780, 188)) {
      wifiFocus = 1;
      drawWifi();
      return;
    }
    if (hit(x, y, 8, 436, 248, 472)) {
      savePrefs();
      WiFi.mode(WIFI_STA);
      WiFi.setSleep(false);
      WiFi.begin(wifiSsid, wifiPass);
      uint32_t t0 = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) delay(50);
      wifiOk = WiFi.status() == WL_CONNECTED;
      if (wifiOk) {
        configTime(0, 0, "pool.ntp.org", "time.nist.gov");
        applyPlaceTz();
        drawHome();
        askNet(NET_PACK);
      } else {
        strlcpy(wifiMsg, "no join", sizeof(wifiMsg));
        drawWifi();
      }
      return;
    }
    if (hit(x, y, 270, 436, 510, 472)) {
      wifiSsid[0] = wifiPass[0] = 0;
      WiFi.disconnect(true, true);
      savePrefs();
      drawWifi();
      return;
    }
    keyDest = wifiFocus ? wifiPass : wifiSsid;
    keyCap = wifiFocus ? (int)sizeof(wifiPass) : (int)sizeof(wifiSsid);
    keyShift = &wifiShift;
    keySym = &wifiSym;
    if (hitKeys(x, y)) drawWifi();
    return;
  }
  if (page == PG_PLACE) {
    if (hit(x, y, 8, 8, 148, 44)) {
      drawHome();
      return;
    }
    const char *rows[4] = {"123", "456", "789", "0"};
    for (int r = 0; r < 4; r++) {
      int n = (int)strlen(rows[r]);
      for (int c = 0; c < n; c++) {
        int x0 = n == 1 ? 300 : 180 + c * 150;
        if (hit(x, y, x0, 130 + r * 58, x0 + 130, 180 + r * 58)) {
          if (strlen(zipBuf) < 5) {
            int L = (int)strlen(zipBuf);
            zipBuf[L] = rows[r][c];
            zipBuf[L + 1] = 0;
          }
          drawPlace();
          return;
        }
      }
    }
    if (hit(x, y, 40, 370, 240, 418)) {
      keyDest = zipBuf;
      keyDel();
      drawPlace();
      return;
    }
    if (hit(x, y, 280, 370, 500, 418)) {
      strlcpy(placeMsg, "searching", sizeof(placeMsg));
      drawPlace();
      askNet(NET_FIND);
      return;
    }
    if (hit(x, y, 530, 370, 760, 418)) {
      if (!placeSet || strcmp(placeZip, zipBuf)) {
        strlcpy(placeMsg, "search the zip first", sizeof(placeMsg));
        drawPlace();
        return;
      }
      nQuake = 0;
      quakeOk = false;
      savePrefs();
      drawHome();
      askNet(NET_PACK);
    }
  }
}

int readTouch(int *xs, int *ys) {
  if (!ts.touched()) return 0;
  TS_Point a = ts.getPoint();
  delay(4);
  if (!ts.touched()) return 0;
  TS_Point b = ts.getPoint();
  if (abs(a.x - b.x) > 20 || abs(a.y - b.y) > 20) return 0;
  int px = map(((int)a.x + (int)b.x) / 2, 3800, 170, 0, LCD_W - 1);
  int py = map(((int)a.y + (int)b.y) / 2, 250, 3800, 0, LCD_H - 1);
  px = LCD_W - 1 - px;
  py = LCD_H - 1 - py;
  *xs = constrain((int)((int32_t)px * PW / LCD_W), 0, PW - 1);
  *ys = constrain((int)((int32_t)py * PH / LCD_H), 0, PH - 1);
  return 1;
}

void connectWifi() {
  loadPrefs();
  if (!wifiSsid[0]) {
    drawWifi();
    return;
  }
  gfx->fillScreen(COL_BG);
  gfx->setTextColor(INK, COL_BG);
  gfx->setTextSize(2);
  centre("linking", 400, 220);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(wifiSsid, wifiPass);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(50);
  wifiOk = WiFi.status() == WL_CONNECTED;
  drawHome();
  if (!wifiOk) return;
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  applyPlaceTz();
  askNet(NET_PACK);
}

void setup() {
  Serial.begin(115200);
  applyBl();
  SPI.begin(TOUCH_SCK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
  ts.begin();
  ts.setRotation(0);
  rgbBus = new Arduino_ESP32RGBPanel(
      PIN_DE, PIN_VSYNC, PIN_HSYNC, PIN_PCLK,
      45, 48, 47, 21, 14,
      5, 6, 7, 15, 16, 4,
      8, 3, 46, 9, 1,
      0, 8, 4, 43,
      0, 8, 4, 12,
      1, 9000000, false, 0, 0, 272 * 20);
  panel = new Arduino_RGB_Display(LCD_W, LCD_H, rgbBus, 2, true);
  if (!panel->begin()) {
    Serial.println("gfx begin failed");
    return;
  }
  gfx = &skyGfx;
  gfx->setTextWrap(false);
  cols();
  applyBl();
  memset(&banner, 0, sizeof(banner));
  banner.felt = banner.nst = banner.gap = banner.mmi10 = -1;
  gfx->fillScreen(COL_BG);
  gfx->setTextColor(INK, COL_BG);
  gfx->setTextSize(2);
  centre("map", 400, 220);
  buildWorld();
  xTaskCreatePinnedToCore(netTask, "quakenet", 32768, nullptr, 1, nullptr, 0);
  connectWifi();
  lastTap = millis();
}

void loop() {
  pollWifiScan();
  int x, y;
  if (readTouch(&x, &y) == 1 && millis() - lastTap > 180) {
    lastTap = millis();
    onTap(x, y);
  }
  takeNetResult();
  if (onQuietPage()) {
    delay(8);
    return;
  }
  if (netPend && !netBusy && !netJob && !netDone) {
    int pend = netPend;
    netPend = NET_NONE;
    askNet(pend);
  }
  wifiOk = WiFi.status() == WL_CONNECTED;
  if (page == PG_HOME && liveClock(nullptr)) {
    time_t now = time(nullptr);
    struct tm t;
    localtime_r(&now, &t);
    int m = t.tm_hour * 60 + t.tm_min;
    if (m != shownMin) drawClockBlock();
    if (millis() - lastPulse > 180) {
      lastPulse = millis();
      int i = newestLocal();
      if (i >= 0) drawPulse(330, 242, magColor(quakes[i].mag));
      if (bannerOn) drawPulse(726, 242, magColor(banner.mag));
    }
  }
  if (page == PG_ABOUT && otaBusy && millis() - lastOtaDraw > 400UL) {
    lastOtaDraw = millis();
    drawOtaStatus();
  }
  if (wifiOk && !netBusy && !netJob) {
    uint32_t wait = liveClock(nullptr) ? 60000UL : 5000UL;
    if (!lastPack || millis() - lastPack > wait) {
      lastPack = millis();
      askNet(NET_PACK);
    }
  }
  delay(8);
}
