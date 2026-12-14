// Planes overhead, for the M5Stack CoreS3.
//
// Shows the planes in the air around you, from adsb.fi's open data: the positions that planes
// broadcast (ADS-B), picked up by volunteers' receivers and pooled. Asks for the planes within
// the radar's range every 10 seconds, and moves each one along between updates by its speed and
// heading. Routes (where a flight is going) come from adsbdb.com, looked up for airline flights
// as they're shown, and are only believed if the plane is on the way from one airport to the
// other.
//
// Screens:
//   Nearby: the planes in the air, closest first.
//   Radar:  a map of the planes around you, north at the top. Tap a plane to pick it, tap the
//           range to change it.
//   Plane:  the picked plane: what it is, where it's going, its height and speed, and where to
//           look for it.
//   Info:   location, data age, credits and Setup.
//
// First run: the board makes its own Wi-Fi network, Planes-Overhead. Join it from a phone and
// fill in your Wi-Fi, your rough latitude and longitude, and your time zone. They're kept on
// the board only.
//
// Serial: "stats" lists the planes; "shot" sends the screen to tools/screenshot.py; "tap X Y"
// touches it.
#include <M5Unified.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <time.h>
#include <algorithm>
#include "planes.h"
#include "roots.h"

static const int W = 240, H = 320;                  // portrait, as the other CoreS3 demos
static const int BAR_H = 20, TAB_H = 40, TAB_Y = H - TAB_H, AREA_Y = BAR_H, AREA_H = TAB_Y - BAR_H;
static M5Canvas canvas(&M5.Display);

static const char *AP_NAME = "Planes-Overhead";
static const char *USER_AGENT = "esp32-planes-overhead/1.0";
static const uint32_t FETCH_MS = 10000, ROUTE_GAP_MS = 1500;
static const int MAX_PLANES = 250, MAX_ROUTES = 96;
static const int RANGES_KM[] = {5, 10, 25, 50, 100, 200}, NRANGES = 6;

// ---- settings, kept on the board --------------------------------------------------------
static Preferences prefs;
static float latDeg, lonDeg;
static char tz[48] = "AEST-10AEDT,M10.1.0,M4.1.0/3";
static bool haveLocation, guessed;                   // guessed: from the internet address, not typed
static int rangeKm = 50;

static void loadSettings() {
  prefs.begin("planes", true);
  haveLocation = prefs.isKey("lat");
  latDeg = prefs.getFloat("lat", 0);
  lonDeg = prefs.getFloat("lon", 0);
  prefs.getString("tz", tz, sizeof tz);
  guessed = prefs.getBool("guessed", false);
  rangeKm = prefs.getInt("range", 50);
  prefs.end();
}

static void saveSettings(float lat, float lon, const char *zone, bool guess) {
  prefs.begin("planes", false);
  prefs.putFloat("lat", lat);
  prefs.putFloat("lon", lon);
  if (zone && *zone) prefs.putString("tz", zone);
  prefs.putBool("guessed", guess);
  prefs.end();
}

static int rangeIndex() {
  for (int k = 0; k < NRANGES; k++)
    if (RANGES_KM[k] >= rangeKm) return k;
  return NRANGES - 1;
}

static void saveRange() {
  prefs.begin("planes", false);
  prefs.putInt("range", rangeKm);
  prefs.end();
}

// ---- planes and routes, fetched on core 0 ------------------------------------------------
static SemaphoreHandle_t lock;                       // guards planes, routes and the fetch state
static Plane *planes, *incoming;
static int nPlanes;
static uint32_t fixMs;                               // millis() when planes arrived
static uint32_t fetchTime;                           // and the time of day
static volatile uint32_t dataGen;                    // goes up with each update
static volatile uint32_t nextFetchMs;
static char dataError[48];
static int errorsInRow;
static Route *routes;
static int nRoutes, routeNext;
static char selHex[8];                               // the picked plane
static Plane selPlane;                               // its last known state
static bool selKnown;
static uint32_t selFixMs;

static void *bigAlloc(size_t n) {
  void *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
  return p ? p : malloc(n);
}

// GET over HTTPS. Returns the status code (negative: no connection) and the body if it's 200.
static int httpsGet(const char *url, String &body) {
  WiFiClientSecure client;
  client.setCACert(ROOTS);
  HTTPClient http;
  if (!http.begin(client, url)) return -1;
  http.setUserAgent(USER_AGENT);
  http.setTimeout(10000);
  int code = http.GET();
  if (code == 200) body = http.getString();
  http.end();
  return code;
}

// adsb.fi allows one request a second; this asks every 10. After an error it waits longer each
// time, up to 5 minutes.
static void fetchPlanes() {
  char url[120];
  float nm = rangeKm / 1.852f * 1.15f;               // a little past the edge, so planes fly in
  snprintf(url, sizeof url, "https://opendata.adsb.fi/api/v3/lat/%.4f/lon/%.4f/dist/%d", latDeg, lonDeg,
           (int)ceilf(nm));
  String body;
  int code = httpsGet(url, body);
  int n = code == 200 ? parsePlanes(body.c_str(), incoming, MAX_PLANES) : -1;
  xSemaphoreTake(lock, portMAX_DELAY);
  if (n < 0) {
    errorsInRow++;
    if (code == 200) snprintf(dataError, sizeof dataError, "adsb.fi: unexpected reply");
    else snprintf(dataError, sizeof dataError, code < 0 ? "adsb.fi: no connection" : "adsb.fi: HTTP %d", code);
    uint32_t wait = code == 429 ? 60000 : min(300000UL, 15000UL << min(errorsInRow - 1, 5));
    nextFetchMs = millis() + wait;
  } else {
    std::swap(planes, incoming);
    nPlanes = n;
    fixMs = millis();
    fetchTime = time(nullptr);
    dataError[0] = 0;
    errorsInRow = 0;
    nextFetchMs = fixMs + FETCH_MS;
    for (int i = 0; i < n; i++)
      if (selHex[0] && !strcmp(planes[i].hex, selHex)) { selPlane = planes[i]; selKnown = true; selFixMs = fixMs; }
    dataGen = dataGen + 1;
  }
  xSemaphoreGive(lock);
  Serial.printf("--- %d planes, HTTP %d, %u bytes\n", n, code, (unsigned)body.length());
}

// The route for a callsign, asking for it if it's new. Null if it isn't an airline flight.
// Call with the lock held.
static Route *routeFor(const char *cs) {
  if (!airlineCallsign(cs)) return nullptr;
  for (int i = 0; i < nRoutes; i++)
    if (!strcmp(routes[i].cs, cs)) return &routes[i];
  int slot;
  if (nRoutes < MAX_ROUTES) slot = nRoutes++;
  else {                                             // full: reuse the oldest that isn't being asked for
    slot = routeNext;
    for (int k = 0; k < MAX_ROUTES && routes[slot].state == R_ASKING; k++) slot = (slot + 1) % MAX_ROUTES;
    routeNext = (slot + 1) % MAX_ROUTES;
  }
  Route &r = routes[slot];
  memset(&r, 0, sizeof r);
  strncpy(r.cs, cs, sizeof r.cs - 1);
  r.state = R_WANTED;
  return &r;
}

// Looks up one wanted route, the picked plane's first.
static bool lookUpRoute() {
  char cs[9] = "";
  xSemaphoreTake(lock, portMAX_DELAY);
  Route *want = nullptr;
  if (selKnown) {
    Route *r = routeFor(selPlane.flight);
    if (r && r->state == R_WANTED) want = r;
  }
  for (int i = 0; i < nRoutes && !want; i++)
    if (routes[i].state == R_WANTED) want = &routes[i];
  if (want) { want->state = R_ASKING; strcpy(cs, want->cs); }
  xSemaphoreGive(lock);
  if (!want) return false;
  char url[80];
  snprintf(url, sizeof url, "https://api.adsbdb.com/v0/callsign/%s", cs);
  String body;
  int code = httpsGet(url, body);
  Route got = {};
  bool ok = code == 200 && parseRoute(body.c_str(), got);
  xSemaphoreTake(lock, portMAX_DELAY);
  for (int i = 0; i < nRoutes; i++) {
    Route &r = routes[i];
    if (strcmp(r.cs, cs) || r.state != R_ASKING) continue;
    if (ok) { got.state = R_KNOWN; strcpy(got.cs, cs); r = got; }
    else r.state = code == 404 || code == 200 ? R_UNKNOWN : R_WANTED;   // other errors: try again later
  }
  xSemaphoreGive(lock);
  Serial.printf("--- route %s: HTTP %d%s\n", cs, code, ok ? "" : ", none");
  return code == 200 || code == 404;
}

static void netTask(void *) {
  uint32_t lastRoute = 0, routeWait = ROUTE_GAP_MS;
  while (true) {
    uint32_t ms = millis();
    if (!WiFi.isConnected()) { delay(500); continue; }
    if ((int32_t)(ms - nextFetchMs) >= 0) fetchPlanes();
    else if (ms - lastRoute >= routeWait) {
      bool ok = lookUpRoute();
      lastRoute = millis();
      routeWait = ok ? ROUTE_GAP_MS : 30000;         // adsbdb trouble: ease off
    }
    delay(50);
  }
}

// ---- where the planes are now ------------------------------------------------------------
struct View {
  int i;                                             // into planes
  double lat, lon, m, brg, el;
};
static View *views;
static int nViews, nGround;
static bool showGround;

// Positions now, moved along from the last fix by speed and heading (for up to a minute), and
// sorted closest first. Call with the lock held.
static void makeViews() {
  double age = (millis() - fixMs) / 1000.0;
  nViews = nGround = 0;
  for (int i = 0; i < nPlanes; i++) {
    const Plane &p = planes[i];
    if (!p.hasPos) continue;
    if (p.onGround) { nGround++; if (!showGround) continue; }
    View &v = views[nViews++];
    v.i = i;
    v.lat = p.lat;
    v.lon = p.lon;
    double t = age + p.seenPos;
    if (!p.onGround && p.gs > 0 && t < 60) moveAlong(v.lat, v.lon, p.track, p.gs * KT_MS * t);
    distBearing(latDeg, lonDeg, v.lat, v.lon, v.m, v.brg);
    v.el = p.hasAlt && !p.onGround ? elevation(p.alt, v.m) : 0;
  }
  std::sort(views, views + nViews, [](const View &a, const View &b) { return a.m < b.m; });
}

static const char *nameOf(const Plane &p) { return p.flight[0] ? p.flight : p.reg[0] ? p.reg : p.hex; }

static uint16_t altColour(const Plane &p) {
  if (p.onGround || !p.hasAlt) return TFT_DARKGREY;
  return p.alt < 10000 ? TFT_ORANGE : p.alt < 25000 ? TFT_YELLOW : 0x5DDF;
}

// "34,000 ft" or "on the ground".
static void fmtAlt(char *out, size_t n, const Plane &p) {
  if (p.onGround) snprintf(out, n, "on the ground");
  else if (!p.hasAlt) snprintf(out, n, "height unknown");
  else if (p.alt >= 1000) snprintf(out, n, "%d,%03d ft", (int)(p.alt / 1000), (int)(abs(p.alt) % 1000));
  else snprintf(out, n, "%d ft", (int)p.alt);
}

static void fmtDist(char *out, size_t n, double m) {
  if (m < 10000) snprintf(out, n, "%.1f km", m / 1000);
  else snprintf(out, n, "%d km", (int)lround(m / 1000));
}

// A believable route for the plane, or null. Call with the lock held.
static const Route *goodRoute(const Plane &p, double lat, double lon) {
  Route *r = routeFor(p.flight);
  return r && r->state == R_KNOWN && routeFits(*r, lat, lon) ? r : nullptr;
}

// ---- screens ----------------------------------------------------------------------------
enum { SC_NEARBY, SC_RADAR, SC_PLANE, SC_INFO, NSCREEN };
static const char *TAB[] = {"Nearby", "Radar", "Plane", "Info"};
static int screen = SC_NEARBY;
static int listTop;
static const int ROW_H = 36, CTRL_H = 32, ROWS = (AREA_H - CTRL_H) / ROW_H;

static void fmtTime(char *out, size_t n, uint32_t t, const char *fmt) {
  time_t tt = t;
  struct tm tm;
  localtime_r(&tt, &tm);
  strftime(out, n, fmt, &tm);
}

static void drawBar() {
  M5.Display.fillRect(0, 0, W, BAR_H, TFT_BLACK);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextColor(TFT_WHITE);
  char s[40];
  if (time(nullptr) > 1700000000) fmtTime(s, sizeof s, time(nullptr), "%a %H:%M:%S");
  else strcpy(s, "--:--");
  M5.Display.drawString(s, 4, 2);
  M5.Display.setTextDatum(top_right);
  xSemaphoreTake(lock, portMAX_DELAY);
  if (dataError[0]) {
    strcpy(s, "Data error");
    M5.Display.setTextColor(TFT_RED);
  } else if (!fixMs) {
    strcpy(s, "Asking...");
    M5.Display.setTextColor(TFT_CYAN);
  } else {
    int up = 0;
    for (int i = 0; i < nPlanes; i++) up += planes[i].hasPos && !planes[i].onGround;
    snprintf(s, sizeof s, WiFi.isConnected() ? "%d in the air" : "%d, no Wi-Fi", up);
    M5.Display.setTextColor(TFT_LIGHTGREY);
  }
  xSemaphoreGive(lock);
  M5.Display.drawString(s, W - 4, 2);
}

static void drawTabs() {
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextDatum(middle_center);
  int tw = W / NSCREEN;
  for (int i = 0; i < NSCREEN; i++) {
    M5.Display.fillRoundRect(i * tw + 2, TAB_Y + 2, tw - 4, TAB_H - 4, 5, i == screen ? 0x2B5F : 0x2104);
    M5.Display.setTextColor(TFT_WHITE);
    M5.Display.drawString(TAB[i], i * tw + tw / 2, TAB_Y + TAB_H / 2);
  }
}

static void button(int x, int y, int w, int h, const char *label, bool on = true) {
  canvas.fillRoundRect(x, y, w, h, 6, on ? 0x3186 : 0x18C3);
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(on ? TFT_WHITE : TFT_DARKGREY);
  canvas.drawString(label, x + w / 2, y + h / 2);
}

static void note(const char *s, int y, uint16_t colour = TFT_LIGHTGREY) {
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(top_center);
  canvas.setTextColor(colour);
  canvas.drawString(s, W / 2, y);
}

static const char *emptyNote() {
  if (dataError[0]) return dataError;
  if (!fixMs) return "Asking adsb.fi...";
  return "No planes in range";
}

static void drawNearby() {
  button(2, 2, 92, CTRL_H - 4, showGround ? "All planes" : "In the air");
  listTop = constrain(listTop, 0, max(0, nViews - ROWS));
  button(100, 2, 66, CTRL_H - 4, "Up", listTop > 0);
  button(172, 2, 66, CTRL_H - 4, "Down", listTop + ROWS < nViews);
  if (!nViews) { note(emptyNote(), 80); return; }
  char s[64], a[24], d[16];
  for (int r = 0; r < ROWS && listTop + r < nViews; r++) {
    const View &v = views[listTop + r];
    const Plane &p = planes[v.i];
    int y = CTRL_H + r * ROW_H;
    if (!strcmp(p.hex, selHex)) canvas.fillRect(0, y, W, ROW_H - 2, 0x10A2);
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(top_left);
    canvas.setTextColor(altColour(p));
    canvas.drawString(nameOf(p), 4, y + 1);
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.drawString(p.type, 80, y + 1);
    const Route *rt = goodRoute(p, v.lat, v.lon);
    if (rt) {
      snprintf(s, sizeof s, "%s > %s", rt->from, rt->to);
      canvas.setTextDatum(top_right);
      canvas.setTextColor(TFT_WHITE);
      canvas.drawString(s, W - 4, y + 1);
      canvas.setTextDatum(top_left);
    }
    fmtDist(d, sizeof d, v.m);
    fmtAlt(a, sizeof a, p);
    snprintf(s, sizeof s, "%s %s, %s, %d km/h", d, compass(v.brg), a, (int)lround(max(0.0f, p.gs) * 1.852));
    if (canvas.textWidth(s) > W - 18) snprintf(s, sizeof s, "%s %s, %s", d, compass(v.brg), a);
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.drawString(s, 14, y + 17);
  }
}

// Radar: you in the middle, north at the top, the outer ring the range.
static const int CX = W / 2, CY = 118, R = 108;
static bool radarXY(const View &v, int &x, int &y) {
  double r = v.m / (rangeKm * 1000.0) * R;
  x = CX + lround(r * sin(v.brg * DEG));
  y = CY - lround(r * cos(v.brg * DEG));
  return r <= R + 4;
}

static void drawPlaneMark(int x, int y, double track, uint16_t colour, int size) {
  double a = track * DEG, s = sin(a), c = cos(a);
  auto pt = [&](double fx, double fy, int &px, int &py) {   // fx right, fy forward
    px = x + lround(fx * c + fy * s);
    py = y - lround(fy * c - fx * s);
  };
  int x0, y0, x1, y1, x2, y2;
  pt(0, size * 1.6, x0, y0);
  pt(-size, -size, x1, y1);
  pt(size, -size, x2, y2);
  canvas.fillTriangle(x0, y0, x1, y1, x2, y2, colour);
}

static void drawRadar() {
  canvas.drawCircle(CX, CY, R, 0x4208);
  canvas.drawCircle(CX, CY, R / 2, 0x2104);
  canvas.drawFastHLine(CX - 4, CY, 9, TFT_WHITE);
  canvas.drawFastVLine(CX, CY - 4, 9, TFT_WHITE);
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.drawString("N", CX, CY - R);
  canvas.drawString("S", CX, CY + R);
  canvas.drawString("E", CX + R, CY);
  canvas.drawString("W", CX - R, CY);
  char s[64], t[24];
  int k = rangeIndex();
  button(W - 74, 2, 34, 30, "-", k < NRANGES - 1);   // zoom out
  button(W - 36, 2, 34, 30, "+", k > 0);             // zoom in
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(TFT_LIGHTGREY);
  snprintf(s, sizeof s, "%d km", rangeKm);
  canvas.drawString(s, 4, 4);
  canvas.setFont(&fonts::Font0);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(TFT_DARKGREY);
  snprintf(s, sizeof s, "%d km", rangeKm / 2);
  canvas.drawString(s, CX + 3, CY - R / 2 + 2);
  const View *sel = nullptr;
  int x, y;
  for (int k = nViews - 1; k >= 0; k--) {             // farthest first, so the closest are on top
    const View &v = views[k];
    const Plane &p = planes[v.i];
    if (!radarXY(v, x, y)) continue;
    if (!strcmp(p.hex, selHex)) { sel = &v; continue; }
    if (p.onGround) canvas.fillCircle(x, y, 2, TFT_DARKGREY);
    else drawPlaneMark(x, y, p.track, altColour(p), 4);
    canvas.setFont(&fonts::Font0);
    canvas.setTextColor(0x8410);
    canvas.drawString(nameOf(p), x + 6, y + 3);
  }
  if (sel) {
    const Plane &p = planes[sel->i];
    radarXY(*sel, x, y);
    canvas.drawCircle(x, y, 9, TFT_WHITE);
    drawPlaneMark(x, y, p.track, altColour(p), 5);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(TFT_WHITE);
    canvas.drawString(nameOf(p), x + 10, y + 2);
  }
  int ly = CY + R + 8;
  if (sel) {
    const Plane &p = planes[sel->i];
    fmtDist(t, sizeof t, sel->m);
    if (p.onGround) snprintf(s, sizeof s, "%s: %s %s, on the ground", nameOf(p), t, compass(sel->brg));
    else snprintf(s, sizeof s, "%s: look %s, %d deg up", nameOf(p), compass(sel->brg), (int)lround(sel->el));
    note(s, ly, TFT_GREEN);
  } else if (!nViews) {
    note(emptyNote(), ly);
  } else {
    note("Tap a plane to pick it", ly);
  }
}

static void drawPlane() {
  if (!selHex[0] || !selKnown) {
    note("Pick a plane on the Nearby", 60);
    note("or Radar screen", 78);
    return;
  }
  const Plane *now = nullptr;
  const View *v = nullptr;
  for (int k = 0; k < nViews && !v; k++)
    if (!strcmp(planes[views[k].i].hex, selHex)) { v = &views[k]; now = &planes[v->i]; }
  View hidden;                                       // on the ground, so not on the list
  for (int i = 0; i < nPlanes && !v; i++)
    if (!strcmp(planes[i].hex, selHex) && planes[i].hasPos) {
      now = &planes[i];
      hidden = {i, now->lat, now->lon, 0, 0, 0};
      distBearing(latDeg, lonDeg, now->lat, now->lon, hidden.m, hidden.brg);
      v = &hidden;
    }
  const Plane &p = now ? *now : selPlane;
  double lat = v ? v->lat : p.lat, lon = v ? v->lon : p.lon;
  char s[80], t[32];
  int y = 4;
  canvas.setFont(&fonts::FreeSansBold12pt7b);
  canvas.setTextDatum(top_left);
  canvas.setTextColor(altColour(p));
  canvas.drawString(nameOf(p), 6, y);
  canvas.setFont(&fonts::Font2);
  canvas.setTextDatum(top_right);
  canvas.setTextColor(TFT_LIGHTGREY);
  snprintf(s, sizeof s, "%s %s", p.type, p.reg);
  canvas.drawString(s, W - 6, y + 6);
  y += 30;
  canvas.setTextDatum(top_left);
  const Route *rt = goodRoute(p, lat, lon);
  canvas.setTextColor(TFT_WHITE);
  canvas.drawString(rt && rt->airline[0] ? rt->airline : p.owner[0] ? p.owner : "", 6, y);
  y += 18;
  canvas.setTextColor(TFT_LIGHTGREY);
  canvas.drawString(p.desc, 6, y);
  y += 22;
  if (rt) {
    snprintf(s, sizeof s, "From %s %s", rt->from, rt->fromCity);
    canvas.setTextColor(TFT_WHITE);
    canvas.drawString(s, 6, y);
    snprintf(s, sizeof s, "To %s %s", rt->to, rt->toCity);
    canvas.drawString(s, 6, y + 18);
  } else {
    Route *r = routeFor(p.flight);
    canvas.setTextColor(TFT_DARKGREY);
    canvas.drawString(!r ? "No route: not an airline flight"
                      : r->state == R_KNOWN ? "Route on file doesn't fit this flight"
                      : r->state == R_UNKNOWN ? "Route not known"
                                              : "Looking up the route...", 6, y);
  }
  y += 44;
  auto line = [&](const char *label, const char *value, uint16_t colour = TFT_WHITE) {
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.drawString(label, 6, y);
    canvas.setTextColor(colour);
    canvas.drawString(value, 74, y);
    y += 20;
  };
  fmtAlt(t, sizeof t, p);
  if (!p.onGround && abs(p.rate) >= 300)
    snprintf(s, sizeof s, "%s, %s", t, p.rate > 0 ? "climbing" : "descending");
  else snprintf(s, sizeof s, "%s", t);
  line("Height", s);
  if (p.gs >= 0) snprintf(s, sizeof s, "%d km/h, heading %s", (int)lround(p.gs * 1.852), compass(p.track));
  else strcpy(s, "not known");
  line("Speed", s);
  if (v) {
    fmtDist(t, sizeof t, v->m);
    snprintf(s, sizeof s, "%s to the %s", t, compass(v->brg));
    line("From you", s);
    if (!p.onGround && p.hasAlt) {
      snprintf(s, sizeof s, "%s, %d deg up", compass(v->brg), (int)lround(v->el));
      line("Look", s, v->el > 0 ? TFT_GREEN : TFT_DARKGREY);
    }
  } else {
    uint32_t ago = (millis() - selFixMs) / 1000;
    snprintf(s, sizeof s, "Out of range for %u s", (unsigned)ago);
    line("From you", s, TFT_DARKGREY);
  }
  if (p.emergency || !strcmp(p.squawk, "7700") || !strcmp(p.squawk, "7600") || !strcmp(p.squawk, "7500")) {
    snprintf(s, sizeof s, "Emergency code %s", p.squawk);
    line("", s, TFT_RED);
  }
}

static const char *zoneName();

static void drawInfo() {
  char s[80], t[48];
  int y = 6;
  auto line = [&](const char *label, const char *value) {
    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(top_left);
    canvas.setTextColor(TFT_LIGHTGREY);
    canvas.drawString(label, 6, y);
    canvas.setTextColor(TFT_WHITE);
    canvas.drawString(value, 92, y);
    y += 20;
  };
  snprintf(s, sizeof s, "%.2f, %.2f", latDeg, lonDeg);
  line("Location", haveLocation ? s : "not set");
  if (haveLocation && guessed) line("", "guessed from your IP");
  line("Time zone", zoneName());
  line("Wi-Fi", WiFi.isConnected() ? WiFi.SSID().c_str() : "not connected");
  snprintf(s, sizeof s, "%d km", rangeKm);
  line("Range", s);
  if (fixMs) snprintf(s, sizeof s, "%u s ago", (unsigned)((millis() - fixMs) / 1000));
  line("Updated", fixMs ? s : "not yet");
  snprintf(s, sizeof s, "%d flying, %d on ground", nPlanes - nGround, nGround);
  line("Planes", s);
  int known = 0;
  for (int i = 0; i < nRoutes; i++) known += routes[i].state == R_KNOWN;
  snprintf(s, sizeof s, "%d looked up, %d found", nRoutes, known);
  line("Routes", s);
  if (dataError[0]) {
    snprintf(t, sizeof t, "%s", dataError);
    canvas.setTextColor(TFT_RED);
    line("Error", t);
  }
  note("Planes: adsb.fi (open data)", AREA_H - 84, TFT_DARKGREY);
  note("Routes: adsbdb.com", AREA_H - 66, TFT_DARKGREY);
  button(126, AREA_H - 46, 108, 40, "Setup");
  button(6, AREA_H - 46, 108, 40, showGround ? "Hide ground" : "Show ground");
}

static void drawScreen() {
  canvas.fillSprite(TFT_BLACK);
  xSemaphoreTake(lock, portMAX_DELAY);
  makeViews();
  switch (screen) {
    case SC_NEARBY: drawNearby(); break;
    case SC_RADAR: drawRadar(); break;
    case SC_PLANE: drawPlane(); break;
    case SC_INFO: drawInfo(); break;
  }
  xSemaphoreGive(lock);
  canvas.pushSprite(0, AREA_Y);
}

// Full-screen messages while starting up.
static void status(const char *a, const char *b = "", uint16_t colour = TFT_WHITE) {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setFont(&fonts::FreeSansBold9pt7b);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(colour);
  M5.Display.drawString(a, W / 2, H / 2 - 12);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_LIGHTGREY);
  M5.Display.drawString(b, W / 2, H / 2 + 14);
}

// ---- setup page on the board's own Wi-Fi ------------------------------------------------
// Name, rule for the clock (offset from UTC and daylight saving), and the IANA names that
// ip-api.com may give for it.
static const char *ZONES[][3] = {
  {"Sydney, Melbourne", "AEST-10AEDT,M10.1.0,M4.1.0/3",
   " Australia/Sydney Australia/Melbourne Australia/Hobart Australia/Canberra Australia/Currie "},
  {"Brisbane", "AEST-10", " Australia/Brisbane Australia/Lindeman "},
  {"Adelaide", "ACST-9:30ACDT,M10.1.0,M4.1.0/3", " Australia/Adelaide Australia/Broken_Hill "},
  {"Darwin", "ACST-9:30", " Australia/Darwin "},
  {"Perth", "AWST-8", " Australia/Perth "},
  {"New Zealand", "NZST-12NZDT,M9.5.0,M4.1.0/3", " Pacific/Auckland "},
  {"Japan", "JST-9", " Asia/Tokyo "},
  {"Singapore, China", "<+08>-8", " Asia/Singapore Asia/Shanghai Asia/Hong_Kong Asia/Kuala_Lumpur Asia/Taipei "},
  {"India", "IST-5:30", " Asia/Kolkata Asia/Calcutta "},
  {"UK, Ireland", "GMT0BST,M3.5.0/1,M10.5.0", " Europe/London Europe/Dublin "},
  {"Central Europe", "CET-1CEST,M3.5.0,M10.5.0/3",
   " Europe/Paris Europe/Berlin Europe/Amsterdam Europe/Brussels Europe/Madrid Europe/Rome Europe/Vienna "
   "Europe/Zurich Europe/Stockholm Europe/Oslo Europe/Copenhagen Europe/Prague Europe/Warsaw "},
  {"US Eastern", "EST5EDT,M3.2.0,M11.1.0", " America/New_York America/Detroit America/Toronto "},
  {"US Central", "CST6CDT,M3.2.0,M11.1.0", " America/Chicago America/Winnipeg "},
  {"US Mountain", "MST7MDT,M3.2.0,M11.1.0", " America/Denver America/Edmonton "},
  {"US Pacific", "PST8PDT,M3.2.0,M11.1.0", " America/Los_Angeles America/Vancouver "},
  {"UTC", "UTC0", " UTC Etc/UTC "},
};

// Rough location and time zone from the board's internet address, via ip-api.com (free, no
// key, plain HTTP only). Usually right to the city. Leaves zone empty if it isn't in the list.
static bool guessLocation(float &lat, float &lon, char *zone, size_t zoneLen) {
  WiFiClient client;
  HTTPClient http;
  if (!http.begin(client, "http://ip-api.com/json/?fields=status,lat,lon,timezone")) return false;
  http.setTimeout(8000);
  int code = http.GET();
  String body = code == 200 ? http.getString() : String();
  http.end();
  int a = body.indexOf("\"lat\":"), b = body.indexOf("\"lon\":"), c = body.indexOf("\"timezone\":\"");
  if (body.indexOf("success") < 0 || a < 0 || b < 0) return false;
  lat = body.substring(a + 6).toFloat();
  lon = body.substring(b + 6).toFloat();
  zone[0] = 0;
  if (c >= 0) {
    String name = " " + body.substring(c + 12, body.indexOf('"', c + 12)) + " ";
    for (auto &z : ZONES)
      if (strstr(z[2], name.c_str())) { strncpy(zone, z[1], zoneLen - 1); zone[zoneLen - 1] = 0; }
  }
  return true;
}

static const char *zoneName() {
  for (auto &z : ZONES)
    if (!strcmp(z[1], tz)) return z[0];
  return tz;
}

static void runSetupPortal() {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setFont(&fonts::FreeSansBold9pt7b);
  M5.Display.setTextDatum(top_center);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.drawString("Setup", W / 2, 10);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_LIGHTGREY);
  M5.Display.drawString("Scan to join this board's Wi-Fi,", W / 2, 36);
  M5.Display.drawString("or join Planes-Overhead", W / 2, 54);
  char qr[64];
  snprintf(qr, sizeof qr, "WIFI:T:nopass;S:%s;;", AP_NAME);
  // A white border round the code (its "quiet zone", 4 modules): phone cameras can't find a
  // code drawn edge to edge on a black screen.
  M5.Display.fillRect((W - 170) / 2, 70, 170, 170, TFT_WHITE);
  M5.Display.qrcode(qr, (W - 138) / 2, 86, 138);
  M5.Display.drawString("Fill in the page that opens.", W / 2, 248);
  M5.Display.drawString("If none opens, go to 192.168.4.1", W / 2, 266);
  M5.Display.drawString("Closes after 10 minutes.", W / 2, 286);

  // Fill in what we know: the saved location, or a guess from the internet address if the
  // board is online. Either way it's only a suggestion to check.
  float lat = latDeg, lon = lonDeg;
  bool known = haveLocation;
  if (!known && WiFi.isConnected()) {
    M5.Display.drawString("Looking up your rough location...", W / 2, 304);
    char zone[48];
    if (guessLocation(lat, lon, zone, sizeof zone)) { known = true; if (zone[0]) strcpy(tz, zone); }
    M5.Display.fillRect(0, 303, W, 17, TFT_BLACK);
  }
  char latS[16], lonS[16];
  snprintf(latS, sizeof latS, known ? "%.2f" : "", lat);
  snprintf(lonS, sizeof lonS, known ? "%.2f" : "", lon);
  static String zoneHtml;
  zoneHtml = "<br><label>Time zone</label><select onchange=\"document.getElementById('tz').value=this.value\">";
  for (auto &z : ZONES)
    zoneHtml += String("<option value='") + z[1] + "'" + (strcmp(z[1], tz) ? "" : " selected") + ">" + z[0] + "</option>";
  zoneHtml += "</select>";
  WiFiManagerParameter intro("<p>Your rough location, to 2 decimal places, is enough: it stays on this board. "
                             "South and west are negative, e.g. Sydney is -33.87, 151.21. Leave it blank and "
                             "the board guesses it from your internet address once it's online.</p>");
  WiFiManagerParameter latP("lat", "Latitude", latS, 15, "type='number' step='any'");
  WiFiManagerParameter lonP("lon", "Longitude", lonS, 15, "type='number' step='any'");
  WiFiManagerParameter zoneP(zoneHtml.c_str());
  WiFiManagerParameter tzP("tz", "Time zone rule (filled in from the list)", tz, 47);

  WiFiManager wm;
  wm.setTitle("Planes overhead");
  wm.setParamsPage(true);                            // location on its own page: no need to retype Wi-Fi
  std::vector<const char *> menu = {"wifi", "param", "exit"};
  wm.setMenu(menu);
  wm.addParameter(&intro);
  wm.addParameter(&latP);
  wm.addParameter(&lonP);
  wm.addParameter(&zoneP);
  wm.addParameter(&tzP);
  wm.setBreakAfterConfig(true);
  wm.setConfigPortalTimeout(600);
  auto save = [&] {
    if (strlen(latP.getValue()) && strlen(lonP.getValue()))
      saveSettings(atof(latP.getValue()), atof(lonP.getValue()), tzP.getValue(), false);
    else if (strlen(tzP.getValue())) {
      prefs.begin("planes", false);
      prefs.putString("tz", tzP.getValue());
      prefs.end();
    }
  };
  wm.setSaveConfigCallback(save);
  wm.setSaveParamsCallback([&] { save(); wm.stopConfigPortal(); });
  wm.startConfigPortal(AP_NAME);
  status("Restarting", "", TFT_CYAN);
  delay(1000);
  ESP.restart();
}

static bool connectWifi() {
  status("Joining Wi-Fi", "");
  WiFi.mode(WIFI_STA);
  WiFi.begin();                                      // the network saved by the setup page
  for (int i = 0; i < 150 && !WiFi.isConnected(); i++) delay(100);
  return WiFi.isConnected();
}

static void setClock() {
  status("Setting the clock", "pool.ntp.org");
  configTzTime(tz, "pool.ntp.org", "time.google.com");
  for (int i = 0; i < 100 && time(nullptr) < 1700000000; i++) delay(100);
}

// ---- touch and serial -------------------------------------------------------------------
static void pick(const Plane &p) {
  strcpy(selHex, p.hex);
  selPlane = p;
  selKnown = true;
  selFixMs = fixMs;
}

static void touch(int x, int y) {
  if (y >= TAB_Y) {
    screen = min(x / (W / NSCREEN), NSCREEN - 1);
    drawTabs();
    drawScreen();
    return;
  }
  int ay = y - AREA_Y;
  xSemaphoreTake(lock, portMAX_DELAY);
  makeViews();
  if (screen == SC_NEARBY) {
    if (ay < CTRL_H) {
      if (x < 96) { showGround = !showGround; listTop = 0; }
      else if (x < 170) listTop -= ROWS;
      else listTop += ROWS;
    } else {
      int r = listTop + (ay - CTRL_H) / ROW_H;
      if (r < nViews) { pick(planes[views[r].i]); screen = SC_PLANE; }
    }
  } else if (screen == SC_RADAR) {
    if (x >= W - 76 && ay < 34) {                    // zoom: - out, + in
      int k = rangeIndex();
      k = constrain(k + (x < W - 38 ? 1 : -1), 0, NRANGES - 1);
      if (RANGES_KM[k] != rangeKm) {
        rangeKm = RANGES_KM[k];
        saveRange();
        if ((int32_t)(nextFetchMs - millis()) > 2000) nextFetchMs = millis() + 2000;   // ask again soon
      }
    } else {
      int best = -1, bx, by, bd = 24 * 24;            // the closest plane to the tap, within 24 px
      for (int k = 0; k < nViews; k++) {
        if (!radarXY(views[k], bx, by)) continue;
        int d = (bx - x) * (bx - x) + (by - ay) * (by - ay);
        if (d < bd) { bd = d; best = k; }
      }
      if (best >= 0) pick(planes[views[best].i]);
    }
  } else if (screen == SC_INFO && ay >= AREA_H - 46) {
    if (x >= 120) { xSemaphoreGive(lock); runSetupPortal(); }   // restarts when done
    else showGround = !showGround;
  }
  xSemaphoreGive(lock);
  drawTabs();
  drawScreen();
}

static void screenshot() {
  static uint16_t row[W];
  Serial.printf("SHOT %d %d\n", W, H);
  for (int y = 0; y < H; y++) {
    M5.Display.readRect(0, y, W, 1, row);
    Serial.write((const uint8_t *)row, W * 2);
  }
  Serial.flush();
}

static void printStats() {
  xSemaphoreTake(lock, portMAX_DELAY);
  makeViews();
  Serial.printf("--- %d planes (%d on the ground), %d routes, range %d km, PSRAM %u free, heap %u free\n", nPlanes,
                nGround, nRoutes, rangeKm, (unsigned)ESP.getFreePsram(), (unsigned)ESP.getFreeHeap());
  if (dataError[0]) Serial.printf("--- error: %s\n", dataError);
  char a[24];
  for (int k = 0; k < nViews; k++) {
    const View &v = views[k];
    const Plane &p = planes[v.i];
    const Route *r = goodRoute(p, v.lat, v.lon);
    fmtAlt(a, sizeof a, p);
    Serial.printf("  %-8s %-4s %6.1f km %-3s %5.1f deg up  %-13s %4.0f kt  %s%s%s\n", nameOf(p), p.type, v.m / 1000,
                  compass(v.brg), v.el, a, p.gs, r ? r->from : "", r ? " > " : "", r ? r->to : "");
  }
  xSemaphoreGive(lock);
}

static int fakeX = -1, fakeY = -1;
static bool clicked(int &x, int &y) {
  static char line[24];
  static int len;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[len] = 0;
      if (!strcmp(line, "shot")) screenshot();
      if (!strcmp(line, "stats")) printStats();
      if (!strncmp(line, "tap ", 4)) sscanf(line + 4, "%d %d", &fakeX, &fakeY);
      len = 0;
    } else if (len < 23) line[len++] = c;
  }
  M5.update();
  if (fakeX >= 0) { x = fakeX; y = fakeY; fakeX = -1; return true; }
  auto t = M5.Touch.getDetail();
  if (!t.wasClicked()) return false;
  x = t.x;
  y = t.y;
  return true;
}

void setup() {
  M5.begin();
  Serial.begin(115200);
  M5.Display.setRotation(1);                         // portrait on the CoreS3, as the other demos
  canvas.createSprite(W, AREA_H);
  lock = xSemaphoreCreateMutex();
  planes = (Plane *)bigAlloc(MAX_PLANES * sizeof(Plane));
  incoming = (Plane *)bigAlloc(MAX_PLANES * sizeof(Plane));
  views = (View *)bigAlloc(MAX_PLANES * sizeof(View));
  routes = (Route *)bigAlloc(MAX_ROUTES * sizeof(Route));
  loadSettings();
  if (!connectWifi()) {
    status(haveLocation ? "Can't join Wi-Fi" : "Welcome", "Opening setup...", haveLocation ? TFT_RED : TFT_WHITE);
    delay(2000);
    runSetupPortal();                                // restarts when done
  }
  if (!haveLocation) {                               // left blank in setup: guess it, change it in Setup
    status("Looking up your rough location", "ip-api.com");
    char zone[48];
    float lat, lon;
    if (!guessLocation(lat, lon, zone, sizeof zone)) runSetupPortal();
    saveSettings(lat, lon, zone, true);
    loadSettings();
  }
  setClock();                                        // only for the clock on screen: carry on without it
  xTaskCreatePinnedToCore(netTask, "net", 12288, nullptr, 1, nullptr, 0);
  M5.Display.fillScreen(TFT_BLACK);
  drawBar();
  drawTabs();
  drawScreen();
}

void loop() {
  static uint32_t lastDraw, lastGen;
  uint32_t ms = millis();
  int x, y;
  if (clicked(x, y)) touch(x, y);
  // Once a second, or as soon as new positions arrive: the planes move between updates.
  if (ms - lastDraw >= 1000 || lastGen != dataGen) {
    lastGen = dataGen;
    lastDraw = ms;
    drawBar();
    drawScreen();
  }
  delay(5);
}
