// Parsing and geometry for the plane tracker, kept free of Arduino so tools/planes_test.cpp can
// check it on a Mac against saved replies.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double DEG = M_PI / 180, EARTH_M = 6371000, KT_MS = 0.514444, FT_M = 0.3048;

// One aircraft from adsb.fi (ADSBexchange v2 fields).
struct Plane {
  char hex[8];           // ICAO 24-bit address (a ~ in front: not a real one, from TIS-B)
  char flight[9];        // callsign, spaces trimmed
  char reg[11];          // registration
  char type[5];          // ICAO type code, e.g. B789
  char desc[34];         // e.g. BOEING 787-9 Dreamliner
  char owner[32];        // owner or operator
  char squawk[5];
  bool hasPos, onGround, emergency;
  float lat, lon;        // when fetched, less seenPos
  float seenPos;         // seconds old the position was when fetched
  int32_t alt;           // feet, barometric
  bool hasAlt;
  float gs, track;       // knots and degrees; gs < 0 unknown
  int16_t rate;          // feet a minute
};

// The value after "key": inside one object, or null.
static const char *field(const char *b, const char *e, const char *key) {
  char pat[24];
  int n = snprintf(pat, sizeof pat, "\"%s\":", key);
  for (const char *p = b; p + n <= e; p++)
    if (*p == '"' && !memcmp(p, pat, n)) return p + n;
  return nullptr;
}

static bool str(const char *b, const char *e, const char *key, char *out, size_t room) {
  const char *v = field(b, e, key);
  out[0] = 0;
  if (!v || *v != '"') return false;
  size_t n = 0;
  for (v++; v < e && *v != '"' && n + 1 < room; v++) out[n++] = *v;
  while (n && out[n - 1] == ' ') n--;
  out[n] = 0;
  return n > 0;
}

static bool num(const char *b, const char *e, const char *key, double &out) {
  const char *v = field(b, e, key);
  if (!v || !(*v == '-' || (*v >= '0' && *v <= '9'))) return false;
  out = strtod(v, nullptr);
  return true;
}

static bool parsePlane(const char *b, const char *e, Plane &p) {
  memset(&p, 0, sizeof p);
  if (!str(b, e, "hex", p.hex, sizeof p.hex)) return false;
  str(b, e, "flight", p.flight, sizeof p.flight);
  str(b, e, "r", p.reg, sizeof p.reg);
  str(b, e, "t", p.type, sizeof p.type);
  str(b, e, "desc", p.desc, sizeof p.desc);
  str(b, e, "ownOp", p.owner, sizeof p.owner);
  str(b, e, "squawk", p.squawk, sizeof p.squawk);
  char em[16];
  p.emergency = str(b, e, "emergency", em, sizeof em) && strcmp(em, "none");
  double v = 0, w = 0;
  p.hasPos = num(b, e, "lat", v) && num(b, e, "lon", w);
  p.lat = v;
  p.lon = w;
  p.seenPos = num(b, e, "seen_pos", v) ? v : 0;
  const char *a = field(b, e, "alt_baro");
  if (a && *a == '"') p.onGround = true;             // "ground"
  else if (num(b, e, "alt_baro", v)) { p.alt = (int32_t)v; p.hasAlt = true; }
  else if (num(b, e, "alt_geom", v)) { p.alt = (int32_t)v; p.hasAlt = true; }
  p.gs = num(b, e, "gs", v) ? v : -1;
  p.track = num(b, e, "track", v) ? v : (num(b, e, "true_heading", v) ? v : 0);
  p.rate = num(b, e, "baro_rate", v) || num(b, e, "geom_rate", v) ? (int16_t)fmax(-32000, fmin(32000, v)) : 0;
  return true;
}

// Reads the "ac" array of an adsb.fi reply into out. Returns how many, or -1 if there's no array.
static int parsePlanes(const char *json, Plane *out, int room) {
  const char *p = strstr(json, "\"ac\":[");
  if (!p) return -1;
  p += 6;
  int n = 0, depth = 0;
  bool inStr = false;
  const char *start = nullptr;
  for (; *p && n < room; p++) {
    char c = *p;
    if (inStr) {
      if (c == '\\' && p[1]) p++;
      else if (c == '"') inStr = false;
      continue;
    }
    if (c == '"') inStr = true;
    else if (c == '{') { if (depth++ == 0) start = p; }
    else if (c == '}') { if (--depth == 0 && start && parsePlane(start, p + 1, out[n])) n++; }
    else if (c == ']' && depth == 0) break;
  }
  return n;
}

// ---- where it is from you ------------------------------------------------------------------
static void distBearing(double lat1, double lon1, double lat2, double lon2, double &m, double &brg) {
  double p1 = lat1 * DEG, p2 = lat2 * DEG, dl = (lon2 - lon1) * DEG;
  double a = sin((p2 - p1) / 2), b = sin(dl / 2);
  m = 2 * EARTH_M * asin(sqrt(a * a + cos(p1) * cos(p2) * b * b));
  brg = fmod(atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)) / DEG + 360, 360);
}

// Moves a point m metres along a bearing (a flat Earth is close enough for a few kilometres).
static void moveAlong(double &lat, double &lon, double brg, double m) {
  lat += m * cos(brg * DEG) / EARTH_M / DEG;
  lon += m * sin(brg * DEG) / (EARTH_M * cos(lat * DEG)) / DEG;
}

// Degrees above your horizon of something alt feet up, m metres away along the ground. Allows
// for the Earth's curve, with the usual 4/3 for light bending, and for you at sea level.
static double elevation(double altFt, double m) {
  double h = altFt * FT_M - m * m / (2 * EARTH_M * 4 / 3);
  return atan2(h, m) / DEG;
}

static const char *compass(double az) {
  static const char *P[] = {"N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
                            "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"};
  return P[(int)floor(fmod(az + 360, 360) / 22.5 + 0.5) % 16];
}

// ---- routes from adsbdb.com ---------------------------------------------------------------
enum { R_WANTED, R_ASKING, R_KNOWN, R_UNKNOWN };
struct Route {
  char cs[9];
  uint8_t state;
  char from[5], to[5];            // IATA codes, or ICAO if there's no IATA one
  char fromCity[24], toCity[24], airline[28];
  float fromLat, fromLon, toLat, toLon;
};

// An airline flight number: three letters then a digit, e.g. QFA73. Other callsigns (private
// planes, helicopters, the military) aren't in the route lists, so aren't looked up.
static bool airlineCallsign(const char *cs) {
  for (int i = 0; i < 3; i++)
    if (cs[i] < 'A' || cs[i] > 'Z') return false;
  return cs[3] >= '0' && cs[3] <= '9';
}

static bool airport(const char *json, const char *which, char *code, size_t codeRoom, char *city, size_t cityRoom,
                    float &lat, float &lon) {
  char key[20];
  snprintf(key, sizeof key, "\"%s\":{", which);
  const char *b = strstr(json, key);
  if (!b) return false;
  const char *e = strchr(b + strlen(key), '}');
  if (!e) return false;
  if (!str(b, e, "iata_code", code, codeRoom)) str(b, e, "icao_code", code, codeRoom);
  if (!str(b, e, "municipality", city, cityRoom)) str(b, e, "name", city, cityRoom);
  double v = 0, w = 0;
  if (!num(b, e, "latitude", v) || !num(b, e, "longitude", w)) return false;
  lat = v;
  lon = w;
  return code[0];
}

static bool parseRoute(const char *json, Route &r) {
  if (!strstr(json, "\"flightroute\"")) return false;
  const char *a = strstr(json, "\"airline\":{");
  r.airline[0] = 0;
  if (a) str(a, a + strlen(a), "name", r.airline, sizeof r.airline);
  return airport(json, "origin", r.from, sizeof r.from, r.fromCity, sizeof r.fromCity, r.fromLat, r.fromLon) &&
         airport(json, "destination", r.to, sizeof r.to, r.toCity, sizeof r.toCity, r.toLat, r.toLon);
}

// The route lists hold a callsign's usual route, and airlines reuse flight numbers, so a route
// can be for a different flight. Believes it only if the plane is near the way from one airport
// to the other: no more than a fifth longer, plus 150 km for the climb out and the approach.
static bool routeFits(const Route &r, double lat, double lon) {
  double a, b, whole, brg;
  distBearing(r.fromLat, r.fromLon, lat, lon, a, brg);
  distBearing(lat, lon, r.toLat, r.toLon, b, brg);
  distBearing(r.fromLat, r.fromLon, r.toLat, r.toLon, whole, brg);
  return a + b <= whole * 1.2 + 150000;
}
