// Checks planes.h on the Mac against saved replies:
//   c++ -O2 -std=c++17 -I firmware/src tools/planes_test.cpp -o planes_test
//   ./planes_test LAT LON adsbfi.json [adsbdb.json...]
#include <stdio.h>
#include <string>
#include "planes.h"

static std::string slurp(const char *path) {
  FILE *f = fopen(path, "rb");
  if (!f) { perror(path); exit(1); }
  std::string s;
  char buf[4096];
  size_t n;
  while ((n = fread(buf, 1, sizeof buf, f)) > 0) s.append(buf, n);
  fclose(f);
  return s;
}

int main(int argc, char **argv) {
  if (argc < 4) { fprintf(stderr, "usage: planes_test LAT LON adsbfi.json [adsbdb.json...]\n"); return 1; }
  double lat = atof(argv[1]), lon = atof(argv[2]);
  std::string body = slurp(argv[3]);
  static Plane p[300];
  int n = parsePlanes(body.c_str(), p, 300);
  printf("%d aircraft\n", n);
  for (int i = 0; i < n; i++) {
    double m = 0, brg = 0;
    if (p[i].hasPos) distBearing(lat, lon, p[i].lat, p[i].lon, m, brg);
    printf("%-6s %-8s %-7s %-4s %6s ft %5.0f kt %3.0f deg  %5.1f km %-3s  el %5.1f  %s%s\n", p[i].hex, p[i].flight,
           p[i].reg, p[i].type, p[i].onGround ? "ground" : p[i].hasAlt ? std::to_string(p[i].alt).c_str() : "?",
           p[i].gs, p[i].track, m / 1000, compass(brg), p[i].hasAlt ? elevation(p[i].alt, m) : 0.0,
           airlineCallsign(p[i].flight) ? "airline " : "", p[i].desc);
  }
  for (int a = 4; a < argc; a++) {
    std::string j = slurp(argv[a]);
    Route r = {};
    bool ok = parseRoute(j.c_str(), r);
    printf("%s: %s %s %s (%s) > %s (%s), fits a plane at %.2f, %.2f: %s\n", argv[a], ok ? "ok" : "NO ROUTE",
           r.airline, r.from, r.fromCity, r.to, r.toCity, lat, lon, ok && routeFits(r, lat, lon) ? "yes" : "no");
  }
}
