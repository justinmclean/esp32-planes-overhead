# Planes overhead

The planes in the air around you, on an M5Stack CoreS3: a list, a radar, and the details of any plane you pick, down to which way to look and how high.

![Nearby, Radar, Plane and Info screens](docs/screens.png)

## What it does

- **Nearby** lists the planes in the air, closest first: callsign, type, route, distance and direction, height and speed. Colour shows height: orange below 10,000 ft, yellow below 25,000 ft, blue above.
- **Radar** shows them around you, north at the top, each pointing the way it's flying. Tap a plane to pick it. Zoom with + and - in the corner, from 5 to 200 km across the radius.
- **Plane** shows the picked plane: airline, aircraft, where it's from and going, height, climbing or descending, speed, heading, how far away it is and where to look ("WNW, 3 deg up").
- **Info** shows your location, the data's age, counts and credits, and opens Setup. It can also show the planes on the ground.

Positions update every 10 seconds, and between updates each plane is moved along by its speed and heading, so the radar doesn't jump.

## Setup

The first time it starts, the board opens its own Wi-Fi network, `Planes-Overhead`. Scan the QR code on the screen or join it from your phone, then fill in:

- your Wi-Fi;
- your rough latitude and longitude (2 decimal places is plenty);
- your time zone, for the clock.

Leave the location blank and the board guesses it from your internet address. Info says when the location is a guess. Everything stays on the board. Setup on the Info screen changes it later.

If the board already knows a Wi-Fi network (from another app on the same Launcher), it joins it straight away and guesses the location.

## How it works

Planes broadcast their position, height, speed and callsign about twice a second (ADS-B). Volunteers' receivers pick them up and pool them, and [adsb.fi](https://adsb.fi) makes the pooled data open. The board asks adsb.fi for the planes within its range every 10 seconds (the limit is one request a second) and backs off when it gets an error.

Routes come from [adsbdb.com](https://www.adsbdb.com), looked up only for airline flight numbers (three letters then a number, such as QFA73) and only for the planes on screen. The route lists hold a flight number's usual route, and airlines reuse flight numbers, so a route is shown only if the plane is on the way from one airport to the other. Otherwise the Plane screen says the route on file doesn't fit.

"Deg up" is the angle above the horizon, allowing for the Earth's curve.

## Checking it

`tools/planes_test.cpp` runs the parser and the maths on the Mac against saved replies:

```bash
c++ -O2 -std=c++17 -I firmware/src tools/planes_test.cpp -o planes_test
curl -s -o fi.json https://opendata.adsb.fi/api/v3/lat/-33.87/lon/151.21/dist/15
curl -s -o qfa73.json https://api.adsbdb.com/v0/callsign/QFA73
./planes_test -33.87 151.21 fi.json qfa73.json
```

Its distances and directions agree with adsb.fi's own (`dst` and `dir`) to the 0.1 km shown.

Over USB serial, `stats` lists the planes the board sees, `shot` sends the screen (`python3 tools/screenshot.py /dev/cu.usbmodem1101 out.png`), and `tap X Y` touches it.

## Build

```bash
cd firmware
pio run -t upload
```

It is built to fit a 1.375 MB [Launcher](https://github.com/bmorcelli/Launcher) slot, and the build fails if it doesn't.

## Credits

- Plane data: [adsb.fi](https://adsb.fi) open data, for personal, non-commercial use.
- Routes: [adsbdb.com](https://www.adsbdb.com). Its route data is the work of David Taylor and Jim Mason.
- Location guess: [ip-api.com](https://ip-api.com).
- Setup page: [WiFiManager](https://github.com/tzapu/WiFiManager).

## Licence

MIT
