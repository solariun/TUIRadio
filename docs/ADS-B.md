# ADS-B and Mode S in TUIRadio

How the 1090 MHz receiver (`src/decoders/Adsb.*`) works, what it reads, and how the
flight map is made. The user's guide is in the README (*ADS-B flight map*); the
normative description is spec §6f and decisions D44–D46.

## 1. What is on 1090 MHz

Every Mode S transponder answers ground radar on 1090 MHz, and an ADS-B-equipped
aircraft also broadcasts *extended squitters* by itself about twice a second. Each
transmission is pulse-position modulated at 1 Mbit/s:

```
 preamble (8 us)                     data: 56 or 112 bits, 1 us each
 |#_#____#_#______|  bit 1 = |#_|  bit 0 = |_#|   (# = 0.5 us of carrier)
  0 1   3.5 4.5   8
```

The first five bits are the *downlink format* (DF), which fixes the length: DF0–15
are 56 bits, DF16–24 112. The last 24 bits are a CRC (generator `0xFFF409`). In
DF11/17/18 the CRC is plain (remainder 0); in DF0/4/5/16/20/21 it is XORed with the
aircraft's 24-bit address (*address/parity*), so the remainder *is* the address.

| DF | What | TUIRadio reads |
|---|---|---|
| 0, 16 | air-air surveillance | altitude, on ground |
| 4, 20 | altitude reply | altitude, flight status; DF20 Comm-B BDS 2,0 callsign |
| 5, 21 | identity reply | squawk; DF21 Comm-B BDS 2,0 callsign |
| 11 | all-call reply / acquisition squitter | address, capability |
| 17 | extended squitter (ADS-B) | by type code, below |
| 18 | extended squitter, non-transponder / TIS-B / ADS-R | as DF17 |

DF17/18 type codes: 1–4 identification (callsign, emitter category), 5–8 surface
position (movement, track), 9–18 airborne position with barometric altitude, 19
velocity (ground speed and track, or air speed and heading; vertical rate), 20–22
airborne position with GNSS height, 28 aircraft status (emergency, squawk), 29 target
state (selected altitude), 31 operational status (ADS-B version).

## 2. The demodulator

1. **Magnitude.** |I + jQ| per sample. Rates of 8 MS/s and up are summed down to
   4–8 MS/s (a HackRF at 20 MS/s becomes 4 MS/s).
2. **Integrals.** A prefix sum lets the energy over any span be read with
   fractions of a sample at its ends, so a half bit is measured exactly at any rate.
3. **Preamble.** Tried every 1/6 µs or less (three phases a sample at 2.4 MS/s):
   the four pulses well above the noise floor (median magnitude × the threshold,
   6 dB by default) and above the quiet stretches 1.5–3.5 and 5–7.5 µs. The phases
   that pass are ranked by how dark the two short gaps (0.5–1, 4–4.5 µs) are — the
   best-timed first.
4. **Bits.** From 3 MS/s, each bit's two halves are compared. Below 3 MS/s a
   sample covers parts of two half bits, so the bits are chosen together: a
   two-state Viterbi predicts each sample from how much of it the high half bits
   cover and keeps the most likely sequence, ending with a quiet bit-time after the
   frame.
5. **CRC.** A clean frame on any ranked phase is taken; only if none, one wrong bit
   is mended (DF17/18, never in the DF) on the best phase. DF11 is taken only with
   remainder 0; address/parity replies only from an aircraft heard in DF11/17/18
   within two minutes.

Measured on synthetic IQ (`tests/test_decoders_adsb.cpp`, spec E73): every frame at
2.4, 3.2, 8 and 20 MS/s at 18 dB (pulse amplitude over the noise RMS per sample);
98 % at 14 dB and 85 % at 12 dB at 2.4 MS/s; 2.0 and 2.048 MS/s need about 6 dB
more (two samples a bit cannot tell a frame half a sample off). So the program
raises a lower rate to 2.4 MS/s (RTL-SDR) or 4 MS/s (HackRF).

## 3. Positions: CPR

Positions are sent as 17-bit *compact position reports* in two flavours, even and
odd, with 60 and 59 latitude zones. Two of them less than 10 s apart give the
position anywhere on earth (*global* decoding); one of them gives it only near a
known reference (*local* decoding: within 180 NM airborne, 45 NM on the surface).
TUIRadio decodes:

* globally from an even and an odd frame of the same aircraft (the newest one's
  position);
* locally from the aircraft's own fix of the last minute;
* locally from the receiver's position (Settings > Decoder > Receiver lat / lon, or
  the locator), so an aircraft is placed from its first position frame; a result
  more than 333 km from the receiver is refused;
* surface positions locally only.

A new fix implying more than 2800 km/h from the last is dropped.

## 4. Altitudes and squawks

The 13-bit altitude field (DF0/4/16/20) and the 12-bit one (airborne positions) have
a Q bit: Q = 1, 25-ft steps (25 × n − 1000 ft); Q = 0, the old Gillham (Mode C) code
in 100-ft steps — a Gray code for 500-ft steps and a reflected five-step code for the
hundreds, read by a cascade of exclusive-ors. The squawk is the four octal digits
A B C D of the 13-bit identity field (C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4).
Squawks 7500, 7600 and 7700 (and the emergency state of type code 28) mark an
emergency: the event line says which, the aircraft turns red on the map.

## 5. The map

The map is Natural Earth's 1:50m coastlines, land borders and lakes (public
domain). `tools/mapgen.cpp` turns the GeoJSON files into `data/maps/world-50m.bin`:

```
"TRWMAP01"  layers(1 byte)
  layer: style(1: 0 coast, 1 border, 2 water)  lines(varint)
    line: points(varint)  then per point lon, lat as zigzag varints of
          1/1000 degree, the first absolute, the rest as steps
```

98,788 points in 281 kB; `make` compiles it into the program (`tools/embed.cpp`), and
`src/app/WorldMap.cpp` reads it back, checking every count against the bytes left.
It is drawn by Graphicx's `MapView` (braille dots, equirectangular about the view's
centre): lines outside the view are skipped by their bounding boxes, segments are
clipped before they are drawn, and points closer than a dot are skipped, so the
whole world draws in about 2 ms.

### The dashboard

`src/decoders/AdsbInfo.*` works out what the dashboard shows, from ADS-B data alone:

* **Operator**: a callsign of three letters then a digit starts with an ICAO airline
  designator (BAW15: BAW, British Airways); a short table of about 150 is built in. A
  registration as callsign (PHABC, PKAR23) has none.
* **Military**: callsign prefixes of air forces and transport commands (RCH, RRR, GAF, ASY
  ...) or an address in the US military block ADF7C8-AFFFFF.
* **Phase**: on the ground by the ground flag; else climbing or descending beyond 300
  ft/min, level otherwise.
* **Closest approach**: flat earth from the receiver. With d the distance, b the bearing
  to the aircraft, t its track and v its speed, the angle off the way home is
  a = t - (b + 180); it passes |d sin a| km away after d cos a km (none when d cos a <= 0:
  flying away), that is d cos a / v hours. Only airborne aircraft at 50 kt or more.
  *Coming up* lists those passing within 25 km in the next hour.

## 6. Testing it without an aircraft

* `bin/tuiradio --demo -f 1090M --decoder adsb`: six aircraft around Schiphol
  (52.31 N, 4.76 E), one squawking 7700; set the receiver there (Settings > Decoder,
  52.31 / 4.76) for distances and range rings.
* `dec::AdsbDecoder::feedAvr("*8D4840D6202CC371C32CE0576098;", t)` feeds dump1090's
  raw lines, e.g. from another receiver.
* `dec::enc::modesIq()` (AdsbEncoders.h) makes the pulses of any frames as IQ at any
  rate, with noise and a carrier offset.

## 7. Credits and limits

Field layouts and the worked examples used as test vectors follow *The 1090 MHz
Riddle* by Junzi Sun (TU Delft, 2021, CC BY-SA 4.0) and ICAO Annex 10 Vol. IV /
RTCA DO-260B. The code is TUIRadio's own. Not yet: a real aircraft (spec P38),
Comm-B registers other than BDS 2,0, DF24, an aircraft database (P39).
