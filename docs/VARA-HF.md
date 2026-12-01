# VARA HF over-the-air protocol: a receiver's specification

This document describes the VARA HF modem's signal as far as it is currently
understood: what is on the air, how to generate every table a receiver needs,
and how to turn received audio back into bytes and meanings. It is written for
people implementing a receiver (such as TUIRadio's C++ port in
`src/decoders/vara/`) and for anyone studying the protocol.

Contents

1. Scope, status and provenance
2. The generator
3. The two seeds
4. Bandwidths and the level ladder
5. Per-level tables drawn from the table seed
6. Forward error correction
7. Whitening, checksum and frame layout
8. Physical layers
9. Control frames
10. Upper layers
11. Session flow
12. Receiver notes, open questions
13. Glossary and references

---

## 1. Scope, status and provenance

### 1.1 What VARA HF is

VARA HF is a proprietary HF data modem by José Alberto Nieto Ros, EA5HVK. It
runs as a sound-card program and is used by amateur radio stations for
connected (ARQ) sessions, for example by e-mail and chat programs, and for
unconnected broadcasts and beacons. The vendor has not published the
over-the-air protocol.

### 1.2 Where this description comes from

Everything here comes from **vara-by-ear** (github.com/whatthebaud/vara-by-ear,
MIT license), a decoder that works the protocol out from received signals. It
contains no tables, seeds, codewords or phrase lists of its own: it learns the
two seeds from the audio, generates every table from them, and learns the
text-compression phrase list from a recording. Its source file
`vara_turbo_decode.py` is the reference for every constant and procedure in
this document; `learn_phrases.py` and `make_lessons.py` are the references for
text compression and for the transmit side as far as it is reproduced. All
numbers in tables and worked examples were checked against that code, many by
running it.

**Nothing here comes from the vendor.** It describes what a receiver can
observe and what the reference decoder does to decode it. Where the reference
itself says that a value was "found by test", or where the meaning of a field
is inferred from behaviour rather than proven, this document says so with one
of these marks:

| Mark | Meaning |
|---|---|
| (observed) | Seen in recordings; the decoder depends on it and it works. |
| (found by test) | A constant chosen because decoding works only with it; the reference says so. |
| (inferred) | A meaning or purpose deduced from behaviour, not proven. |
| (unknown) | Not established. |

The aim is a receiver. The transmit side is described only as far as it
follows from the receiver (and as far as `make_lessons.py` reproduces it for
tone-shift and OFDM-PSK frames, which the reference decoder decodes).

### 1.3 Conventions

| Item | Convention |
|---|---|
| Audio | Upper sideband (USB) receiver audio. The signal is centred on **1500 Hz** of audio. The dial frequency is 1.5 kHz below the signal's centre. |
| Sample rate | **48 000 Hz** throughout. Tone-shift symbol lengths are quoted "at 3 kHz" (samples at 3000 Hz) and are 16 times longer at 48 kHz. PSK carriers are processed at a 3000 Hz complex baseband. |
| Frequencies | Audio frequencies in Hz. A tone "bin" is a multiple of the tone spacing: frequency = bin × spacing. |
| Bit order in bytes | **Most significant bit first.** Byte strings become bit strings MSB first (as `numpy.packbits`/`unpackbits` with the default big-endian bit order). |
| Bits per symbol | A symbol's bit group is read MSB first into a label (an integer). |
| Multi-byte integers | The checksum is stored **big-endian** (high byte first). |
| Generator states | 24-bit integers, written in hex (`0xC04586`). |
| Indices | Zero-based unless stated. Levels are numbered from 1 (row 1 of a table is level 1). |
| Soft values (LLR) | Positive means bit 1. |
| "Draw(m)" | One output of the generator: an integer in 0 .. m−1 (section 2). |

---

## 2. The generator

Every table of the protocol (interleavers, hop patterns, pilots, marker
positions, whitening, phase tables, control codewords) is drawn from a single
kind of pseudo-random generator.

### 2.1 State and step

The generator is a 24-bit linear congruential generator:

```
state' = (state × 0xFD43FD + 0xC39EC3) mod 2^24
```

| Constant | Value |
|---|---|
| Multiplier a | `0xFD43FD` (16 597 949) |
| Increment c | `0xC39EC3` (12 820 163) |
| Modulus | 2^24 |
| Initial state (before any seeding) | `0x050000` |
| Inverse of a mod 2^24 | `0x093155` |

These are the constants of the Microsoft Visual Basic runtime's `Rnd`
function, and the seeding of 2.3 matches its `Randomize` statement (observed:
the reference only says "seeded the way the original runtime does it").

### 2.2 Draw(m): single-precision output with exact rounding

A draw **first steps** the state, then scales it:

```
draw(m):
    state = step(state)
    return floor( float32( float32(state / 2^24) × m ) )
```

`state / 2^24` is exact in single precision (24 bits). The product with `m` is
rounded to single precision (24 significant bits, **round half to even**)
before the floor. Integer form, as the reference implements it:

```
product = state × m                       (exact integer)
shift   = max(0, bitlength(product) − 24)
r       = product >> shift
if shift > 0:
    rest = product mod 2^shift ; half = 2^(shift−1)
    if rest > half or (rest == half and r is odd):  r += 1
return (r << shift) >> 24
```

The rounding matters: it occasionally gives one more than `floor(state × m /
2^24)`. Example: state after the step `0xDF8A08`, m = 39 235 → rounded result
**34 260**, exact floor 34 259.

For m = 2 the product never needs rounding, so `draw(2) = state >> 23` (the
top bit of the new state).

### 2.3 Seeding: seeded(n)

```
seeded(n):
    state = 0x395886                          (reset value)
    hi    = upper 32 bits of the IEEE-754 double of n
    mix   = ((hi & 0xFFFF) XOR (hi >> 16)) & 0xFFFF
    state = (state & 0xFF) | (mix << 8)       → low byte is always 0x86
```

Every seeded state therefore has low byte **0x86** ("RESET_LOW_BYTE"), so there
are only 65 536 seedable states: `0x86 | (mix << 8)`. Several numbers can give
the same state (the double's low word is ignored, and the XOR folds).

Example: n = 1 → double `0x3FF0000000000000`, hi = `0x3FF00000`, mix =
`0x0000 XOR 0x3FF0` = `0x3FF0`, state `0x3FF086`.

### 2.4 Reseeding: reseed(x)

Codebooks and some streams are started with a "reseed" from an integer x that
may exceed 32 767:

```
reseed(x):
    seeded(x mod 32768)
    step the state (x div 32768) + 1 times     (steps, not draws: no output)
```

Note that `reseed(x)` leaves the state one step past `seeded(x mod 32768)` even
for small x, so the first draw after a reseed uses the second state of the
sequence.

### 2.5 Stepping back

Because the multiplier is odd it is invertible mod 2^24:

```
step_back(state) = ((state − 0xC39EC3) × 0x093155) mod 2^24
```

This lets a receiver run a stream backwards: from the state behind an observed
codeword to the reseed that began its codebook (section 9.6).

### 2.6 Permutations by rejection

An interleaver of size n is drawn by rejection:

```
permutation(n):
    out = [] ; seen = [false] × n
    while len(out) < n:
        v = draw(n)
        if not seen[v]: seen[v] = true ; out.append(v)
    return out
```

The number of draws consumed is random (about n·ln n), so two seeds whose
streams become aligned after a few hundred draws can finish a permutation on
the same draw and produce identical tables afterwards (see 3.2).

### 2.7 Test vectors

| Test | Result |
|---|---|
| `seeded(0)` | `0x000086` |
| `seeded(1)` | `0x3FF086` |
| `seeded(43)`, `seeded(11009)`, `seeded(44037)` | `0xC04586` (the table seed state, 3.1) |
| `seeded(292)` | `0x007286` (the whitening seed state) |
| `seeded(32767)` | `0xBF1F86` |
| `reseed(0)`, `reseed(1)`, `reseed(100)` | `0x553531`, `0x556531`, `0x382A31` |
| `reseed(32767)`, `reseed(32768)`, `reseed(70000)` | `0x53D831`, `0x520330`, `0x5FAA33` |
| `reseed(43)` | `0x686631` (= one step after `0xC04586`) |
| `step(0)` | `0xC39EC3` |
| `step_back(0x686631)` | `0xC04586` |
| From `0xC04586`: six `draw(8)` | states `0x686631, 0x1C7030, 0xAB0E33, 0xEF002A, 0x83C645, 0x139FF4`; values `3, 0, 5, 7, 4, 0` |
| From `0x123456`: draw(2), draw(8), draw(37), draw(1000), draw(39235), draw(65536) | `0, 0, 35, 174, 21815, 43566` |
| From `0xC04586`: first ten of `permutation(300)` | `122, 33, 200, 280, 154, 22, 48, 158, 224, 172` |

---

## 3. The two seeds

### 3.1 What they are

Two generator states determine everything that is not built into the procedure:

| Seed | State | Seeding numbers that give it | Generates |
|---|---|---|---|
| **Table seed** | `0xC04586` | 43, 11 009, 44 037 | Every level's channel interleaver, turbo interleaver, hop pattern, pilots and marker positions, for each bandwidth (section 5). |
| **Whitening seed** | `0x007286` | 292 | The whitening bit sequence (7.1), the PSK phase table (8.3.4) and the OFDM phase table (8.4.3). |

Both states were learned from recordings (observed: the same pair results from
the sample recording and from the lesson recording, which were made at
different times). Control codewords use neither: they come from reseeds with
station-derived keys (section 9).

A receiver may simply build them in. The rest of this section describes how
the reference learns them from the air, which is also the evidence that they
are right.

### 3.2 Learning the table seed: pilot alignment

The tone-shift levels 1 to 3 of the 500 Hz table carry 24 pilot symbols each
(8.2.4). For every one of the 65 536 seedable states the reference:

1. Draws the tables of rows 1 .. L (L = 1, 2 or 3) of the 500 Hz table, keeping
   only the hop pattern and pilot values of row L (the interleavers are drawn
   only to advance the stream).
2. Computes the tone bin each of the 24 pilots would occupy.
3. Lays them over the audio: for every candidate frame start, counts how many of
   the 24 pilot symbol positions hold a clear tone (peak more than 8 × the
   median power of that time slice) in that bin, within ±3 quarter-bins.

Pilot positions do not depend on the seed (5.4), so only instants where at
least 16 of the 24 pilot positions hold a clear tone are tried (at most 40 000
of them). The score of a state is its best count over those instants.

The right state lines up all or nearly all pilots; a wrong one lines up few.
On the sample recording: at level 2, **6 of 65 536 states reach 24 of 24**, and
no other passes 16. A level is used only when the best reaches 18 and at most
400 states tie.

**Ties.** Because interleavers are drawn by rejection (2.6), states a few
hundred draws apart can finish their interleavers on the same draw and share
the hop pattern and pilots that follow. They differ in the interleavers, so each
tied state is used to turbo-decode the frames found (with both bit orders), and
only the true state yields bits for which some whitening seed makes the
checksums pass (3.3). If several tied states decode every frame identically
(they differ only in tables of lower rows that the recording does not exercise),
the reference takes the one with the smallest seeding number. On the sample, 5
such states remained and `0xC04586` (seeding number 43) was chosen; the lesson
recording confirms it.

At least two frames of one level are needed to settle the seeds.

### 3.3 Learning the whitening seed: checksums and empty padding

With the table seed fixed, the frames are turbo-decoded to their K information
bits (still whitened). For each of the 65 536 seedable whitening states
`0x86 | (m << 8)`, the whitening sequence is generated (bit i = top bit of the
state after i+1 steps), XORed onto each decoded frame, and the frame's CRC
(7.2) is checked. States that pass on the most frames are kept.

**The linearity argument.** The CRC is affine over GF(2): if a whitening
sequence w makes a frame pass, then w ⊕ e also makes it pass whenever the
difference e is itself a "valid" pattern (its last 16 bits equal the linear CRC
of the rest, with zero initial value and no final XOR). Whether e is valid
depends only on e and the frame length, **not on the data**. So among 65 536
candidates about one wrong sequence passes every frame of a given length, on
average. Checksums alone cannot settle it.

**The padding test settles it.** A frame whose payload is shorter than its
field ends the payload with `0x14`, one marker byte, and zero bytes (7.3). For
each surviving candidate the reference counts the frames (with the control
byte's "full" bit clear) where, after removing the whitening, everything
between the marker byte and the end of the field (or the next-level byte) is
zero. Only the true whitening leaves the padding empty. The answer is accepted
when the best candidate has at least two tidy frames and strictly more than the
next.

---

## 4. Bandwidths and the level ladder

### 4.1 The three tables

VARA HF works in three bandwidths: **500 Hz**, **2300 Hz** and **2750 Hz**.
Each has a table of 17 rows. Rows 1 to `LADDER[bw]` are the data levels a
connection climbs and descends:

| Bandwidth | LADDER (highest ordinary data level) | Special rows |
|---|---|---|
| 500 Hz | 13 | 14, 15, 16, 17 |
| 2300 Hz | 16 | 17 |
| 2750 Hz | 17 | none |

All 17 rows of each table are listed because a level's tables are drawn after
those of every earlier row (5.1): a receiver must know every row's sizes to
draw the tables of a later one.

### 4.2 Row parameters

Three kinds of row (the reference's tuple layouts):

* **fsk** (tone-shift): symbols S, samples per symbol at 3 kHz (sps), first
  bin, last bin, tone step, bits per symbol, rate index.
* **psk**: symbols S, carriers, markers per carrier, bits per symbol, rate
  index, carrier frequencies, pulse span.
* **ofdm**: symbols S, carriers, markers per carrier, bits per symbol, rate
  index, QAM pilots (yes/no), coded bits, first FFT bin.

S is the table's symbol count. The reference models **S − 1** symbols per
frame (S − 1 tone-shift symbols, S − 1 PSK symbols per carrier, S − 1 OFDM
rows). The meaning of the remaining symbol is not established (unknown); it
may be a lead-in or the reference symbol of a differential scheme.

**Sizes.** N = coded bits on the air, K = information bits:

```
fsk:   N = (S − 1 − 24) × bps                (24 pilot symbols carry no data)
psk:   N = carriers × (S − 2 − markers) × bps
ofdm:  N = listed (= carriers × (S − 2 − markers) × bps for PSK cells;
             = data cells × bps for QAM, see 8.4.5)
K = floor((N − 12) / den) × num               (num/den = code rate, 6.3; 12 = tail bits)
Frame bytes = floor(K / 8)
```

**Durations** below are the span of the S − 1 modelled symbols: tone-shift
(S − 1) × sps / 3000 s; PSK (S − 1) × 32 / 3000 s; OFDM (S − 1) × 1152 / 48 000 s.
**Net rate** is (frame bytes − 3) × 8 / duration: payload bits of a full frame
over its air time, excluding control frames, turnarounds and repeats. It is an
upper bound on throughput, for comparison only.

Rate indices: 2 = 1/3, 3 = 1/2, 4 = 2/3, 6 = 4/5, 7 = 5/6 (6.3).

### 4.3 The 500 Hz table

| Row | Kind | S | Carriers / tones | Mod. | bps | Rate | N | K | Bytes | Span (s) | Net ≈ bit/s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | fsk | 125 | sps 128, bins 54–74, step 2 | 8-FSK | 3 | 1/3 | 300 | 96 | 12 | 5.291 | 14 |
| 2 | fsk | 229 | sps 64, bins 27–37, step 1 | 8-FSK | 3 | 1/3 | 612 | 200 | 25 | 4.864 | 36 |
| 3 | fsk | 227 | sps 64, bins 27–37, step 1 | 8-FSK | 3 | 1/2 | 606 | 297 | 37 | 4.821 | 56 |
| 4 | psk | 394 | 2 (1350, 1650 Hz), 18 markers | BPSK | 1 | 1/2 | 748 | 368 | 46 | 4.192 | 82 |
| 5 | psk | 395 | 2 (1350, 1650 Hz), 18 markers | QPSK | 2 | 1/2 | 1500 | 744 | 93 | 4.203 | 171 |
| 6 | psk | 376 | 3 (1320, 1500, 1680 Hz), 12 markers | QPSK | 2 | 1/2 | 2172 | 1080 | 135 | 4.000 | 264 |
| 7 | ofdm | 150 | 11 (bins 27–37), 4 markers | QPSK | 2 | 1/2 | 3168 | 1578 | 197 | 3.576 | 434 |
| 8 | ofdm | 150 | 11, 4 markers | QPSK | 2 | 2/3 | 3168 | 2104 | 263 | 3.576 | 582 |
| 9 | ofdm | 150 | 11, 4 markers | QPSK | 2 | 4/5 | 3168 | 2524 | 315 | 3.576 | 698 |
| 10 | ofdm | 150 | 11, 4 markers | 8PSK | 3 | 2/3 | 4752 | 3160 | 395 | 3.576 | 877 |
| 11 | ofdm | 150 | 11, 4 markers | 8PSK | 3 | 4/5 | 4752 | 3792 | 474 | 3.576 | 1054 |
| 12 | ofdm | 155 | 11, 4 markers, pilots | 16QAM | 4 | 5/6 | 5720 | 4755 | 594 | 3.696 | 1279 |
| 13 | ofdm | 155 | 11, 4 markers, pilots | 32QAM | 5 | 4/5 | 7150 | 5708 | 713 | 3.696 | 1537 |
| 14 | psk | 451 | 2 (1350, 1650 Hz), 18 markers | QPSK | 2 | 1/2 | 1724 | 856 | 107 | 4.800 | 173 |
| 15 | fsk | 93 | sps 128, bins 54–74, step 2 | 8-FSK | 3 | 1/3 | 204 | 64 | 8 | 3.925 | (callsign) |
| 16 | ofdm | 51 | 11, 4 markers, pilots | 32QAM | 5 | 4/5 | 2145 | 1704 | 213 | 1.200 | 1400 |
| 17 | ofdm | 51 | 11, 4 markers, pilots | 32QAM | 5 | 4/5 | 2145 | 1704 | 213 | 1.200 | 1400 |

All 500 Hz signals occupy 1265.6–1734.4 Hz (tone-shift and OFDM) or the PSK
carriers listed. PSK pulse span: rows 4, 5, 14: 0.5; row 6: 2 (8.3.2).

### 4.4 The 2300 Hz table

| Row | Kind | S | Carriers / tones | Mod. | bps | Rate | N | K | Bytes | Span (s) | Net ≈ bit/s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | fsk | 125 | sps 128, bins 33–96, step 2 | 8-FSK | 3 | 1/3 | 300 | 96 | 12 | 5.291 | 14 |
| 2 | fsk | 229 | sps 64, bins 17–48, step 2 | 8-FSK | 3 | 1/3 | 612 | 200 | 25 | 4.864 | 36 |
| 3 | fsk | 229 | sps 64, bins 17–48, step 2 | 16-FSK | 4 | 1/2 | 816 | 402 | 50 | 4.864 | 77 |
| 4 | fsk | 396 | sps 32, bins 9–24, step 1 | 16-FSK | 4 | 1/2 | 1484 | 736 | 92 | 4.213 | 169 |
| 5 | psk | 376 | 3 (900, 1500, 2100), 12 markers | QPSK | 2 | 1/2 | 2172 | 1080 | 135 | 4.000 | 264 |
| 6 | psk | 365 | 4 (750, 1250, 1750, 2250), 9 markers | QPSK | 2 | 1/2 | 2832 | 1410 | 176 | 3.883 | 356 |
| 7 | psk | 355 | 6 (700, 1020, 1340, 1660, 1980, 2300), 6 markers | QPSK | 2 | 1/2 | 4164 | 2076 | 259 | 3.776 | 542 |
| 8 | psk | 352 | 8 (702, 930, 1158, 1386, 1614, 1842, 2070, 2298), 5 markers | QPSK | 2 | 1/2 | 5520 | 2754 | 344 | 3.744 | 729 |
| 9 | psk | 349 | 10 (555 + 210·i, i = 0..9), 4 markers | QPSK | 2 | 1/2 | 6860 | 3424 | 428 | 3.712 | 916 |
| 10 | ofdm | 150 | 49 (bins 8–56), 1 marker | QPSK | 2 | 1/2 | 14406 | 7197 | 899 | 3.576 | 2004 |
| 11 | ofdm | 150 | 49, 1 marker | QPSK | 2 | 2/3 | 14406 | 9596 | 1199 | 3.576 | 2676 |
| 12 | ofdm | 150 | 49, 1 marker | QPSK | 2 | 4/5 | 14406 | 11512 | 1439 | 3.576 | 3213 |
| 13 | ofdm | 150 | 49, 1 marker | 8PSK | 3 | 2/3 | 21609 | 14398 | 1799 | 3.576 | 4018 |
| 14 | ofdm | 150 | 49, 1 marker | 8PSK | 3 | 4/5 | 21609 | 17276 | 2159 | 3.576 | 4823 |
| 15 | ofdm | 155 | 49, 1 marker, pilots | 16QAM | 4 | 5/6 | 26068 | 21710 | 2713 | 3.696 | 5866 |
| 16 | ofdm | 155 | 49, 1 marker, pilots | 32QAM | 5 | 4/5 | 32585 | 26056 | 3257 | 3.696 | 7043 |
| 17 | ofdm | 51 | 11 (bins 27–37), 4 markers, pilots | 32QAM | 5 | 4/5 | 2145 | 1704 | 213 | 1.200 | 1400 |

PSK pulse span: rows 5, 6: 0.5; rows 7, 8: 2; row 9: 1. Row 17 is identical to
500 Hz row 16.

### 4.5 The 2750 Hz table

| Row | Kind | S | Carriers / tones | Mod. | bps | Rate | N | K | Bytes | Span (s) | Net ≈ bit/s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | fsk | 125 | sps 128, bins 24–103, step 2 | 8-FSK | 3 | 1/3 | 300 | 96 | 12 | 5.291 | 14 |
| 2 | fsk | 229 | sps 64, bins 12–51, step 2 | 8-FSK | 3 | 1/3 | 612 | 200 | 25 | 4.864 | 36 |
| 3 | fsk | 229 | sps 64, bins 12–51, step 2 | 16-FSK | 4 | 1/2 | 816 | 402 | 50 | 4.864 | 77 |
| 4 | fsk | 396 | sps 32, bins 6–25, step 1 | 16-FSK | 4 | 1/2 | 1484 | 736 | 92 | 4.213 | 169 |
| 5 | psk | 376 | 3 (600, 1500, 2400), 12 markers | QPSK | 2 | 1/2 | 2172 | 1080 | 135 | 4.000 | 264 |
| 6 | psk | 365 | 4 (510, 1170, 1830, 2490), 9 markers | QPSK | 2 | 1/2 | 2832 | 1410 | 176 | 3.883 | 356 |
| 7 | psk | 355 | 6 (450 + 420·i, i = 0..5), 6 markers | QPSK | 2 | 1/2 | 4164 | 2076 | 259 | 3.776 | 542 |
| 8 | psk | 352 | 8 (380 + 320·i, i = 0..7), 5 markers | QPSK | 2 | 1/2 | 5520 | 2754 | 344 | 3.744 | 729 |
| 9 | psk | 349 | 10 (375 + 250·i, i = 0..9), 4 markers | QPSK | 2 | 1/2 | 6860 | 3424 | 428 | 3.712 | 916 |
| 10 | psk | 349 | 13 (240 + 210·i, i = 0..12), 3 markers | QPSK | 2 | 1/2 | 8944 | 4466 | 558 | 3.712 | 1196 |
| 11 | ofdm | 150 | 59 (bins 3–61), 1 marker | QPSK | 2 | 1/2 | 17346 | 8667 | 1083 | 3.576 | 2416 |
| 12 | ofdm | 150 | 59, 1 marker | QPSK | 2 | 2/3 | 17346 | 11556 | 1444 | 3.576 | 3224 |
| 13 | ofdm | 150 | 59, 1 marker | QPSK | 2 | 4/5 | 17346 | 13864 | 1733 | 3.576 | 3870 |
| 14 | ofdm | 150 | 59, 1 marker | 8PSK | 3 | 2/3 | 26019 | 17338 | 2167 | 3.576 | 4841 |
| 15 | ofdm | 150 | 59, 1 marker | 8PSK | 3 | 4/5 | 26019 | 20804 | 2600 | 3.576 | 5810 |
| 16 | ofdm | 155 | 59, 1 marker, pilots | 16QAM | 4 | 5/6 | 31388 | 26145 | 3268 | 3.696 | 7067 |
| 17 | ofdm | 155 | 59, 1 marker, pilots | 32QAM | 5 | 4/5 | 39235 | 31376 | 3922 | 3.696 | 8483 |

PSK pulse span: rows 5, 6: 0.5; rows 7, 8: 2; rows 9, 10: 1.

### 4.6 Tone and carrier frequencies

| Grid | Spacing | Symbol | Bins → audio |
|---|---|---|---|
| Tone-shift sps 128 | 23.4375 Hz | 42.667 ms (2048 samples @ 48 k) | 500: 54–74 → 1265.6–1734.4 Hz; 2300: 33–96 → 773.4–2250.0 Hz; 2750: 24–103 → 562.5–2414.1 Hz |
| Tone-shift sps 64 | 46.875 Hz | 21.333 ms (1024 samples) | 500: 27–37 → 1265.6–1734.4 Hz; 2300: 17–48 → 796.9–2250.0 Hz; 2750: 12–51 → 562.5–2390.6 Hz |
| Tone-shift sps 32 | 93.75 Hz | 10.667 ms (512 samples) | 2300: 9–24 → 843.75–2250.0 Hz; 2750: 6–25 → 562.5–2343.75 Hz |
| PSK | carriers as listed | 10.667 ms (32 samples @ 3 kHz; 93.75 Bd) | — |
| OFDM | 46.875 Hz | 24.0 ms (1024 + 128 samples) | 500 and 2300 row 17: 27–37 → 1265.6–1734.4 Hz; 2300: 8–56 → 375.0–2625.0 Hz; 2750: 3–61 → 140.6–2859.4 Hz |
| Control frames | 23.4375 Hz | 42.667 ms | bins 22–105 → 515.6–2460.9 Hz (section 9) |

1500 Hz is bin 64 at 23.4375 Hz, bin 32 at 46.875 Hz, bin 16 at 93.75 Hz.

### 4.7 Special rows

* **500 Hz row 15** is the **callsign frame** sent after a CQ (10.1): tone-shift
  like row 1 but 93 symbols, K = 64 bits = 8 bytes (6 bytes + checksum, no
  control byte). (observed)
* **500 Hz row 14** (PSK, 451 symbols) and **rows 16 and 17** (short 32QAM
  OFDM, 1.2 s), and **2300 Hz row 17** (identical to 500 Hz row 16): not used
  by the reference decoder for anything specific; their role is unknown. They
  are listed (and decoded when present) because the table generation must walk
  through them.
* The levels used by **unconnected broadcasts** are 500 Hz levels 1, 2 and 4
  (10.3). CQ, broadcasts and the start of every connection use the slow
  tone-shift levels.

---

## 5. Per-level tables drawn from the table seed

### 5.1 Order of drawing

For each bandwidth separately, the generator is set to the table seed state
(`0xC04586`, **not** reseeded, just set) and rows 1, 2, 3, … are drawn in
order. For each row:

```
1. channel interleaver  = permutation(N)
2. turbo interleaver    = permutation(K)
3. tone-shift row:  hop pattern  (S − 1 draws)  then  24 pilot values (24 draws)
   PSK / OFDM row:  marker positions (carrier by carrier, with rejection)
```

To get the tables of row r, rows 1 .. r − 1 must be drawn first. Each bandwidth
starts again from the table seed.

State checkpoints (500 Hz, from `0xC04586`):

| After | Row 1 | Row 2 | Row 3 |
|---|---|---|---|
| channel interleaver | `0x77010B` | `0xFFECDC` | `0x4BE7BA` |
| turbo interleaver | `0xABC249` | `0x728658` | `0x5ECCFE` |
| hops and pilots (end of row) | `0x78B52D` | `0xE43454` | `0x6239A0` |

### 5.2 Channel interleaver

`channel` is a permutation of 0 .. N − 1. **On-air coded bit i is encoder output
bit `channel[i]`**:

```
transmit:  onair[i] = encoded[channel[i]]
receive:   encoded_llr[channel[i]] = received_llr[i]
```

"On-air order" is the order in which the physical layer carries the bits
(8.2.3, 8.3.3, 8.4.4).

### 5.3 Turbo interleaver

`turbo` is a permutation of 0 .. K − 1. The second constituent encoder's input
j is information bit `turbo[j]` (6.1).

### 5.4 Tone-shift hop pattern and pilots

```
bins    = last − first + 1
choices = bins div step + 1      if step > 1
        = bins                   if step = 1
for i in 0 .. S−2:
    hop[i] = first + (1 if step > 1 and i is even else 0) + step × draw(choices)

# pilot positions (do not use the generator)
inc = float32((S − 2) / 24) ; acc = float32(1.0)
for p in 0 .. 23:
    acc = float32(acc + inc)           # single-precision accumulation
    pilot_at[p] = int(acc) − 2

# pilot values
for p in 0 .. 23:
    pilot_value[p] = (2^bps div 8) × draw(8)       # 0..7 for 8-FSK, 0,2,..,14 for 16-FSK
```

The single-precision accumulation matters: for S = 229 the last pilot is at 225
(exact arithmetic would give 226), for S = 93 at 89 (not 90), for S = 396 at 392
(not 393).

Pilot positions (indices into the S − 1 modelled symbols):

| S | Rows | Pilot positions |
|---|---|---|
| 125 | row 1 of every bandwidth | 4 9 14 19 24 29 34 40 45 50 55 60 65 70 75 81 86 91 96 101 106 111 116 122 |
| 229 | 500 row 2; 2300/2750 rows 2, 3 | 8 17 27 36 46 55 65 74 84 93 103 112 121 131 140 150 159 169 178 188 197 207 216 225 |
| 227 | 500 row 3 | 8 17 27 36 45 55 64 74 83 92 102 111 120 130 139 149 158 167 177 186 195 205 214 224 |
| 396 | 2300/2750 row 4 | 15 31 48 64 81 97 113 130 146 163 179 196 212 228 245 261 278 294 310 327 343 360 376 392 |
| 93 | 500 row 15 | 2 6 10 14 17 21 25 29 33 36 40 44 48 52 55 59 63 67 71 74 78 82 86 89 |

Worked values with the table seed (500 Hz):

| Row | First 16 hops | Pilot values (all 24) |
|---|---|---|
| 1 | 65 62 59 58 65 60 75 68 63 72 69 68 67 72 63 74 | 0 4 4 4 0 5 5 2 6 6 6 1 2 2 5 3 7 5 5 3 1 4 1 3 |
| 2 | 27 37 28 30 28 37 29 34 33 27 34 34 35 31 34 35 | 6 0 0 3 3 7 6 7 2 3 6 6 5 5 4 1 3 5 0 1 2 5 4 7 |
| 15 | 59 62 55 54 59 72 61 72 67 54 55 64 57 54 73 60 | 6 4 6 0 4 1 7 1 3 7 1 6 1 1 2 1 5 1 6 2 5 2 7 5 |

First interleaver entries (500 Hz):

| Row | `channel[0..11]` | `turbo[0..11]` |
|---|---|---|
| 1 | 122 33 200 280 154 22 48 158 224 172 99 88 | 49 32 35 46 43 72 66 8 22 92 70 19 |
| 2 | 579 507 119 151 43 209 149 356 532 485 373 354 | 20 15 96 143 73 56 25 47 136 190 99 50 |
| 15 | 194 80 54 48 2 62 98 198 186 108 99 0 | 4 55 59 6 24 19 46 42 10 54 45 0 |

A hop may lie above the last bin (row 1 has hop 75 > 74): the tone formula
(8.2.2) wraps it.

### 5.5 PSK and OFDM marker positions

Markers are symbols at which a carrier repeats its previous cell instead of
carrying data (8.3.3, 8.4.4). For each carrier c = 0 .. carriers − 1, distinct
positions are drawn until there are `markers` of them (a repeated value is
discarded and drawn again):

```
PSK and OFDM with PSK cells:   v = 5 + draw(S − 8)
OFDM with QAM pilots:          v = 3 + ((first_bin + c) mod 2) + 8 × draw((S − 3) div 8)
```

Positions are kept in drawing order (the order matters only for keeping the
stream in step). How v maps to a symbol:

* PSK: v is frame symbol v (`MARKER_SHIFT = 0`, found by test).
* OFDM: v is frame row v − 2 (`OFDM_MARKER_SHIFT = 2`, found by test: sync is
  exact only then).

The QAM rule places every marker one symbol after a pilot of the same carrier
(8.4.5).

Examples with the table seed: 500 Hz row 4 carrier 0: 24 226 331 177 227 323
334 154 48 158 336 184 335 200 302 107 42 38; row 7 carriers 0–2: (132 144 115
29), (127 94 75 47), (125 115 132 97); row 12 carriers 0–2: (84 108 116 148),
(51 83 115 147), (108 44 28 92); 2300 Hz row 10 carriers 0–4: 55, 57, 59, 126,
129.

---

## 6. Forward error correction

### 6.1 The turbo code

A parallel concatenation of two identical 8-state recursive systematic
convolutional (RSC) encoders. Both start in state 0.

**Constituent encoder.** Registers r0, r1, r2 (state number s = r0 + 2·r1 +
4·r2). For input bit u:

```
fb     = u ⊕ r0 ⊕ r1                (feedback)
parity = fb ⊕ r2 ⊕ r0
(r0, r1, r2) ← (r1, r2, fb)
```

Writing a_t for the feedback bit at time t (r2 = a_{t−1}, r1 = a_{t−2}, r0 = a_{t−3}):

```
a_t = u_t ⊕ a_{t−2} ⊕ a_{t−3}         feedback polynomial  1 + D² + D³   (octal 13)
p_t = a_t ⊕ a_{t−1} ⊕ a_{t−3}         feed-forward         1 + D  + D³   (octal 15)
```

This is the same constituent code as the 3GPP UMTS/LTE turbo code
(observation).

```
  u_t ──┬────────────────────────────────────────────────► s_t (systematic)
        │
        ▼
       (+)◄──────────────── r1 ⊕ r0 ◄─────────────┐
        │                                         │
        │ a_t                                     │
        ├────► [ r2 ] ────► [ r1 ] ────► [ r0 ]   │   shift: r0 ← r1, r1 ← r2, r2 ← a_t
        │         │            └──────┬─────┘     │
        │         │                   └───────────┘
        ▼         ▼
       (+)◄──── r2 ⊕ r0 ◄── (r0 from the last cell)
        │
        └──────────────────────────────────────────────► p_t = a_t ⊕ r2 ⊕ r0 (parity)
```

**Encoder 1** takes the information bits in order: u_t = info[t].
**Encoder 2** takes them interleaved: u_t = info[turbo[t]].

**Termination.** Each encoder is driven back to state 0 with 3 tail steps whose
input is u = r0 ⊕ r1 (which makes fb = 0). Each tail step yields a systematic
bit and a parity bit; encoder 2's tail systematic bits are sent too.

### 6.2 Output order and puncturing

For data steps t = 0 .. K − 1, with puncturing period p (6.3):

```
emit s1[t]                              (always)
emit p1[t]   if p = 1 or t mod p = 0
emit p2[t]   if p = 1 or t mod p = p div 2
```

then the 12 tail bits, step by step:

```
for j in 0, 1, 2:   emit s1[K+j], p1[K+j], s2[K+j], p2[K+j]
```

then zeros up to N (at most a few bits; e.g. 500 Hz row 12 has one). Finally
the channel interleaver (5.2) reorders all N bits.

```
 info K bits ──► ENC1 ──► s1, p1 ─┐
      │                            ├─► puncture & order ─► + tail (12) ─► + zero fill ─► channel interleaver ─► N on-air bits
      └─► turbo perm ─► ENC2 ─► p2 ┘     (s2 used only in the tail)
```

### 6.3 Code rates

| Rate index | Period p | Rate | Parity 1 sent at | Parity 2 sent at | Bits per data step |
|---|---|---|---|---|---|
| 2 | 1 | 1/3 | every t | every t | 3 |
| 3 | 2 | 1/2 | t even | t odd | 2 |
| 4 | 4 | 2/3 | t mod 4 = 0 | t mod 4 = 2 | 1.5 |
| 6 | 8 | 4/5 | t mod 8 = 0 | t mod 8 = 4 | 1.25 |
| 7 | 10 | 5/6 | t mod 10 = 0 | t mod 10 = 5 | 1.2 |

K = floor((N − 12) / den) × num, so the encoder output (before zero fill) never
exceeds N. Example: 500 Hz row 12, K = 4755 at rate 5/6: 4755 + 476 + 476 + 12
= 5719 bits, plus one zero = 5720 = N.

### 6.4 Information bits and frame bytes

Of the K information bits, the first 8 × floor(K/8) are the (whitened) frame
bytes, MSB first. The remaining K mod 8 bits (for example 1 bit at 500 Hz
row 3) carry nothing known: the reference ignores them on receive and
`make_lessons.py` sends them as 0 (not whitened). (unknown what VARA puts there)

### 6.5 Decoding, as the reference does it

Input: one LLR per on-air bit (positive = 1), de-interleaved into encoder order
with `llr[channel[i]] = received[i]`. Punctured positions get LLR 0. Arrays of
length K + 3 per constituent (data steps, then 3 tail steps):

* `sys` = s1 LLRs (data and tail), `par1` = p1 LLRs, `par2` = p2 LLRs;
* `sys2` = `sys[turbo]` for the data steps, followed by the received s2 tail LLRs.

**SISO**: max-log BCJR on the 8-state trellis, starting and ending in state 0.
Branch metric for input u and parity bit c:

```
γ = u × (L_sys + L_prior) + c × L_par
```

Forward α (α_0(0) = 0, others −∞), backward β (β_end(0) = 0), output per step
`L = max over u=1 branches (α + γ + β) − max over u=0 branches`.

**Iteration** (8 iterations, scaling 0.75):

```
ext = 0
repeat 8 times:
    L1   = SISO(sys,  par1, prior = [ext, 0,0,0])
    e12  = 0.75 × (L1[:K] − sys[:K] − ext)
    pr2  = e12[turbo]
    L2   = SISO(sys2, par2, prior = [pr2, 0,0,0])
    back = 0.75 × (L2[:K] − sys2[:K] − pr2)
    ext[turbo] = back                  (de-interleave)
    full[turbo] = L2[:K]
bits = full > 0
```

The frame is then de-whitened and its checksum tested (section 7). The
reference also re-encodes decoded bits to judge how well they explain the
received signal (7.5) and, for OFDM, can feed the decoder's beliefs back to the
demodulator (12.2).

---

## 7. Whitening, checksum and frame layout

### 7.1 Whitening

The frame's bits are XORed with a fixed sequence before encoding:

```
set generator to the whitening seed state 0x007286 (not reseeded)
white[i] = draw(2)  for i = 0, 1, 2, …        ( = top bit of the state after i+1 steps)
info[i]  = frame_bit[i] ⊕ white[i]           for i < 8 × frame bytes
```

The same sequence is used for every frame (it restarts at bit 0 for each
frame), at every level and bandwidth.

First 64 whitening bits:
`1110101011111110000110000010111001011110001101100000111110101111`

First 16 whitening bytes (MSB first): `ea fe 18 2e 5e 36 0f af 8b 95 59 d8 f4 00 5c 3d`

The PSK and OFDM phase tables (8.3.4, 8.4.3) are separate streams that also
start at `0x007286`.

### 7.2 Checksum

**CRC-16/GENIBUS**: polynomial `0x1021`, initial value `0xFFFF`, no reflection,
final XOR `0xFFFF`. (Equivalently `crc_hqx(data, 0xFFFF) ^ 0xFFFF`.) Check value
for ASCII `123456789`: **`0xD64E`**.

It covers every byte of the frame before it (field and control byte) and is
stored in the last two bytes, **big-endian**.

### 7.3 Data frame layout

A data frame is `frame bytes = floor(K/8)` bytes:

```
 ┌──────────────────────────── field: frame bytes − 3 ────────────────────────────┐┌─────────┐┌────────┐
 │ payload … │ 0x14 │ marker │ 0x00 0x00 … 0x00 │ [next level]                     ││ control ││ CRC-16 │
 └───────────────────────────────────────────────────────────────────────────────┘└─────────┘└────────┘
                                                                                    1 byte     2 bytes, big-endian
```

**Control byte** (the third byte from the end):

| Bit | Mask | Meaning |
|---|---|---|
| 0 | `0x01` | **Full**: the payload fills the field; there is no terminator and no padding. |
| 1 | `0x02` | **Next-level byte present**: the last byte of the field is a level number offered by the sender. |
| 5 | `0x20` | **Text-compressed** payload (10.7). |
| others | | unknown (observed 0 in the frames studied) |

**Payload extraction:**

```
field   = frame[0 : len − 3]
limit   = len(field) − (1 if control & 0x02 else 0)
payload = field[0 : limit]
if not (control & 0x01):
    end     = last index of 0x14 in payload
    payload = payload[0 : end]    (empty if there is no 0x14)
```

**Terminator and padding.** A payload shorter than the field is followed by
`0x14`, **one marker byte**, then zero bytes up to the end of the field (or up
to the next-level byte). The marker byte's meaning is unknown: in the three
sample frames it was `0x96`, `0x7F` and `0x00`; `make_lessons.py` writes
`0x80 | (counter & 0x0F)`. The terminator is found from the end (`rfind`),
because the payload itself may contain `0x14`.

**Other frame layouts.** The callsign frame after a CQ (500 Hz row 15) has no
control byte: 6 bytes, then the CRC of those 6 bytes (10.1).

### 7.4 Worked example: a beacon frame from bytes to tones

A chat-program beacon (10.4) for the fictional station N0CALL in FN31PR,
broadcast at 500 Hz level 2 (S = 229, N = 612, K = 200, 25 bytes):

1. **Record** (20 characters): `2` `0B` `FN31PR` `N0CALL␠` `␠␠␠␠`. Packed as
   7-bit characters (140 bits), then padded to a whole byte with the complement
   of the last bit (`1111`), behind a header byte `0x21` (raw broadcast, 7-bit
   text). Payload, 19 bytes:
   `21 64 c2 14 69 cc d8 d0 a5 39 84 38 33 26 20 40 81 02 0f`
2. **Field** (22 bytes) = payload + `14` (terminator) + `00` (marker) + `00`
   (padding). **Control** `00`. **CRC** over those 23 bytes = `0x3EA2`. Frame:
   `2164c21469ccd8d0a53984383326204081020f 14 00 00 00 3ea2`
3. **Whitened** (XOR with 7.1): `cb 9a da 3a 37 fa d7 7f 2e ac dd e0 c7 26 7c 7d
   6f fd 35 a1 a4 5c a2 aa d2` (200 bits = K, so no spare bits).
4. **Turbo encoder** (rate 1/3, p = 1): first information bits 1 1 0 0 1 0 1 1;
   encoder 1 parity 1 0 0 0 0 1 1 0; encoder 2 parity (on interleaved input)
   1 1 0 1 0 0 0 0. Encoder order starts `1 1 1 | 1 0 1 | 0 0 0 | 0 0 1 | …`.
   Tail (s1, p1, s2, p2) per step: (0,0,0,0), (0,0,0,1), (0,0,1,1).
5. **Channel interleaver**: the first 24 on-air bits are
   `111 110 110 110 110 101 000 110`.
6. **Tones** (8.2.2): symbol 0 carries bits 111 → label 7 → value 5; hop 27 →
   bin 27 + (27 + 5 − 27) mod 11 = **32** (1500 Hz). The first 12 symbols:

| Symbol | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Kind | data | data | data | data | data | data | data | data | **pilot** | data | data | data |
| Value | 5 | 4 | 4 | 4 | 4 | 6 | 0 | 4 | 6 | 4 | 5 | 4 |
| Bin (× 46.875 Hz) | 32 | 30 | 32 | 34 | 32 | 32 | 29 | 27 | 28 | 31 | 28 | 27 |

All 612 coded bits fill the 204 data symbols exactly; a clean encoding decodes
back to the same 200 bits.

**The real sample.** The reference sample (42.5 s on 40 m, three beacons) holds
three 500 Hz level-2 frames of exactly this shape: 25 bytes, control `0x00`,
19-byte payloads beginning `21 64 c2` / `21 64 c6` and ending `20 40 81 02 0f`,
then `14`, a marker byte, one `00`, `00`, and a valid checksum (for example
`…0f 14 00 00 00 cd 10`). Each was preceded by the same format-0 control frame
(9.9). Their pilots matched 24, 23 and 21 of 24.

### 7.5 Frames whose checksum "does not follow the usual rule"

Some stations send callsign frames (500 Hz row 15) whose checksum fails. The
reference accepts such a frame, marked unverified, only if re-encoding the
decoded bits reproduces **every** hard on-air bit (the frame was received
exactly as sent). (observed; the alternative checksum rule is unknown)

---

## 8. Physical layers

### 8.1 Overview of the receive chain

```
audio 48 kHz ─┬─► tone-shift: STFT power per eighth symbol ─► pilots ─► tone metrics ─┐
              ├─► PSK: per-carrier 3 kHz baseband ─► matched filter ─► diff. demod ──┤
              ├─► OFDM: 1024-pt FFT on 64-sample grid ─► phase table ─► demod ────────┤
              │                                                                       ▼
              │                     soft bits (on-air order) ─► de-interleave ─► turbo decode
              │                                                                       ▼
              │                                     de-whiten ─► CRC ─► frame layout ─► upper layers
              └─► control: 23.4375 Hz tone track ─► codeword search (2^24) ─► session books
```

### 8.2 Tone-shift (FSK) levels

#### 8.2.1 Timing and tones

* Symbol length: `16 × sps` samples at 48 kHz (sps = 128, 64 or 32 → 2048, 1024,
  512 samples; 42.667, 21.333, 10.667 ms).
* Tone spacing: `3000 / sps` Hz (23.4375, 46.875, 93.75 Hz), equal to the symbol
  rate (orthogonal tones).
* One tone per symbol, at frequency `bin × 3000 / sps`.
* S − 1 symbols per frame, of which 24 are pilots and S − 25 carry `bps` bits
  each.

#### 8.2.2 Tone of a symbol

```
nbins = last − first + 1
tone_bin(i, value) = first + (hop[i] + step × value − first) mod nbins
```

where `value` is 0 .. 2^bps − 1 (the pilot value for a pilot symbol, the Gray
value for a data symbol). With step 2 the possible tones of a symbol are every
other bin; with step 1, consecutive bins. The hop changes every symbol.

#### 8.2.3 Gray mapping and bit order

The `bps` bits of a data symbol are read **MSB first** into a label b, and the
value sent is `GRAY[b]`:

```
GRAY = [0, 1, 3, 2, 7, 6, 4, 5, 15, 14, 12, 13, 8, 9, 11, 10]
```

GRAY[b] is the inverse of the binary-reflected Gray code: the value v sent for
bits b satisfies `b = v ⊕ (v >> 1)`, so neighbouring tones differ in one bit.
Data symbols take consecutive groups of on-air bits, skipping pilot symbols.
(The reference tries both bit orders when learning the seeds; MSB first is the
one that decodes the sample, checked.)

#### 8.2.4 Pilots

24 symbols at the positions of 5.4 carry `pilot_value[p]` instead of data, at
`tone_bin(pilot_at[p], pilot_value[p])`. They make the hop pattern recognizable
(3.2) and give frame timing and frequency offset.

#### 8.2.5 Receiving

The reference computes power on a grid of an eighth of a symbol in time and a
quarter of the tone spacing in frequency (an FFT of one symbol's length, zero
padded 4×). For each candidate start it searches a ±60 Hz offset, counting
pilots whose expected tone is the strongest of the symbol's 2^bps candidate
tones; starts with fewer than 14 of 24 are dropped. For a chosen start:

1. Energies of the 2^bps candidate tones of each symbol.
2. **Median floor removal**: the median of every frequency column over the frame
   is subtracted (a steady carrier sits in one bin all frame; the frame's tones
   hop).
3. Square root, normalise by the median.
4. Bit soft values (max-log): for each bit, the best energy among values whose
   bit is 1 minus the best among values whose bit is 0.

### 8.3 PSK levels

#### 8.3.1 Carriers and timing

Single-carrier-per-subband PSK with 2 to 13 carriers at the listed audio
frequencies. Each carrier is handled as a complex baseband at 3000 Hz (the
reference cuts the 3000 Hz around the carrier out of the recording's spectrum).
Symbol period: **32 samples at 3 kHz** (10.667 ms, 93.75 Bd). S − 1 symbols per
carrier.

Carrier timing offsets (samples at 3 kHz) (found by test, as used by the
reference):

| Carriers | Delay per carrier |
|---|---|
| 3 | 0, 11, 21 |
| other | 0 for even-numbered carriers, 16 (half a symbol) for odd-numbered |

#### 8.3.2 Pulse (matched filter)

| Span | Filter (at 3 kHz, n = tap offset) |
|---|---|
| 0.5 | Raised cosine, roll-off 1, period 16 samples: x = n/16, h = sin(πx)·cos(πx) / (πx·(1 − 4x²)), n = −16..16; h(0) = 1, h(±8) = 0.5. |
| 1, 2 | Root raised cosine, roll-off 1, symbol 32 samples: x = n/32, h = 4x·cos(2πx) / (πx·(1 − 16x²)), n = −32·span .. 32·span; h(0) = 4/π; h(±8) = (1/√2)·((1 + 2/π)·sin(π/4) + (1 − 2/π)·cos(π/4)). |

These are the receiver's filters; the transmit pulse is presumed to match
(inferred).

#### 8.3.3 Modulation: differential PSK with markers

Per carrier, symbols are differentially encoded and then multiplied by a
symbol-by-symbol phase from the phase table:

```
d[0]   = reference
d[m]   = d[m−1] × point(label)       for a data symbol m
d[m]   = d[m−1]                      for a marker symbol m (no data)
sent[m] = d[m] × conj(phasor[c][m])  (inferred from the receiver: y × phasor removes it)
```

Constellation points by label (bits MSB first):

| bps | Label → point |
|---|---|
| 1 (BPSK) | 0 → +1, 1 → −1 |
| 2 (QPSK) | 0 → 1, 1 → j, 2 → −j, 3 → −1 |
| 3 (8PSK) | 0 → 0°, 1 → 45°, 2 → 135°, 3 → 90°, 4 → −45°, 5 → −90°, 6 → 180°, 7 → −135° |

Both are Gray-coded around the circle.

Data cells per carrier: steps 1 .. S − 2 minus the markers. On-air bits are
taken **carrier by carrier**: all of carrier 0's data cells in time order, then
carrier 1's, and so on; within a cell, bits MSB first. Hence
N = carriers × (S − 2 − markers) × bps.

#### 8.3.4 PSK phase table

Drawn from the whitening seed state `0x007286` (set, not reseeded):

```
table[13][471]
for (lo, hi) in ((0, 411), (411, 471)):
    for c in 0..12:
        for m in lo..hi−1:
            table[c][m] = draw(129)          # 0..128
phasor[c][m] = exp(2πj × table[c][m] / 128)
```

First values, carrier 0, symbols 0–7: 78 83 81 38 79 22 91 52 (units of 2π/128).

#### 8.3.5 Sync and demodulation (reference)

At a marker the differential step is 1, so after removing the phase table
`y[v] × phasor[v] × conj(y[v−1] × phasor[v−1])` is real and positive. The
reference sums these products (each normalised to unit magnitude) over every
marker of every carrier for each candidate start; |sum| / count is the sync
quality (frames need ≥ 0.5), and the sum's angle is the tuning error per symbol
(offset Hz = angle / (2π × 32/3000)). Data: z = d[m]·conj(d[m−1])·conj(turn),
normalised; bit metrics are max-log over constellation points of Re(z·conj(point)).

### 8.4 OFDM levels

#### 8.4.1 Symbol structure

| Parameter | Value |
|---|---|
| FFT size | 1024 samples at 48 kHz |
| Cyclic prefix | 128 samples (last 128 samples of the symbol, in front) |
| Symbol | 1152 samples = 24.0 ms |
| Subcarrier spacing | 46.875 Hz |
| Carriers | consecutive bins `first .. first + carriers − 1` |
| 500 Hz (and 2300 row 17) | 11 carriers, bins 27–37 (1265.6–1734.4 Hz), 4 markers per carrier |
| 2300 Hz | 49 carriers, bins 8–56 (375–2625 Hz), 1 marker per carrier |
| 2750 Hz | 59 carriers, bins 3–61 (140.6–2859.4 Hz), 1 marker per carrier |
| Rows per frame | S − 1 (149 or 154; 50 for the 51-symbol rows) |

Transmitter (as `make_lessons.py` builds it for PSK cells, which the reference
decodes):

```
grid[r][c]  = cell[r][c] × conj(phasor[first + c][r])
spectrum    = zeros(513); spectrum[first .. first+carriers−1] = grid[r]
symbol      = irfft(spectrum, 1024)
out        += symbol[−128:] ++ symbol
```

#### 8.4.2 PSK cells (rows with no QAM pilots)

Differential along time on each subcarrier, exactly as 8.3.3 with OFDM rows in
place of PSK symbols: row 0 is the reference (cell 1), each later row is the
previous cell times the point of its label, and a **marker row repeats the
previous cell**. Constellations as 8.3.3 (QPSK, 8PSK). Data cells per carrier:
rows 1 .. S − 2 minus markers; bits carrier by carrier, MSB first.

#### 8.4.3 OFDM phase table

Drawn from the whitening seed state `0x007286` (set, not reseeded), 65 000
values `draw(129)`, laid out for 128 bins × 469 rows:

```
data = [draw(129) for 65000 values]
at = 0
for (lo, hi) in ((0, 409), (409, 469)):
    for b in 0..127:
        table[b][lo..hi−1] = data[at .. at + (hi−lo) − 1] ; at += hi − lo
phasor[b][r] = exp(2πj × table[b][r] / 128)
```

Only 60 032 of the 65 000 values are used. First values: bin 0 rows 0–7: 78 83
81 38 79 22 91 52; bin 27 rows 0–3: 89 21 37 124.

#### 8.4.4 Markers

Marker v of carrier c (5.5) is row r = v − 2 (found by test). For PSK cells it
carries no data (cell repeats). The reference syncs on markers as for PSK
(8.3.5), on a time grid of 64 samples (the prefix absorbs the rest), with
offset Hz = angle / (2π × 1152/48000).

#### 8.4.5 QAM rows: pilots, markers, constellations

Rows marked "pilots" (16QAM and 32QAM) use **absolute** (coherent) modulation
with scattered pilot cells:

* **Pilot cells** have the known value **1** (after removing the phase table).
  With s = row + 2: a cell is a pilot when `s mod 8 = 2` on an even bin or
  `s mod 8 = 3` on an odd bin.
* **Markers** (5.5 QAM rule): v = 3 + parity + 8·d, row v − 2, so on an even bin
  `s mod 8 = 3`, on an odd bin `s mod 8 = 4`: always the row just after that
  carrier's pilot. The reference syncs on them as repeats of the previous cell,
  so they evidently repeat the pilot (inferred). A pilot takes precedence over a
  marker if they ever coincide.
* **Data cells**: every other cell, **including row 0**. Bits carrier by
  carrier, rows in order, MSB first.

Cell counts (all match N exactly):

| Rows | Carriers | Pilot cells | Marker cells | Data cells | × bps |
|---|---|---|---|---|---|
| 154 | 11 | 220 | 44 | 1430 | 16QAM 5720, 32QAM 7150 |
| 154 | 49 | 980 | 49 | 6517 | 16QAM 26068, 32QAM 32585 |
| 154 | 59 | 1180 | 59 | 7847 | 16QAM 31388, 32QAM 39235 |
| 50 | 11 | 77 | 44 | 429 | 32QAM 2145 |

```
 OFDM QAM grid, 11 carriers (bins 27..37), first rows  (s = row + 2)
 row: 0  1  2  3  4  5  6  7  8  9 10 11 ...
 s:   2  3  4  5  6  7  8  9 10 11 12 13
 bin 27 (odd)  .  P  m? .  .  .  .  .  .  P  m? .     P pilot (s≡3), m? possible marker (s≡4)
 bin 28 (even) P  m? .  .  .  .  .  .  P  m? .  .     P pilot (s≡2), m? possible marker (s≡3)
```

**16QAM** (label v, 4 bits): I = A[v >> 2], Q = A[v & 3] with
A = [−0.7778175, −0.2592725, +0.7778175, +0.2592725]
(each axis Gray-coded: 00 → −3a, 01 → −a, 11 → +a, 10 → +3a, a = 0.2592725).

**32QAM** (label v, 5 bits; cross constellation, a = [0.2121320, 0.6363961,
1.0606602] = 0.15√2 × {1, 3, 5}):

| Labels | Points |
|---|---|
| 0–7 | (a0,a0) (a1,a0) (a1,a2) (a2,a0) (a0,a1) (a1,a1) (a0,a2) (a2,a1)  as I + jQ |
| 8–15 | conjugates of labels 0–7 (Q negated) |
| 16–23 | −conj of labels 0–7 (I negated) |
| 24–31 | negatives of labels 0–7 |

Receiving (reference): remove the common tuning rotation, read the channel at
the pilots, interpolate it linearly along each subcarrier (real and imaginary
parts separately), divide it out, and form bit metrics from squared distances
weighted by |h|² over a noise estimate.

---

## 9. Control frames

Control frames are short, tone-only frames that carry one of a few dozen
**codes** (acknowledgements, level changes, connect, break, …). They carry no
bytes: each code is a **codeword** of tones drawn from the generator, and which
codeword is sent depends on the session (station keys). A receiver recognizes a
control frame by its shape, finds the generator state behind it, and names it
by regenerating the session's codebook.

### 9.1 Formats

All formats use the 23.4375 Hz grid and 2048-sample (42.667 ms) symbols.

| Format | Codeword symbols | Tones per symbol | Duration |
|---|---|---|---|
| 0 | 31 | 1 | 1.323 s |
| 1 | 15 | 1 | 0.640 s |
| 2 | 7 | 2 | 0.299 s |

### 9.2 Tone families (tone sets)

| Family | Comb bases (count, first) | Bases (bins) | Tone range | Audio | Used by |
|---|---|---|---|---|---|
| 1 | 2, 50 | 50, 64 | 50–76, even bins only | 1171.9–1781.3 Hz | 500 Hz sessions (inferred) |
| 2 | 5, 29 | 29, 43, 57, 71, 85 | 29–98 | 679.7–2296.9 Hz | 2300 Hz sessions |
| 3 | 6, 22 | 22, 36, 50, 64, 78, 92 | 22–105 | 515.6–2460.9 Hz | 2750 Hz sessions |

### 9.3 Drawing a codeword

```
draw_codeword(rnd, format, family):
    (symbols, tones) = FORMATS[format] ; (count, first) = FAMILIES[family]
    for i in 0 .. symbols−1:
        bases = []
        while len(bases) < tones:                      # distinct bases (rejection)
            base = 14 × draw(count) + first
            if base not in bases: bases.append(base)
        odd = 1 if (i is even and family ≠ 1) else 0
        symbol[i] = [ base + odd + 2 × draw(7)  for base in bases ]
```

So each tone is a base plus 0, 2, …, 12 bins, and in families 2 and 3 the
even-numbered symbols are shifted up one bin (the reference notes that
"codeword index 0 is symbol 2", i.e. the codeword's first symbol is an
even-numbered one). Families 2 and 3 therefore alternate tone parity symbol by
symbol; family 1 tones are always even. For single-tone formats a symbol costs
exactly **2 draws**, a codeword `2 × symbols` draws (62 for format 0, 30 for
format 1). Format 2 costs at least 4 draws per symbol, more when a base is
rejected.

### 9.4 Recognizing a control frame (reference)

1. **Tone track**: the strongest tone of each eighth of a 2048-sample symbol on
   the quarter-bin grid, bins 20–108, kept where it stands clear (> 8 × the
   median); a tuning offset of up to ±8 quarter-bins is chosen where it makes a
   run of tones sit on whole bins.
2. **Shape**: 12 consecutive clear single tones with at least 7 changes, and
   either all even and within 50–76 (family 1), or strictly alternating parity
   within the family's range (families 2 and 3; the parity of the first tone
   tells which symbols are even-numbered). Anything overlapping a decoded data
   frame is skipped (tone-shift frames are also single tones on this grid).
3. **Generator state**: try all 2^24 states as the state before the 12-symbol
   window's first draw; accept a state that explains at least 11 of the 12
   symbols.
4. **Extent**: step back (2 draws per symbol) while earlier symbols are also
   explained; this finds the codeword's first symbol (possibly skipping one
   lead-in symbol). Then count how many of 31 symbols match: ≥ 27 → format 0,
   13–17 → format 1.

Two-tone (format 2) frames are not searched blindly; they are found by matching
the codewords of a session already solved (9.7).

### 9.5 Codes

Code numbers are part of the procedure (their order fixes the codebook streams).
Their names are the reference's interpretation, established by hearing sessions
(inferred):

| Code | Meaning (reference) | Family |
|---|---|---|
| 1 | ACK, stay at level | session |
| 2 | NACK (frame lost) | session |
| 3 | QRT (disconnect, Morse ID follows) | session |
| 4 | (unnamed) | session |
| 5 | ACK, up 2 levels | session |
| 6 | ACK, down 1 level | session |
| 7 | ACK, up 1 level | session |
| 8 | ACK, up 3 levels | session |
| 9 | ACK, up 4 levels | session |
| 10 | ACK of the second frame only | session |
| 11 | ACK of the first frame only | session |
| 12 | ACK request (bit 0) | session |
| 13 | ACK request (bit 1) | session |
| 14 | GO AHEAD (turn granted) | session |
| 15–18 | CONNECT REPLY 2300 Hz, first level 1–4 | 2 |
| 19 | NACK, transmission missed | session |
| 20 | (unnamed) | session |
| 21 | NO TRAFFIC | session |
| 22–25 | CONNECT REPLY 500 Hz, first level 1–4 | 1 |
| 26–30 | CONNECT REQUEST 2300 Hz (callsign 1–5 of the called station) | 2 |
| 31–35 | CONNECT REQUEST 500 Hz (callsign 1–5) | 1 |
| 36–40 | CONNECT REQUEST 2750 Hz (callsign 1–5) | 2 |
| 41, 42, 44 | CONNECT REPLY 2750 Hz, first level 1, 2, 4 | 3 |
| 43 | REJECT, or CONNECT REPLY 2750 Hz first level 3 (one codeword, two meanings) | 3 |
| 45 | (unnamed; drawn with the session family) | session |
| 46 | QRT without Morse ID | session |
| 47, 48 | (drawn from fixed broadcast seeds; inferred: KISS broadcast / CQ announcements) | session |
| 49 | BREAK | session (own key, 9.6) |
| 50 | IDLE | session (own key, 9.6) |
| 51–57 | START LEVEL 1–7 | session |
| 58 | (drawn from a fixed broadcast seed) | session |

"Session family" is the tone family of the session's bandwidth.

### 9.6 Keys and codebooks

**Station hash.** A callsign (upper case, as text) gives a 24-bit key:

```
station_hash(call) = ((CRC16(last 3 characters) >> 8) << 16) | CRC16(call)
```

with CRC16 as in 7.2. Example: CRC16("N0CALL") = `0x0986`, CRC16("ALL") =
`0xD817` → **`0xD80986`**.

**Session key (link seed).** The codebook of a session is keyed on the
**called station's** station hash (observed: solved session keys equal the hash
of the station called). BREAK and IDLE are keyed on the **caller's** hash
("connect seed").

**Side offsets.** Each side of a session has its own codebooks:

| Name | Caller | Answerer |
|---|---|---|
| SIDE | 50 | 278 |
| CONNECT_SIDE (BREAK / IDLE) | 850 | 1078 |

**The codebook of one side** (for each format f in 0, 1, 2; off = f + SIDE[side]):

```
rnd = reseed(key + 10 + off)
for code in 1 .. 58:
    if code in 26..30: rnd = reseed(key + off + 0)     # 2300 Hz connect request
    if code in 31..35: rnd = reseed(key + off + 7)     # 500 Hz connect request
    if code in 36..40: rnd = reseed(key + off + 8)     # 2750 Hz connect request
    if code == 41:     rnd = reseed(key + 300 + off)
    if code == 51:     rnd = reseed(key + 1500 + off)
    codeword[f][code] = draw_codeword(rnd, f, family(code))
```

* Codes 1–25 form one continuous stream (from key + 10 + off).
* Each connect-request code is drawn **straight after its own reseed**; all five
  codes of a group reseed to the same value, so only the first ("callsign 1")
  is meaningful under this key (the others belong to the called station's other
  callsigns, which have their own keys).
* Codes 41–50 continue one stream from key + 300 + off; codes 51–58 from
  key + 1500 + off. Codes 47, 48 and 58 are drawn in place (the stream advances
  over them) but the codewords actually sent for them come from fixed broadcast
  seeds (inferred from the reference).
* Codes 49 and 50 drawn in the stream are not used. BREAK and IDLE are drawn
  from `reseed(f + caller_hash + CONNECT_SIDE[side])`: first code 49, then 50,
  with the session family.

**Connect request** (format 0 as observed): `reseed(called_key + 50 + 0 + term)`
then one codeword, term = 0 (2300 Hz, family 2), 7 (500 Hz, family 1),
8 (2750 Hz, family 2).

**Caller/answerer ambiguity (228).** The answerer's offset exceeds the caller's
by 278 − 50 = **228**, so "the caller under key K" and "the answerer under key
K − 228" draw identical codewords for every code of the main streams. Heard
from one side only, the two cannot be told apart, except that a CONNECT REPLY
is sent only by the answerer: a solved session whose frames include a reply
(codes 15–18, 22–25, 41–44) is the answerer's, with key K − 228.

### 9.7 Solving a session from heard frames

1. For each single-tone frame, its state (and the states one symbol later and
   earlier, to allow a cut symbol) is stepped back by `2 × symbols × (code − c0)`
   draws for each code it could be (c0 = 1, 41 or 51 for the three streams);
   every x with `reseed(x)` equal to that state (at most 513 steps back) votes
   for key = x − constant − off. Connect requests vote directly.
2. A key must be supported by **two different codewords** (the same codeword
   heard twice is one piece of evidence).
3. Candidates are ranked by how many heard frames their codebooks (for families
   1–3, both sides, with BREAK/IDLE for every callsign heard) explain, then by
   how many two-tone frames of their codebooks are found in the audio (13 of 14
   tones).
4. A single-tone frame no session explains may still be a connect request: the
   keys it would imply are listed, and named if one is the hash of a callsign
   heard in the recording.
5. A frame still unexplained is named by what follows within 6 s: a callsign
   frame → CQ; a data frame → broadcast announcement for that level.

### 9.8 Test vectors (key `0xD80986` = N0CALL called; caller N1CALL, hash `0xD8A3D7`)

Tone bins (× 23.4375 Hz):

| Codeword | Tones |
|---|---|
| Caller, code 1 (ACK), format 1, family 1 = draw_codeword(reseed(0xD80986 + 10 + 1 + 50)) | 64 54 72 68 74 60 50 68 70 76 56 58 54 52 76 |
| Caller, code 1, format 0, family 1 | 60 58 66 72 52 64 68 70 72 62 72 70 54 60 74 60 62 62 64 64 62 64 64 66 54 50 72 52 50 54 66 |
| Caller, code 51 (START LEVEL 1), format 1, family 1 | 72 68 50 58 56 72 64 58 74 68 60 74 60 52 58 |
| Caller, code 14 (GO AHEAD), format 2, family 1 | (64,56) (66,54) (68,56) (68,62) (58,64) (50,76) (76,50) |
| Answerer, code 1, format 1, family 1 | 60 74 52 60 68 54 76 50 52 52 72 74 58 58 52 |
| Connect request 500 Hz, format 0 = reseed(0xD80986 + 50 + 0 + 7) | 56 54 70 50 52 62 60 50 60 64 54 66 72 52 60 60 56 58 68 68 60 50 70 60 56 66 54 64 70 60 52 |
| BREAK, caller side, format 1 = reseed(1 + 0xD8A3D7 + 850) | 70 76 62 64 76 74 62 74 62 74 66 56 68 72 76 |
| IDLE, caller side, format 1 (next codeword of the same stream) | 60 56 60 50 50 66 56 56 62 52 60 58 68 70 52 |
| Caller, code 1, format 1, family 2 | 86 61 94 75 96 39 44 61 92 97 50 37 48 45 84 |

### 9.9 The broadcast announcement in the sample

Before two of the sample's level-2 beacons (from different stations) the same
format-0, family-1 codeword was heard, drawn from generator state
**`0x343BD0`**:

```
70 72 76 72 72 72 62 56 54 60 58 56 58 50 72 64 66 60 68 62 68 56 58 68 64 52 72 50 70 72 62
```

It ended 16 ms and 75 ms before the data frame began. Being identical for
different stations, it is a fixed codeword (inferred: one of the "fixed
broadcast seed" codes). The reseed that produces `0x343BD0` is not
established: `reseed(x)` gives it only for large x (13 664 470 and 38 833 090),
with no evident structure.

---

## 10. Upper layers

### 10.1 The callsign frame after a CQ

500 Hz row 15 (tone-shift, 93 symbols, 3.925 s), 8 bytes: 6 bytes of packed
callsign, then CRC-16 of those 6 bytes (big-endian); no control byte. The 48
bits are eight 6-bit codes, MSB first:

| Codes 0–6 | Code 7 |
|---|---|
| 1–26 → `A`–`Z`, 27–36 → `0`–`9`, 0 → nothing (padding) | low 4 bits: SSID (0 = none); top 2 bits: bandwidth called on (1 = 500, 2 = 2300, 3 = 2750 Hz) |

Example: N0CALL, no SSID, 500 Hz → codes 14 27 3 1 12 12 0 16 → `39 b0 c1 30 c0
10`, CRC `0xBC6F`, frame `39b0c130c010bc6f`.

### 10.2 Connection header

The first data frame of a connection (observed) has: control bit 1 set
(next-level byte), not compressed, an 8-byte payload whose byte 6 is `0x00` and
byte 7 has its top bit set:

| Bytes | Content |
|---|---|
| 0–5 | Caller's callsign, packed as 10.1, except code 7's low **5** bits: 0 none, 16 `-T`, 17 `-R`, 18 `-X`, 19 `-L`, otherwise `-n` |
| 6 | `0x00` |
| 7 | Flags: bit 7 always 1; bit 0 registered; bits 1–2 compression (0 off, 1 text, 2 files); bits 4–5 "encryption setting" (meaning unknown); others unknown |
| last field byte | Level offered |

### 10.3 Unconnected broadcasts (KISS)

Broadcast blocks travel as payloads of 500 Hz level 1, 2 or 4 data frames,
announced by a control frame. A block's first byte is a header:

| Bit(s) | Meaning |
|---|---|
| 7 | More blocks follow (multi-block object) |
| 4–5 | Command: 0 = AX.25 with 6-character addresses, 1 = 7-character addresses, 2 = raw payload, 3 = same as the previous object |
| 3 | Digipeater list present |
| 0–2 | Digipeater count − 1 (commands 0, 1) |
| 0 | Command 2: body is 7-bit packed text (else raw bytes) |

**Multi-block objects.** First block: `[header with bit 7][check byte][data…]`,
where the check byte's high nibble is the top 4 bits of the CRC-16 (7.2) of the
whole object. Following blocks: `[flag byte][data…]`; the last block has bit 7
clear in its first byte, which becomes the object's header. Object =
last block's header + first block's data (from byte 2) + every later block's
data (from byte 1). Its check is `CRC16(object) >> 12 == nibble`. A control
frame between blocks starts a new object.

**Body bits** (commands 0 and 1), read MSB first:

1. One "repeated" flag per digipeater (`*` marks).
2. Destination address, source address (compact addresses, below).
3. Digipeaters: if the destination starts with `AP`, a 1-bit flag may say they
   are a region path: 3 bits region (1 WIDE, 2 PNW, 3 MW, 4 OR, 5 WA) giving
   `REGIONn-1` for n = 1..count; otherwise one compact address each.
4. Kind: 3 bits if the destination starts with `AP`, else 1 bit.
   0 or 7: 7-bit text (trailing padding run removed); 1: 8-bit text; 2: APRS
   position `!`; 3: position with timestamp `@DDHHMMh`; 4: APRS message; 5:
   invalid; 6: third-party (`}` src `>` dst `,TCPIP,` via `*:` then a 2-bit
   sub-kind: 3 → plain, else kind 2 + sub-kind).

**Compact address**: a 6-bit index into
`␠ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!:#$%&'()*+,-./;`

| First code | Address |
|---|---|
| `! : # $ %` | WIDE, PNW, MW, OR, WA + digit (1 bit, +1) + suffix (1 bit; 2 bits read as b1·10 + b2 for WIDE), `-suffix` if non-zero |
| `&` / `'` | `ALL` / `CQ` |
| `(` `)` `*` | `APIN` + (4 bits + 20), `APWW` + (3 bits + 11), `APDR` + (5 bits + 16), two digits |
| `+ , - . /` | `APBPQ1`, `APJYC1`, `APOPYT`, `APU25N`, `APVARA` |
| `;` | `AP` + 6-bit characters (from the first 37: space, letters, digits) until a space or the width; no SSID |
| other | that character + further 6-bit characters until a space or the width (6 or 7), then a 4-bit SSID |

**APRS fields**: latitude 20 bits (6 decimal digits, `DDMM.mm`) + 1 bit (1 = N);
symbol table: 1 bit, then 3 bits indexing `/\IRVTDS` or 7 bits of a character;
longitude 21 bits (7 digits, `DDDMM.mm`) + 1 bit (1 = W) + 7-bit symbol code;
timestamp 20 bits (6 digits). Messages: `:` addressee (padded to 9) `:`. Text
after them is 7-bit with codes below 10 standing for words: 1 `/A=00` (followed,
in positions, by a 14-bit altitude, 4 digits), 2 `VARA`, 3 `PinPoint`, 4 `HF `,
5 `ack`, 6 `APRS`, 7 `ping{`, 8 `Digi`, 9 `Gate`.

### 10.4 Chat-program beacons and CQs

A chat program (the file extension `.VarAC_gzip` below suggests VarAC) sends
beacons and CQs as raw broadcasts (command 2) of a fixed 20-character 7-bit
record:

| Chars | Content |
|---|---|
| 0 | `1` = CQ, `2` = beacon |
| 1–2 | Tag: for a CQ, a slot; for a beacon, station flags (below) |
| 3–8 | Maidenhead locator (`[A-R]{2}[0-9]{2}` + 2 letters or spaces) |
| 9–15 | Callsign, space padded |
| 16–19 | Four more characters (unknown; often spaces) |

Beacon tag: second character `A`–`P` gives 4 bits: 1 EmComm, 2 e-mail gateway,
4 AI gateway, 8 BBS. First character `0`–`3` or `A`–`D` gives a rank (1 Master,
2 Elite, 3 Elite and EmComm Specialist); `A`–`D` and `Z` also mean "scanning
bands". (The meanings are the reference's reading of the program's behaviour.)

### 10.5 Connected traffic: transmissions and messages

**Reassembly.** A transmission is a run of connected data frames in the order
sent; their payloads (expanded if compressed) are concatenated. Frames carry no
sequence number. The reference's rules:

* A run ends at a connection header, a gap over 30 s, or the end.
* A frame is sent again only in a later turn, after the other station did not
  acknowledge it. So identical bytes right after, or after an ACK, are new data;
  after a NACK they are a repeat; after a pause in which neither was heard the
  frame is set aside as "maybe a repeat" for a file checksum to settle (10.6).

**Chat messages** are framed as `<length> <text>` (decimal length, a space,
then that many characters). Inside, tags of the form `<NAME>` or `<NAME:value>`
carry requests and information:

| Tag | Meaning |
|---|---|
| `&IT&` | is typing |
| `&L…&` | (removed; unknown) |
| `<Q>` | asks to move off the calling frequency |
| `<QSYR>` / `<QSYJ>`, `<QJO>` | accepted / declined the move |
| `<TL>` | has moved; talk now |
| `<QSYU>` / `<QSYD>` | asks to move up / down 750 Hz |
| `<QSYF>n</QSYF>` | asks to move to n Hz |
| `<SR>`, `<SNRR>` | asks for a signal report |
| `<R±nn>` | signal report in dB |
| `<VER>`, `<INFO>`, `<SQ>` | asks for software version, station info, services offered |
| `<INFOJ>` | declined to send info |
| `<IE>`, `<AE>`, `<AWAY>`, `<AWQ>`, `<DISC>` | idle / away and will disconnect, away, will disconnect |
| `<VW>` | has mail waiting |
| `<SFRD>`, `<SFAB>` | ready for the file, stopped the file transfer |
| `<BL:…>` | file list |
| `<S:…>`, `<FC:…>`, `<NAME:…>`, `<QTH:…>`, `<LOC:…>` | services, full callsign, name, location, locator |

### 10.6 Files

A file is announced in the data as `<SF:name.VarAC_gzip|size|MD5>`, then
`<length> <SFB>` and the gzipped file in base64 (the length counts the `<SFB>`
marker, so the body is length − 5 characters). **Completeness is known from the
MD5** (32 hex digits) of the decoded base64: only when it matches did every
byte arrive; then the gzip is unpacked. When repeats were uncertain (10.5), the
reference tries the readings with the doubtful frames put back until the MD5
matches.

### 10.7 Text compression

A payload with control bit `0x20` is compressed text:

```
bits = payload as a bit string, MSB first
strip the trailing run of equal bits (padding: complement of the last data bit)
book = 1 + value of the first 3 bits            (books 1..8)
then repeatedly: read the prefix code of the current book → (phrase, next book)
                  append the phrase (may be empty: a code that only changes book)
                  move to the next book (or stay)
```

Each book is a complete prefix code. The list is **not generated from a seed**;
it is fixed in the modem and must be learned. Its shape (as learned from the
lesson recording; the phrases themselves are not reproduced here):

| Book | Start bits | Entries | Code lengths | Notes |
|---|---|---|---|---|
| 1 | 000 | 21 | 3–8 | phrases up to 29 characters |
| 2 | 001 | 100 | 3–10 | phrases up to 39 characters |
| 3 | 010 | 256 | 8 | one byte each (literal bytes) |
| 4 | 011 | 16 | 2–5 | |
| 5 | 100 | 22 | 2–7 | |
| 6 | 101 | 39 | 4–6 | single characters |
| 7 | 110 | 14 | 2–6 | |
| 8 | 111 | 47 | 4–8 | |
| | | **515** | | each non-literal book has one code that only switches book |

**Learning it** (`learn_phrases.py`): from a recording in which every message
was sent twice, plain and then compressed (2300 Hz OFDM levels 10–14). The
plain frames since the last compressed one give the text a compressed frame
encodes. Rules:

1. A frame that is one piece of text repeated, whose bits are one pattern
   repeated the same number of times, gives an entry outright (staying in the
   same book). Each book is started this way.
2. Otherwise the frame is read with known entries until an unknown code is met;
   every cut (a code of 1–16 bits, a text of 0–48 characters, every next book)
   is tried, and the cut is right when the next 32 bits then read, with known
   entries, as exactly the text that follows. The shortest code that fits, with
   the shortest text, is taken, and must point to one book only.

Each new entry lets the frame be read further. From the 2-minute lesson
recording (25 data frames, 11 compressed, 6594 bytes of text) all 515 entries
are learned. `make_lessons.py` builds such a recording from a list and refuses
to write one the learner would not learn back exactly.

### 10.8 Morse identification and tuning tone

Both are a plain tone at **1500 Hz**:

* **Morse ID** at the end of a session (after QRT; not after "QRT without
  Morse ID"), about **20 words per minute** (dot ≈ 60 ms; the reference accepts
  45–80 ms), with the standard letters, digits and `/`.
* **Tuning tone**: an unkeyed tone of about **3 s** (the reference accepts
  2.5–3.6 s).

---

## 11. Session flow

The sequence below combines what the reference decodes and names. Durations of
frames are exact (sections 4 and 9); turnaround times, retry counts and the
exact order of some steps are not established (inferred).

### 11.1 CQ

```
station A:  [control frame: CQ announcement, format 0 (fixed codeword)]
            [callsign frame: 500 Hz row 15, 3.925 s: A's callsign + bandwidth]
```

The reference names an unexplained control frame "CQ" when a callsign frame
follows within 6 s.

### 11.2 Broadcast / beacon

```
station A:  [control frame: broadcast announcement, format 0, 1.323 s]
            ~16–75 ms
            [data frame: 500 Hz level 1, 2 or 4: KISS block(s)]
```

(observed in the sample: announcement then level-2 frame.)

### 11.3 Connected session

```
caller (C)                                   called station (A)
──────────                                   ──────────────────
CONNECT REQUEST (format 0, from A's key,
   bandwidth + "callsign k"), repeated
   until answered
                                             CONNECT REPLY (bandwidth, first level 1–4)
                                               — or REJECT
data: connection header (C's callsign,
   flags, offered level), slow tone-shift
   level
                                             ACK / level change (ACK up n / down 1)
                                             START LEVEL n
data frames (one or two per turn)  ─────►
   ACK request (bit 0 / bit 1) alternates
                                  ◄───────   ACK, stay | ACK up 1..4 | ACK down 1
                                             | ACK first/second frame only
                                             | NACK (frame lost) | NACK, transmission missed
   (unacknowledged frames are sent again
    in a later turn)
BREAK (from the other side, to take the turn) / GO AHEAD (turn granted)
IDLE / NO TRAFFIC when there is nothing to send
QRT  ───────────────────────────────────►    (QRT without Morse ID also exists)
Morse ID at 1500 Hz, ~20 wpm
```

* Control frames of the caller and the answerer come from different codebooks
  (9.6), so each frame says which side sent it.
* Data frames are 3.6–5.3 s long; control frames 0.3, 0.64 or 1.32 s.
* The level number in START LEVEL goes to 7 and ACKs move up to 4 levels at
  once; how the ladder beyond level 7 is reached is not established.

---

## 12. Receiver notes, open questions

### 12.1 Robustness techniques used by the reference

| Technique | Where | Why |
|---|---|---|
| Median floor removal | tone-shift (8.2.5) | A steady carrier or birdie sits in one bin all frame; the frame's tones hop. |
| Clear-tone tests (peak > 8 × median) | seed search, control tracks | Avoids counting noise. |
| ±60 Hz offset search in quarter-bins | tone-shift | Mistuning. |
| Marker-based coherent sync, unit-normalised | PSK, OFDM | A short burst lighting one or two markers must not look like a frame; the sum's angle gives the tuning error. |
| Pilot interpolation | QAM | Fading along each subcarrier. |
| Trellis demodulator + exchanges | OFDM PSK cells | When plain differential demodulation fails: the carrier phase is a quantised state (32 or 64 levels, wander probability 0.06, signal/noise over 9 × 3 blocks); up to 4 rounds of decoder beliefs (scaled 0.35) fed back. |
| **Partial frames** | all | The code spreads every packet over the whole frame, so a frame whose start or end is missing can still decode. The audio is padded with 5.5 s of silence on each side and such frames are marked "joined late" / "cut short". OFDM decodes are attempted with up to 4 (PSK) or 8 (QAM) bits missing. |
| Accepting clean frames with a bad checksum | callsign frames (7.5) | Re-encoding must reproduce every on-air bit. |
| Codeword matching allowing a cut symbol | control | A frame cut one symbol early or late still matches. |
| Live windowing | streams | The last 24 s are examined every 12 s; frames straddling two looks are caught by the next; control frames in the newest min(7 s, window/2) wait for the next look (their meaning depends on what follows); repeats are removed by kind and 0.5 s time buckets; until the seeds are known each look tries to learn them, then the backlog is decoded once. |
| Resampling | input | Any rate to 48 kHz (polyphase when the ratio is small, otherwise an integer step plus spline interpolation). |

### 12.2 What remains unknown or uncertain

* **The extra table symbol** (S vs S − 1 modelled), and any preamble or lead-in;
  the "codeword index 0 is symbol 2" offset of control frames.
* **Marker constants** `MARKER_SHIFT = 0` and `OFDM_MARKER_SHIFT = 2`, PSK
  carrier delays: found by test.
* **Transmit pulse shapes, amplitudes, guard times and turnaround timing.**
* The **marker byte** after the `0x14` terminator; **control-byte bits** other
  than 0, 1 and 5; the **spare K mod 8 information bits**.
* The **checksum rule** of callsign frames that fail CRC-16/GENIBUS.
* The purpose of **500 Hz rows 14, 16, 17** and **2300 Hz row 17**.
* **Codes 4, 20, 45, 47, 48, 58** and the fixed broadcast seeds (the reseed
  behind the announcement codeword `0x343BD0` is not known); code 43's two
  meanings; whether formats other than 0 are used for connect requests.
* **Code names** in general are interpretations of observed sessions.
* **Header flags** beyond those listed, including the "encryption setting".
* **Text compression**: the phrase list must be learned; it is not derived from
  the seeds.
* Whether the two seeds (table `0xC04586`, seeding number 43; whitening
  `0x007286`, seeding number 292) are the same in every VARA version: they are
  the same in all recordings studied.
* For 500 Hz table-seed candidates that differ only below the level heard, the
  choice of the smallest seeding number is a convention (rows not exercised
  cannot settle it); the lesson recording agrees with it.

### 12.3 Implementation checklist

1. Generator with exact single-precision rounding (2.2) and the test vectors of
   2.7.
2. Row tables (4.3–4.5) and the drawing order (5.1); check the checkpoints and
   first values of 5.4.
3. Whitening (7.1) and CRC (7.2); check the frame of 7.4.
4. Turbo encoder (for re-encoding checks) and max-log decoder (6.5).
5. Tone-shift receiver first: it needs nothing but the above and is what CQ,
   broadcasts and connection starts use.
6. PSK and OFDM receivers with the phase tables (8.3.4, 8.4.3).
7. Control frames: tone track, 2^24 search (fast enough with early exit on the
   first or second mismatched symbol), session books, the 228 rule.

---

## 13. Glossary and references

| Term | Meaning |
|---|---|
| Level | A row of a bandwidth's table: one modulation, code rate and frame size. |
| Ladder | Levels 1 .. LADDER[bw] a connection moves along. |
| S | The table's symbol count; S − 1 symbols are modelled. |
| N, K | Coded bits on air; information bits. |
| Rate index | The reference's code-rate label (2, 3, 4, 6, 7 → 1/3, 1/2, 2/3, 4/5, 5/6). |
| Table seed | Generator state `0xC04586` from which every level's tables are drawn. |
| Whitening seed | Generator state `0x007286`: whitening bits and phase tables. |
| Seeding number | An integer n whose `seeded(n)` gives a state. |
| Hop | Per-symbol base tone of a tone-shift frame. |
| Pilot | Tone-shift: a known value at a known symbol. QAM: a known cell (value 1). |
| Marker | A PSK/OFDM symbol (cell) that repeats the previous one; used for sync. |
| Phase table (phasors) | Per-carrier, per-symbol phase rotations removed before demodulation. |
| Control frame | A tone-only frame carrying one code; formats 0, 1, 2. |
| Tone family / tone set | The comb of bins a control codeword uses (1, 2, 3). |
| Session key, link seed | The called station's station hash, keying its session's codebooks. |
| Connect seed | The caller's station hash, keying BREAK and IDLE. |
| Station hash | 24-bit key from a callsign's CRC-16s (9.6). |
| KISS broadcast | Unconnected data sent as blocks in data frames (10.3). |
| Books | The eight prefix-code tables of text compression. |
| LLR | Log-likelihood ratio, positive = 1. |
| Max-log BCJR | The forward-backward algorithm with max in place of log-sum-exp. |

**References**

* vara-by-ear, a VARA HF decoder that learns the protocol from the signal:
  github.com/whatthebaud/vara-by-ear (MIT license). Files used:
  `vara_turbo_decode.py` (all constants and procedures), `learn_phrases.py`,
  `make_lessons.py`, `README.md`, and its reference output on `sample.flac`
  (42.5 s of three beacons received on 40 m).
* CRC-16/GENIBUS: the "Catalogue of parametrised CRC algorithms" (reveng).
* 3GPP TS 36.212 (LTE turbo code), for comparison with the constituent code of
  6.1.
* The Visual Basic `Rnd`/`Randomize` generator, for comparison with section 2.
* TUIRadio's receiver: `src/decoders/vara/`.
