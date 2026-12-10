# JS8 in TUIRadio

TUIRadio receives **JS8**, the keyboard-to-keyboard mode of
[JS8Call](https://github.com/js8call/js8call) (Jordan Sherer, KN4CRD; GPL-3.0). It is
receive only: TUIRadio does not transmit. Start it with `--decoder js8` or
*Decoder ▾ > JS8 (JS8Call messages)*, in USB on a JS8 dial (the side list's **JS8** tab:
1.842, 3.578, 7.078, 10.130, 14.078, 18.104, 21.078, 24.922, 28.078, 50.318, 144.178 MHz).

## 1. The screen

**p** switches between the JS8 screen and the radio's usual one. The JS8 screen keeps the
spectrum and waterfall as a strip at the top. Its layout follows JS8Call's main window:

| Panel | What it shows |
|---|---|
| **band activity** | one line per offset (Hz above the dial): speed letter (A Normal, B Fast, C Turbo, E Slow), age, SNR, and the text heard there. A new message clears the line; the line drops after 15 minutes. |
| **call activity** | the stations heard, newest first: callsign, age, SNR, grid, distance from your locator, offset |
| **messages** | complete messages, put together from their frames: UTC, speed, SNR, **from → to: text**. Messages to your call or groups are highlighted; a message whose last frame was not heard ends with **…**. |

Click a station (or move to it) to see only its conversation. **Enter** on it shows every
message again. The panel title gives the dial, the speeds listened to, the time to the
next decode and the number of stations.

**Drag band activity's bottom border** (the `═══` grip in its middle) up or down to share the
height between it and the panels under it. The place is kept for the next start.

The decoder panel under the screen prints a line per frame (`02:14:30 A -12 +0.3 1510  K1ABC: W2XYZ SNR?`)
and, under a message's last frame, the whole message (`⇒ K1ABC → W2XYZ: …`).

## 2. Settings > Decoder (while JS8 runs)

| Setting | Meaning |
|---|---|
| **Normal / Fast / Turbo / Slow** | the speeds listened to. All four are on by default. Each one costs a decode per period. |
| **Deep decoding** | a second pass after the decoded signals are subtracted (on by default) |
| **Band low / high** | the audio range searched (200–3000 Hz by default) |
| **My call** | your call: messages to it are highlighted |
| **My groups** | groups such as `@JS8NET @GHOSTNET`: messages to them are highlighted too |

The locator (*Setup: your location*) gives the distance and bearing of every station with a grid.

## 3. The modem (`src/decoders/Js8Modem.*`)

| Speed | Period | Start | Symbol | Tone spacing | Bandwidth | Threshold (TUIRadio, AWGN) |
|---|---|---|---|---|---|---|
| A Normal | 15 s | 0.5 s | 160 ms | 6.25 Hz | 50 Hz | about −19 dB |
| B Fast | 10 s | 0.2 s | 100 ms | 10 Hz | 80 Hz | about −16 dB |
| C Turbo | 6 s | 0.1 s | 50 ms | 20 Hz | 160 Hz | about −13 dB |
| E Slow | 30 s | 0.5 s | 320 ms | 3.125 Hz | 25 Hz | about −22 dB |

* **Signal:** 79 symbols of phase-continuous 8-FSK, with three 7×7 Costas arrays at symbols
  0, 36 and 72. Normal uses FT8's array; the other speeds use JS8Call's three modified arrays.
* **Payload:** 87 bits: 12 characters of 6 bits, 3 bits of frame type (first, last, data)
  and a CRC-12. It is LDPC (174,87) coded.
* **Sample rates:** the audio is filtered and resampled to 12800 S/s (Normal, Slow) and
  10240 S/s (Fast, Turbo). At those rates every symbol is a power-of-two number of samples
  for TUIRadio's radix-2 FFT.
* **Timing:** each speed is decoded just after its UTC period ends, on the corrected clock
  (as FT8).

**The decoder** (`js8::Engine`):

1. Candidates come from a spectrogram scored on the Costas tones.
2. Each candidate is mixed down and decimated to 32 samples a symbol.
3. Fine time and frequency are found on the sync tones.
4. Soft bits are taken in three variants (log-Bessel / log-sum-exp from the measured signal
   and noise, scaled amplitude, and a softer copy).
5. Belief propagation runs, then the CRC is checked.
6. Decoded signals are subtracted and a second pass runs.

There is no ordered-statistics decoding. With a 12-bit CRC it produced false frames on real
band noise, so it was removed.

## 4. Messages (`src/decoders/Js8Message.*`)

This is a port of JS8Call's `varicode.cpp` and its compression code:

* the frame types: heartbeat, compound, compound directed, directed, data (Huffman) and
  compressed data (JSC, with JS8Call's 262,144-word dictionary in `data/js8/`, built into the
  library);
* callsign, grid and command packing;
* the CRC-16 / CRC-32 checksums of buffered commands.

`unpackFrame` gives each frame as JS8Call shows it. `buildFrames` makes the frames of a text,
as JS8Call would send it; the tests use it to transmit.

A message's frames share a speed and an offset (within 10 Hz). Its first frame carries the
*first* flag and its last frame the *last* flag. Frames more than three periods apart start a
new message.

## 5. Tests

* `tests/test_js8.cpp`:
  * CRC, LDPC, the Costas layout and belief propagation;
  * two signals in every speed (frequency, time and SNR checked);
  * the threshold in every speed;
  * no decodes on noise;
  * the whole decoder at 48 kHz with timestamps: a CQ, a heartbeat, a three-frame directed
    message and a Turbo query heard at once, with the messages, stations, distance and band
    activity checked;
  * silence, NaN and odd rates;
  * 2000 random frames through the message assembly.
* `tests/test_js8_message.cpp`: known frames worked out from JS8Call's bit layouts,
  exhaustive round trips, the whole JSC dictionary, and fuzzing.

## 6. Limits

* Receive only.
* Ultra (JS8Call's 4 s speed) is not received.
* No auto-replies, inbox, relays or `@APRSIS` spotting: those need a transmitter.
