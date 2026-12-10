# FreeDV in TUIRadio

TUIRadio receives [FreeDV](https://freedv.org) digital voice on HF. It is receive only. Start it
with `--decoder freedv` or *Decoder ▾ > FreeDV (digital voice: 1600, 700D, 700E)*. Tune in USB
to a FreeDV calling frequency: the side list's **FreeDV** tab lists 3.625, 3.643, 5.4035, 7.177,
14.236, 18.118, 21.313, 24.933 and 28.330 MHz. FreeDV is USB on every band.

## 1. What you hear and see

* **The sound:** the decoded speech replaces the radio's sound. When nothing is in sync there is
  silence; with *Squelch* off you hear the band instead.
* **The decoder panel:** a line when a signal locks (`[sync 700D · SNR 4 dB · +1 Hz]`), the
  sender's text (`text: PY2GUS`; FreeDV's text channel usually carries the callsign), and a line
  when the signal is lost, with how many frames were clean.
* **The status:** mode, SNR, frequency offset, frames received and the share that were clean.
* **DATA:** it goes on as the decoder starts, so no noise reduction or notch touches the signal.

## 2. Settings > Decoder

| Setting | Meaning |
|---|---|
| **FreeDV mode** | **Auto** (default) listens for 1600, 700D and 700E at once. Choose one to listen for only that mode. |
| **Squelch** | **On** (default): silence when not in sync, and for frames below the mode's SNR (1600: 2 dB, 700D: −2 dB, 700E: +1 dB) or received with errors. **Off**: the band when not in sync, and every frame played. |

## 3. How it works

| Mode | Modem | Codec 2 | Frames | Usable down to (AWGN, 3 kHz) |
|---|---|---|---|---|
| 1600 | FDMDV: 16 DQPSK carriers and a pilot, 50 baud, Golay on 12 bits | 1300 bit/s | 1 per 40 ms | about +4 dB |
| 700D | OFDM: 17 carriers, LDPC (224,112), interleaved | 700C | 4 per 160 ms | about −2 dB |
| 700E | OFDM: 21 carriers, shorter symbols for fading, LDPC (112,56) | 700C | 2 per 80 ms | about +1 dB |

1. The audio is resampled to the modems' 8 kHz and given to them 40 ms at a time.
2. **Auto:** all three receivers run until one gives **three clean frames in a row** (700D / 700E:
   the LDPC converged; 1600: Golay found nothing to correct). A receiver's own sync flag is not
   enough, because each one's acquisition also fires on the others' signals. Once locked, only
   that receiver runs, until it has been out of sync for 2 s.
3. Each Codec 2 frame becomes speech, as freedv_api plays it. A 700D / 700E frame that is still
   wrong after the LDPC, or received during trial sync, is silence; 1600 plays its frames as they
   come.
4. The speech is resampled to 48 kHz.

## 4. Code

| File | What |
|---|---|
| `src/codecs/Codec2.*` | Codec 2 (3200 … 1300, 700C). Byte-identical to codec2's C in every mode (tests/test_codec2.cpp). |
| `src/decoders/FreeDvModem.*`, `FreeDv{Fdmdv,Ofdm,Coding,Tables}.cpp` | The modems' receivers and transmitters. Frame-for-frame identical to codec2's C (tests/test_freedv_modem.cpp). |
| `src/decoders/FreeDv.*` | The decoder: mode choice, locking, squelch, speech, text. |

All of it is ported from [codec2](https://github.com/drowe67/codec2) (David Rowe VK5DGR and
contributors, LGPL-2.1) at commit `310777b1`.

## 5. Tests

`tests/test_freedv.cpp` runs real speech (codec2's hts1a) through Codec 2, the FreeDV modulator,
48 kHz, noise and a mistuned dial, then the decoder. In each mode:
* Auto locks on the right mode and reads the callsign.
* The speech's 20 ms energy envelope matches Codec 2's own decoding (correlation 0.98). The
  waveforms are not compared: Codec 2 rebuilds harmonic phases from its own history.
* The sound keeps time with the input.

It also checks a mode chosen by hand, noise only (silence, or the band with the squelch off),
and robustness.

## 6. Limits

* Receive only.
* **2020, 2020B and RADE** are not received: they need neural vocoders (LPCNet, RADE) that are
  not ported.
* **700C** (cohpsk) and the data modes are not received.
* Text is plain varicode: freedv-gui's "reliable text" (callsign error correction) is not ported.
