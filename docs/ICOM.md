# ICOM transceivers in TUIRadio

TUIRadio can use an ICOM transceiver as its receiver, over the radio's **network remote**
(LAN or Wi-Fi) or its **USB cable**. The radio does the demodulating. TUIRadio:

* shows the radio's own **band scope** (±500 kHz around the dial) as the spectrum and
  waterfall; a radio without a scope shows its sound's spectrum instead;
* plays the sound and feeds it to every audio decoder (FT8, FT4, WSPR, CW, RTTY, PSK, ...);
* tunes the radio and sets its mode by CI-V;
* follows the radio when its own dial or mode is turned;
* shows the radio's S-meter in the status bar.

TUIRadio transmits **only when you press TUNE** (the radio's antenna tuner, below). On the
network it asks only for receive audio (transmit is off in the stream request). On USB it holds the serial port's RTS and DTR low, because "USB SEND"
or "USB Keying" can be set to them.

## Setting a radio up

**Device ▾ > ICOM radios...** is the quick way in: it lists the saved radios (the one in use
ticked). Pick one for **Connect**, **Edit** (its fields in Settings), **Delete** (asked first)
or **Back**; **New radio...** opens empty fields. Every change is written to `icom.ini` at once.

*Settings > ICOM radios* holds the profiles:

| Field | Network | USB |
|---|---|---|
| Radio profile | the profile being edited, or *New radio...* | |
| Profile name | any name (it shows as `ICOM: <name>` in *Device*) | |
| Connection | Network (LAN / Wi-Fi) | USB cable |
| Model | **AUTO** (default): the radio says which | **AUTO**, or the model (its usual CI-V address is tried first) |
| Radio address | the radio's IP address or name | |
| Control port | 50001 (the radio's *Control Port (UDP)*) | |
| User, Password | the radio's *Network User* (the password is shown as dots) | |
| Audio rate | 8, 16, 24 or 48 kHz | |
| Serial port | | the radio's USB serial port (macOS `/dev/cu.*`, Linux `/dev/serial/by-id/*`) |
| Baud | | the radio's *CI-V USB Baud Rate* |
| Sound input | | *Automatic* picks the radio's "USB Audio CODEC" |
| CI-V address | **AUTO** (empty): the radio's own, found by asking; or two hex digits (94, A4, B6, ...) | |

* **Connect to it** saves the profile and switches to it.
* **Save profile** saves it without connecting.
* **Delete profile** removes it, after asking.

Saved radios also appear in *Settings > Source > Device* and the *Device* menu. Picking one
there connects to it.

**On the radio, network:** turn on *Network Control* and add a *Network User* (user name and
password) under *Menu > Set > Network*. The IC-705 has these settings under WLAN.

**On the radio, USB:** match *CI-V USB Baud Rate* to the profile. Set *CI-V USB Port* to
"Unlink from [REMOTE]" if CI-V also goes to the REMOTE jack. TUIRadio ignores its own frames
if the radio echoes them back. On Linux, the user needs the `dialout` group for the serial
port and `arecord` (alsa-utils) for the sound. On macOS, the terminal needs microphone
permission to capture the radio's sound.

The profiles are kept in `icom.ini` in TUIRadio's settings directory. The file has mode
**0600** (only you can read it) and is written atomically. It is not part of `--backup`,
because it holds passwords. The radio protocol itself carries the user name and password in
ICOM's fixed character substitution, which anyone on the network path can reverse. Use the
network remote only on a network you trust (or over a VPN).

## The band scope

A radio with a band scope (the IC-7300, IC-7300MK2, IC-705, IC-7610, IC-9700 …) sends its
scope over CI-V. Once the radio answers, TUIRadio turns it on and asks for it:

* `27 10 01`: the scope on;
* `27 14 00 00`: centred on the dial;
* `27 15 00` + `500000` (BCD): ±500 kHz, the widest;
* `27 11 01`: send its data to us.

Every sweep then comes as `27 00`. On USB a sweep comes in 11 pieces; over the network it comes
in one. The first piece holds the mode, the centre frequency (or lower edge), the half span
(or upper edge) and the out-of-range flag. The levels (0–160, the radio's screen height)
follow. The IC-7300 sends 475 points, about 2.1 kHz each at ±500 kHz.
The spectrum and waterfall show these levels as dB: 160 is -20, 0 is -100. They are the
radio's drawing (its scope's REF level and averaging apply), not a measurement.

**The REF level.** The radio draws everything under its scope's REF level as 0. At a low REF
(an IC-7300MK2 came at -9.5 dB) almost the whole sweep is 0: a flat line, with weak signals
flickering through as dashes in the waterfall. TUIRadio reads the REF (`27 19 00`) and raises
it 2.5 dB at a time while over a quarter of a sweep is 0. It lowers it while the top of the
scale clips (and little is 0); the limit is ±20 dB. The levels shown have the REF taken out
(about 2 levels a dB), so moving it doesn't move the signals. When TUIRadio disconnects, the
radio's own REF is put back. A radio just connected can ignore what it's sent and keep sweeping
as the last session left it, so the span and the REF are asked again until the sweeps and an
answer show them.

**Settings > Source > Scope span** sets its width: 5, 10, 20, 50, 100 or 200 kHz, 500 kHz or
1 MHz (the radio's ±2.5 … ±500 kHz, sent as `27 15 00`). For an ICOM radio this row replaces
*Sample rate*, since the sound's rate is fixed. The choice is kept for the next start. Narrow
spans show more detail: 475 points over 100 kHz is about 210 Hz each. TUIRadio's zoom works
inside the span. Click to tune as usual. When no sweep has come for
2 s (a radio without a scope answers `27` with NG), the spectrum goes back to the sound's
own (below), which is only as wide as the radio's filter. That narrow bump in the same
place on every band is the filter's shape, not a signal.

## How the sound becomes a spectrum

The sound comes as 16-bit mono samples at the audio rate. TUIRadio's `dsp::Hilbert` (a
129-tap Blackman-windowed FIR) turns it into an analytic signal:

* the real part is the sound, delayed by 64 samples;
* the imaginary part is its Hilbert transform.

This signal goes through the same path as a stick's IQ, centred on the dial. A tone at
1 kHz in the sound therefore appears at dial + 1 kHz, and its mirror below the dial is more
than 70 dB down (`test_dsp`). The receiver runs DSB at offset 0, so what you hear and what
the decoders get is the sound itself. The mode selector sets the radio's mode:

| TUIRadio | CI-V | Back |
|---|---|---|
| LSB | 00 | LSB |
| USB, DSB, RAW | 01 | USB |
| AM, SAM | 02 | AM |
| CW | 03 | CW (and CW-R) |
| NFM | 05 | FM |
| WFM | 06 | WFM |
| | 04, 08 | RTTY / RTTY-R show as USB |

For an ICOM source, *Hide DC spike*, IQ recording, the IQ history (replay, *Save IQ*) and
sharing on the network server are off. These features only make sense for IQ.

**AUTO.** With the model and CI-V address on AUTO (the default; `model = AUTO`, `civ = AUTO`
in `icom.ini`), TUIRadio finds the radio by itself:

* **Network:** the radio sends its name and CI-V address when it logs in ("IC-7300MK2", B6).
  That address is used whatever model the profile names, unless the profile sets a CI-V
  address of its own.
* **USB:** TUIRadio asks everyone (`19 00` to address `00`), then each known model's address
  in turn, until one answers; the address that answers names the model. A model chosen in the
  profile is tried first, and dropped if its usual address stays silent for 2 s (the radio set
  to another address, or another model).

## Antenna tuner (TUNE)

With an ICOM radio connected, the control bar shows **⚡ TUNE ATU**. Pressing it starts the
radio's antenna tuner (CI-V `1C 01 02`), exactly as the radio's own TUNE key: **the radio
transmits a low-power carrier for a few seconds** on the dial frequency. The button lights
up and reads **TUNING…** until the radio reports the tuner done (TUIRadio asks `1C 01` twice a
second); the status line then says "Antenna tuned". A radio without an ATU, or one that cannot
tune on that frequency, answers NG: the button reads **TUNE (refused)**. Tune on a clear
frequency, inside a band you may transmit on.

While it tunes TUIRadio reads the radio's SWR meter (`15 12`) four times a second and shows it
on the **SWR dial** at the top right of the header: a needle from 1.0 to 3+, yellow from 1.5,
red from 2.0, the value under it ("SWR 1.4"; "SWR -" before the first TUNE). The radio reads 0
when it is not transmitting, so a 0 never replaces a reading: the dial keeps the last TUNE's
SWR. The meter's scale is the radio's own: 0 = 1.0, 48 = 1.5, 80 = 2.0, 120 = 3.0
(`icom::meterToSwr`, straight lines between those points).

## CI-V

Frames look like `FE FE <to> <from> <cmd> [data] FD`. TUIRadio's controller address is `E0`.

| Command | Use |
|---|---|
| `03` / `00` | read the frequency / the radio's own announcement (5 bytes BCD, least significant pair first) |
| `05` | set the frequency |
| `04` / `01` | read the mode / the radio's announcement |
| `06` | set the mode (the radio keeps its filter) |
| `15 02` | S-meter, 0000-0255: S0 = 0, S9 = 120 (-73 dBm), S9+60 = 241 |
| `15 12` | SWR meter, 0000-0255: 0 = 1.0, 48 = 1.5, 80 = 2.0, 120 = 3.0 (0 when not transmitting) |
| `19 00` | read the radio's address (AUTO on USB: asked of `00`, then of each known model's address) |
| `1C 01 02` / `1C 01` | start the antenna tuner / read it (`02` tuning, `01` on, `00` off) |
| `27 10 01`, `27 11 01`, `27 14 00 00`, `27 15 00 …` | the band scope on, its data to us, centred, ±500 kHz |
| `27 00` | a scope sweep (or one piece of it) |
| `27 19 00` [+ dB, hundredths, sign] | read / set the scope's REF level (-20 … +20 dB) |
| `FB` / `FA` | OK / NG |

A radio with *CI-V Transceive* off (an IC-7300MK2 as it comes) sends nothing until asked; the
network client asks its frequency once a second until the first answer, so the connection
does not wait on the dial being turned.

TUIRadio reads the frequency and mode every second and the S-meter four times a second, so
it does not depend on CI-V Transceive being on. It ignores a frequency report that arrives
within 0.8 s of its own tuning, because such a reply may have crossed the new frequency on
the way.

## The network remote protocol

This is ICOM's RS-BA1 protocol, built into the IC-705, IC-7300MK2 (IC-7300MKII), IC-7610,
IC-9700, IC-R8600, IC-905 and IC-7851 (and the original IC-7300 through an RS-BA1 / wfserver
server). On the IC-7300MK2: *Menu > Set > Network > Network Control* ON, a Network User, Control
Port 50001; the radio holds a session for about a minute after a client leaves, so a quick
reconnect can be refused until then. The layouts follow
[wfview](https://wfview.org) (GPL-3.0) and [kappanhang](https://github.com/nonoo/kappanhang)
(MIT), rewritten here (`src/icom/IcomLan.cpp`). There are three UDP streams, each on its
own local port:

| Stream | Radio port | Carries |
|---|---|---|
| control | 50001 | login, token, capabilities, connection info, the stream request |
| CI-V | given by the radio (usually 50002) | CI-V frames |
| audio | given by the radio (usually 50003) | receive audio |

**Header** (every packet, little-endian):

| Offset | Field |
|---|---|
| `0x00` | length u32 (must equal the datagram's size) |
| `0x04` | type u16 |
| `0x06` | seq u16 |
| `0x08` | sender id u32 |
| `0x0C` | receiver id u32 |

A stream's id is the local IPv4 address's last two bytes followed by the stream's local
port.

**Control packets** (0x10 bytes) by type:

| Type | Meaning |
|---|---|
| `00` | idle (sent every 100 ms when nothing else went) |
| `01` | retransmit request (one seq, or a list of seqs after the header) |
| `03` | are you there |
| `04` | I am here |
| `05` | disconnect |
| `06` | are you ready / I am ready |

**Ping** (0x15 bytes, type `07`): a reply flag at `0x10` and a time at `0x11`. TUIRadio
pings every 500 ms and answers the radio's pings with its own time.

**Retransmission:** packets are kept by seq (the last 300) for the radio's retransmit
requests. Missing seqs on the control and CI-V streams are asked for again, up to 4 times.
The audio stream asks for nothing, since late sound is no use.

**The order of a connection:**

1. Control stream:
   * "are you there" until "I am here";
   * "are you ready" until "I am ready".
2. **Login** (0x80 bytes):
   * payload size BE32 at `0x10`;
   * request at `0x14`, type 0 at `0x15`;
   * inner seq BE16 at `0x16`;
   * token request (random) at `0x1A`;
   * user name at `0x40` and password at `0x50`, both encoded (below);
   * client name at `0x60`.
3. **Login reply** (0x60 bytes):
   * error at `0x30`, where `FEFFFFFF` means wrong user name or password;
   * otherwise the token at `0x1C`.

   TUIRadio confirms the token (0x40 bytes, magic `02`) and renews it every 60 s (magic `05`).
4. **Capabilities** (0x42 + n × 0x66 bytes). Each radio entry holds:
   * a GUID, or a MAC address when the u16 at `0x07` is `8010`;
   * its name at `0x10`;
   * its CI-V address at `0x52`.

   TUIRadio uses the first radio.
5. **Connection info** (0x90 bytes from the radio): busy at `0x60`, and the computer using it
   at `0x64`.
6. **Stream request** (0x90 bytes):
   * type `03` at `0x15`;
   * the MAC address (or GUID);
   * the radio's name at `0x40` and the encoded user name at `0x60`;
   * receive on (`0x70`), transmit off (`0x71`);
   * receive codec `04` (16-bit PCM, mono) at `0x72`;
   * receive rate BE32 at `0x74`;
   * TUIRadio's CI-V port BE32 at `0x7C` and audio port BE32 at `0x80`.
7. **Status** (0x50 bytes): the radio's CI-V port BE16 at `0x42` and audio port BE16 at `0x46`.

   An error of `FFFFFFFF` means the radio refused. A disconnect flag at `0x40` means it
   closed the connection.
8. CI-V and audio streams: "are you there" until "I am here", then "are you ready".

   On "I am ready", the CI-V stream is opened (0x16 bytes: `C0 01` at `0x10`, seq BE16 at
   `0x13`, `04` at `0x15`). It is opened again if no CI-V data arrives for 2 s.
9. **CI-V data:**
   * `C1` at `0x10`, length LE16 at `0x11`, seq BE16 at `0x13`, frames from `0x15`;
   * a packet is used only if length + 0x15 equals its size.
10. **Audio:** 16-bit PCM from `0x18`. Radios differ in byte order, so TUIRadio works it out
    from the first ten packets: in the right order, neighbouring samples are close.

**Closing:** TUIRadio closes the CI-V stream (`00` at `0x15`), gives the token back (magic
`01`), and sends "disconnect" on each stream.

**The user name and password encoding:** for character `i` (at most 16), `p = ascii + i`.
If `p > 126`, then `p = 32 + p mod 127`. The output is a fixed table entry for `p`, which
maps printable ASCII one-to-one onto printable ASCII. This is an obfuscation, not encryption.

TUIRadio gives up with a message in these cases:

* "the radio does not answer" after 10 s with no reply;
* "invalid user name or password";
* "the radio refused the connection";
* "the radio stopped answering" after 15 s of silence;
* "no sound from the radio for 5 s".

The receiver link then reconnects on its own, every 5 s.

## Code

| File | What |
|---|---|
| `src/icom/Civ.*` | CI-V frames, parser, BCD, the S-meter scale, the model table (addresses, ranges) |
| `src/icom/IcomLan.*` | the network remote client (one thread, three UDP sockets) |
| `src/icom/Serial.*` | the USB serial port (termios, RTS/DTR low), port list |
| `src/icom/AudioInput.*` | sound capture (macOS AudioQueue + CoreAudio device list, Linux `arecord`) |
| `src/icom/Profiles.*` | the profiles and `icom.ini` |
| `src/app/IcomSource.*` | the radio as TUIRadio's `Source` |
| `src/dsp/Hilbert.h` | the sound made analytic |
| `tests/IcomSim.h` | a simulated radio on loopback: login, token, capabilities, stream request, CI-V, audio tone |
| `tests/test_icom.cpp` | CI-V, encoding, the LAN client, profiles, the source and the whole `Radio` against the simulator |

The simulator tests the protocol as the client sends it and as wfview reads it, but it is
not a real radio. The IC-705 / IC-9700 / IC-7610 network remote and the USB path have not
been tried on the air yet.
