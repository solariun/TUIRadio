# libtuiradio-icom: ICOM transceivers in C++11, without libraries

This library has everything needed to receive with an ICOM radio:

* CI-V;
* the network remote client (RS-BA1 protocol: login, token, CI-V and receive audio over UDP);
* the USB serial port;
* sound capture;
* the profiles file.

It does not depend on the rest of TUIRadio. [docs/ICOM.md](../../docs/ICOM.md) describes the
protocol byte by byte.

| Header | What |
|---|---|
| `Civ.h` | `civFrame`, `CivParser`, `freqToBcd` / `bcdToFreq`, `meterToDbm`, `models()` |
| `IcomLan.h` | `IcomLan`: `start`, `waitStreaming`, `sendCiv`, `onCiv`, `onAudio`, `stop` |
| `Serial.h` | `Serial` (8N1, RTS/DTR low), `serialPorts()` |
| `AudioInput.h` | `AudioInput` (16-bit mono), `audioInputs()`, `guessRadioInput()` |
| `Profiles.h` | `Profile`, `Profiles` (INI file, mode 0600, atomic); `ProfileStore`: the file as an API (`list`, `get`, `add`, `update` / rename, `remove`), each change written at once |

```cpp
#include "icom/Civ.h"
#include "icom/IcomLan.h"

icom::IcomLan lan;
icom::IcomLan::Settings s;
s.host = "192.168.1.50";
s.user = "ham";
s.password = "...";
lan.onAudio = [](const short* pcm, size_t n, int rate) { /* receive audio */ };
lan.onCiv = [](const unsigned char* b, size_t n) { /* CI-V from the radio */ };
std::string error;
if (lan.start(s, error) && lan.waitStreaming(10000, error))
    lan.sendCiv(icom::civFrame(0xA4, icom::kController, icom::CmdSetFreq, icom::freqToBcd(14074000)));
```

The profiles file as an API (each call reads the file; each change writes it, 0600, atomically):

```cpp
#include "icom/Profiles.h"

icom::ProfileStore radios(path);              // e.g. ~/.config/tuiradio/icom.ini
std::string error;
icom::Profile p;
p.name = "IC-705"; p.host = "192.168.1.50"; p.user = "ham"; p.password = "...";
radios.add(p, error);                         // refused (error says why) if unusable or taken
p.host = "192.168.1.51";
radios.update("IC-705", p, error);            // edit (p.name may rename it)
std::vector<icom::Profile> all;
radios.list(all, error);
radios.remove("IC-705", error);
```

`make libs` builds `build/lib/libtuiradio-icom.a`. Link it with `-pthread`, and on macOS
also with `-framework AudioToolbox -framework CoreAudio -framework CoreFoundation`.
