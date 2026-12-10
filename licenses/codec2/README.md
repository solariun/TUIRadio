# Codec 2 in TUIRadio

TUIRadio's FreeDV receiver decodes speech with a C++11 port of **Codec 2**, the low bit rate
speech codec by David Rowe VK5DGR and contributors (`src/codecs/Codec2*`).

- **Project:** https://github.com/drowe67/codec2
- **Version:** commit `310777b1c6f1af0bc7c72f5b32f80f6fd9136962` (2026-03-17)
- **Licence:** GNU Lesser General Public License version 2.1 (`COPYING` here, codec2's own copy).
  Section 3 of the LGPL-2.1 lets the code be used under the GNU GPL instead, which is how it is
  used in TUIRadio, a GPL-3.0-or-later program. Each port file keeps codec2's notice.
- **KISS FFT** (Mark Borgerding, BSD-3-Clause), which codec2 contains, is ported with it; its
  notice is in `src/codecs/Codec2Dsp.cpp`.

## What was taken

The source of the modes 3200, 2400, 1600, 1400, 1300 and 700C (codec2.c, quantise.c, newamp1.c,
mbest.c, nlp.c, lpc.c, lsp.c, sine.c, phase.c, postfilter.c, interp.c, pack.c, codec2_fft.c,
kiss_fft.c, kiss_fftr.c), converted to C++11 by hand: global state (the random seed) moved into
the codec object, `malloc` into fixed arrays and members, the `<math.h>` calls through wrappers
with C's argument types so that the arithmetic rounds as codec2's C does. And codec2's codebook
data (`src/codebook/*.txt`), turned into `src/codecs/Codec2Codebooks.cpp` by
`tools/codec2-cbgen.cpp` as codec2's own `generate_codebook.c` does (`data/codec2/README.md`).

The test speech `tests/data/codec2_hts1a.raw` is codec2's `raw/hts1a.raw` (sha256
`95c1671d…`); `tests/data/codec2_reference.txt` and `codec2_ref_*.s16` were made from it by
codec2's own C code.
