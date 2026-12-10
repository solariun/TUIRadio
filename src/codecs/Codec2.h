// ============================================================================
//  tuiradio-codecs - Codec 2 speech codec (part of TUIRadio,
//  https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
//  Ported to C++11 from codec2 by David Rowe VK5DGR and contributors
//  (LGPL-2.1, github.com/drowe67/codec2; see licenses/codec2).
// ----------------------------------------------------------------------------
//  File:   src/codecs/Codec2.h
//  Layer:  Library libtuiradio-codecs (public header)
//
//  What this file does
//  -------------------
//  codec::Codec2 - the low bit rate speech codec behind FreeDV digital
//  voice: 8 kHz 16-bit speech in, a few bytes per 20 or 40 ms frame out,
//  and back.  Modes 3200, 2400, 1600, 1400, 1300 (FreeDV 1600, 2400A/B) and
//  700C (FreeDV 700C/D/E, 800XA):
//
//      codec::Codec2 c2(codec::Codec2::Mode1300);
//      std::vector<unsigned char> bits(c2.bytesPerFrame());
//      std::vector<short> pcm(c2.samplesPerFrame());
//      c2.decode(bits.data(), pcm.data());        // one frame
//
//  Bits are packed MSB first: frame bit 0 is bit 7 of byte 0 (codec2's
//  layout; FreeDV packs its unpacked payload bits that way before calling
//  codec2_decode).  A frame whose bit count is not a multiple of 8 (1300:
//  52, 700C: 28) leaves the last byte's low bits unused.
//
//  Bit-exact with codec2
//  ---------------------
//  Built with the same compiler and libm, encode() gives codec2's bits and
//  decode() codec2's samples exactly (tests/test_codec2.cpp checks against
//  the original C).  A different libm can move a sample by a few LSB.
//
//  FreeDV's settings
//  -----------------
//  FreeDV (freedv_api.c, freedv_1600.c, freedv_700.c) creates the codec and
//  uses codec2's defaults, which are this class's: LPC post filter on with
//  bass boost, beta 0.2, gamma 0.5; Gray coding on for 1300; the 700C post
//  filter on and its equaliser off (freedv_set_eq() switches it, here
//  set700cEq()); plain decode (codec2_decode, no BER estimate).  FreeDV
//  1600 uses spareBitIndex() / rebuildSpareBit() for its text bit.  codec2's
//  codec2_set_softdec() has no effect on decoding in codec2 itself (it is
//  stored and never read), so it is not offered.
//
//  Damaged input
//  -------------
//  Any bit pattern decodes to finite audio clamped to +-32767 (codec2 also
//  scales down loud frames, "ear protection").  decodeBer() is codec2's
//  codec2_decode_ber(): for 1300, an estimated bit error rate above 0.15
//  mutes the frame softly (unvoiced, low energy, flattened spectrum); other
//  modes ignore the estimate.
//
//  How it fits in
//  --------------
//  The FreeDV decoders (src/decoders/FreeDv*) hand it each speech frame's
//  bits.  No threads, no global state, no allocation after construction
//  (a codec is about 11 kB plus its FFTs' tables); one object is one encoder and one decoder
//  sharing codec2's state, as codec2's own struct CODEC2 is - use two
//  objects to encode and decode independent streams.
//
//  Contributing
//  ------------
//  The arithmetic lives in Codec2.cpp, Codec2Dsp.cpp and Codec2Quant.cpp,
//  kept as codec2's; the codebooks in Codec2Codebooks.cpp are generated
//  (tools/codec2-cbgen.cpp, data/codec2/README.md).  Strict C++11, no
//  warnings with -Wall -Wextra -pedantic.
// ============================================================================
#ifndef TUIRADIO_CODECS_CODEC2_H
#define TUIRADIO_CODECS_CODEC2_H

#include <memory>

namespace codec {

class Codec2 {
public:
    enum Mode {
        Mode3200, // 64 bits / 20 ms
        Mode2400, // 48 bits / 20 ms
        Mode1600, // 64 bits / 40 ms
        Mode1400, // 56 bits / 40 ms
        Mode1300, // 52 bits / 40 ms (FreeDV 1600, 2400A, 2400B)
        Mode700C  // 28 bits / 40 ms (FreeDV 700C, 700D, 700E, 800XA)
    };

    static const int kSampleRate = 8000; // the speech rate, Hz, every mode

    explicit Codec2(Mode mode);
    ~Codec2();

    Mode mode() const;
    int bitsPerFrame() const;     // codec2_bits_per_frame
    int bytesPerFrame() const;    // (bits + 7) / 8: the size of encode()'s output / decode()'s input
    int samplesPerFrame() const;  // 160 (3200, 2400) or 320 (the others), 8 kHz

    // samplesPerFrame() samples in, bytesPerFrame() bytes out (unused low
    // bits of the last byte are 0).
    void encode(const short *speech, unsigned char *bits);

    // bytesPerFrame() bytes in, samplesPerFrame() samples out.  The float
    // version gives the same samples / 32768 (-1 .. 1).
    void decode(const unsigned char *bits, short *speech);
    void decode(const unsigned char *bits, float *speech);
    // codec2_decode_ber: as decode, with a bit error rate estimate (0..1);
    // only 1300 uses it (above 0.15 the frame is softly muted).
    void decodeBer(const unsigned char *bits, short *speech, float berEstimate);

    // Back to the state of a new codec (same mode and settings).
    void reset();

    // The frame's LPC energy, without decoding (codec2_get_energy); for the
    // joint Wo/energy modes (2400, 1400) it starts from an empty predictor
    // as codec2 does.
    float energy(const unsigned char *bits) const;

    // codec2_set_lpc_post_filter (not 700C): on, bass boost, beta and gamma
    // in 0..1 (values outside are clamped; codec2 asserts).
    void setLpcPostFilter(bool enable, bool bassBoost, float beta, float gamma);
    // codec2_set_natural_or_gray: 1300's fields Gray coded (default) or not.
    void setGray(bool gray);
    // codec2_700c_post_filter (default on) and codec2_700c_eq (default off;
    // switching it resets the variance sum).
    void set700cPostFilter(bool enable);
    void set700cEq(bool enable);
    // codec2_get_var: the 700C encoder's mean squared VQ error so far (dB^2).
    float var700c() const;

    // codec2_get_spare_bit_index: the frame bit (MSB-first numbering) FreeDV
    // 1600 can steal for data (1300: 2, 1400: 10, 1600: 15; -1 otherwise),
    // and codec2_rebuild_spare_bit, which puts a plausible voicing bit back
    // in an unpacked frame (one bit per byte, bitsPerFrame() bytes).
    // Returns 0, or -1 when the mode has no spare bit.
    int spareBitIndex() const;
    int rebuildSpareBit(unsigned char *unpackedBits) const;

private:
    Codec2(const Codec2 &);            // not copyable
    Codec2 &operator=(const Codec2 &); // not copyable

    struct State;
    std::unique_ptr<State> s_;
};

} // namespace codec

#endif // TUIRADIO_CODECS_CODEC2_H
