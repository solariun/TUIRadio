// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/audio/AudioFile.cpp
//  Layer:  Audio (reading recordings)
//
//  What this file does
//  -------------------
//  The WAV and FLAC readers of AudioFile.h.
//
//  FLAC (RFC 9639), as read here:
//    "fLaC", metadata blocks (STREAMINFO used, the rest skipped), then
//    frames: a header (sync 0x3FFE, block size, rate, channel layout,
//    sample size, coded frame number, CRC-8), one subframe per channel
//    (CONSTANT, VERBATIM, FIXED order 0-4, LPC order 1-32; wasted bits),
//    padding to a byte, CRC-16.  Residuals are Rice codes in 2^order
//    partitions with 4- or 5-bit parameters, or raw ("escaped") samples.
//    Stereo may be coded left/side, side/right or mid/side.
//
//  Contributing
//  ------------
//  BitReader never reads past the end: it sets `bad` and returns zeros,
//  and every caller checks it.  Predictor arithmetic is 64-bit.
// ============================================================================
#include "AudioFile.h"

#include <cstdint>
#include <cstdio>
#include <cstring>

namespace audio {

std::vector<float> Recording::channel(int c) const {
    std::vector<float> out;
    if (channels <= 0 || c < 0 || c >= channels) return out;
    out.reserve(samples.size() / static_cast<std::size_t>(channels));
    for (std::size_t i = static_cast<std::size_t>(c); i < samples.size(); i += static_cast<std::size_t>(channels)) out.push_back(samples[i]);
    return out;
}

namespace {

std::uint32_t le32(const unsigned char* p) {
    return p[0] | (static_cast<std::uint32_t>(p[1]) << 8) | (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}
std::uint16_t le16(const unsigned char* p) { return static_cast<std::uint16_t>(p[0] | (p[1] << 8)); }

// ---- bits, most significant first --------------------------------------
class BitReader {
public:
    BitReader(const unsigned char* data, std::size_t size, std::size_t bytePos)
        : data_(data), size_(size), pos_(bytePos * 8), bad(false) {}
    // n <= 32
    std::uint32_t bits(int n) {
        std::uint32_t v = 0;
        for (int i = 0; i < n; ++i) {
            if (pos_ >= size_ * 8) {
                bad = true;
                return 0;
            }
            v = (v << 1) | ((data_[pos_ >> 3] >> (7 - (pos_ & 7))) & 1u);
            ++pos_;
        }
        return v;
    }
    std::int32_t sbits(int n) {
        if (n == 0) return 0;
        const std::uint32_t v = bits(n);
        if (n == 32) return static_cast<std::int32_t>(v);
        return (v & (1u << (n - 1))) ? static_cast<std::int32_t>(v) - static_cast<std::int32_t>(1u << n) : static_cast<std::int32_t>(v);
    }
    // Zeros up to a one: their count.
    std::uint32_t unary() {
        std::uint32_t n = 0;
        while (!bad) {
            if (bits(1)) return n;
            if (++n > (1u << 26)) bad = true;  // (no real code is this long)
        }
        return n;
    }
    void align() { pos_ = (pos_ + 7) & ~static_cast<std::size_t>(7); }
    std::size_t bytePos() const { return pos_ >> 3; }
    bool atEnd() const { return pos_ >= size_ * 8; }

private:
    const unsigned char* data_;
    std::size_t size_, pos_;

public:
    bool bad;
};

std::uint8_t crc8(const unsigned char* p, std::size_t n) {
    std::uint8_t c = 0;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= p[i];
        for (int b = 0; b < 8; ++b) c = static_cast<std::uint8_t>((c & 0x80) ? (c << 1) ^ 0x07 : c << 1);
    }
    return c;
}

std::uint16_t crc16(const unsigned char* p, std::size_t n) {
    std::uint16_t c = 0;
    for (std::size_t i = 0; i < n; ++i) {
        c ^= static_cast<std::uint16_t>(p[i] << 8);
        for (int b = 0; b < 8; ++b) c = static_cast<std::uint16_t>((c & 0x8000) ? (c << 1) ^ 0x8005 : c << 1);
    }
    return c;
}

// The residual of one subframe after `order` warm-up samples.
bool residual(BitReader& br, int blockSize, int order, std::int64_t* out) {
    const std::uint32_t method = br.bits(2);
    if (method > 1) return false;
    const int paramBits = method == 0 ? 4 : 5, escape = method == 0 ? 15 : 31;
    const int partitionOrder = static_cast<int>(br.bits(4));
    const int partitions = 1 << partitionOrder;
    if ((blockSize >> partitionOrder) << partitionOrder != blockSize) return false;
    const int per = blockSize >> partitionOrder;
    if (per < order && partitionOrder > 0) return false;
    int at = order;
    for (int p = 0; p < partitions && !br.bad; ++p) {
        const int count = p == 0 ? per - order : per;
        if (count < 0) return false;
        const int param = static_cast<int>(br.bits(paramBits));
        if (param == escape) {
            const int raw = static_cast<int>(br.bits(5));
            for (int i = 0; i < count; ++i) out[at++] = br.sbits(raw);
        } else {
            for (int i = 0; i < count; ++i) {
                const std::uint64_t q = br.unary();
                const std::uint64_t u = (q << param) | br.bits(param);
                out[at++] = (u & 1) ? -static_cast<std::int64_t>(u >> 1) - 1 : static_cast<std::int64_t>(u >> 1);
            }
        }
    }
    return !br.bad && at == blockSize;
}

bool subframe(BitReader& br, int blockSize, int bps, std::int64_t* out) {
    if (br.bits(1) != 0) return false;  // padding bit
    const std::uint32_t type = br.bits(6);
    int wasted = 0;
    if (br.bits(1)) wasted = static_cast<int>(br.unary()) + 1;
    if (wasted >= bps) return false;
    const int bits = bps - wasted;
    if (type == 0) {  // CONSTANT
        const std::int64_t v = br.sbits(bits);
        for (int i = 0; i < blockSize; ++i) out[i] = v;
    } else if (type == 1) {  // VERBATIM
        for (int i = 0; i < blockSize; ++i) out[i] = br.sbits(bits);
    } else if (type >= 8 && type <= 12) {  // FIXED, order 0-4
        const int order = static_cast<int>(type - 8);
        if (order > blockSize) return false;
        for (int i = 0; i < order; ++i) out[i] = br.sbits(bits);
        if (!residual(br, blockSize, order, out)) return false;
        for (int i = order; i < blockSize; ++i) {
            std::int64_t p = 0;
            switch (order) {
                case 1: p = out[i - 1]; break;
                case 2: p = 2 * out[i - 1] - out[i - 2]; break;
                case 3: p = 3 * out[i - 1] - 3 * out[i - 2] + out[i - 3]; break;
                case 4: p = 4 * out[i - 1] - 6 * out[i - 2] + 4 * out[i - 3] - out[i - 4]; break;
                default: break;
            }
            out[i] += p;
        }
    } else if (type >= 32) {  // LPC, order 1-32
        const int order = static_cast<int>(type - 31);
        if (order > blockSize) return false;
        for (int i = 0; i < order; ++i) out[i] = br.sbits(bits);
        const int precision = static_cast<int>(br.bits(4)) + 1;
        if (precision == 16) return false;  // (1111 is invalid)
        const int shift = br.sbits(5);
        if (shift < 0) return false;
        std::int64_t coef[32];
        for (int i = 0; i < order; ++i) coef[i] = br.sbits(precision);
        if (!residual(br, blockSize, order, out)) return false;
        for (int i = order; i < blockSize; ++i) {
            std::int64_t sum = 0;
            for (int j = 0; j < order; ++j) sum += coef[j] * out[i - 1 - j];
            out[i] += sum >> shift;
        }
    } else {
        return false;  // reserved
    }
    if (wasted)
        for (int i = 0; i < blockSize; ++i) out[i] = static_cast<std::int64_t>(static_cast<std::uint64_t>(out[i]) << wasted);
    return !br.bad;
}

}  // namespace

// ------------------------------------------------------------------- FLAC --

bool readFlac(const std::vector<unsigned char>& b, Recording& out, std::string& error) {
    if (b.size() < 8 || std::memcmp(&b[0], "fLaC", 4) != 0) {
        error = "not a FLAC file";
        return false;
    }
    std::size_t pos = 4;
    int rate = 0, channels = 0, bps = 0;
    bool last = false, haveInfo = false;
    while (!last) {
        if (pos + 4 > b.size()) {
            error = "FLAC: metadata cut short";
            return false;
        }
        last = (b[pos] & 0x80) != 0;
        const int type = b[pos] & 0x7F;
        const std::size_t len = (static_cast<std::size_t>(b[pos + 1]) << 16) | (static_cast<std::size_t>(b[pos + 2]) << 8) | b[pos + 3];
        pos += 4;
        if (pos + len > b.size()) {
            error = "FLAC: metadata block cut short";
            return false;
        }
        if (type == 0 && len >= 18) {
            BitReader br(&b[0], b.size(), pos);
            br.bits(16);  // min block size
            br.bits(16);  // max block size
            br.bits(24);
            br.bits(24);
            rate = static_cast<int>(br.bits(20));
            channels = static_cast<int>(br.bits(3)) + 1;
            bps = static_cast<int>(br.bits(5)) + 1;
            haveInfo = true;
        }
        pos += len;
    }
    if (!haveInfo) {
        error = "FLAC: no STREAMINFO";
        return false;
    }
    out = Recording();
    out.rate = rate;
    out.channels = channels;
    std::vector<std::int64_t> chan[8];
    for (int c = 0; c < 8; ++c) chan[c].assign(65536, 0);
    while (pos + 2 <= b.size()) {
        // Frame header.
        if (b[pos] != 0xFF || (b[pos + 1] & 0xFE) != 0xF8) {
            ++pos;  // (lost sync: look for the next frame)
            continue;
        }
        const std::size_t start = pos;
        BitReader br(&b[0], b.size(), pos);
        br.bits(14);
        br.bits(1);
        br.bits(1);  // blocking strategy
        const int bsCode = static_cast<int>(br.bits(4)), srCode = static_cast<int>(br.bits(4));
        const int chCode = static_cast<int>(br.bits(4)), ssCode = static_cast<int>(br.bits(3));
        br.bits(1);
        // The coded frame / sample number (UTF-8-like).
        std::uint32_t first = br.bits(8);
        int extra = 0;
        if (first & 0x80) {
            while (first & (0x80 >> (extra + 1))) ++extra;
            ++extra;
            if (extra > 6) {
                ++pos;
                continue;
            }
            for (int i = 1; i < extra; ++i) br.bits(8);
        }
        int blockSize = 0;
        if (bsCode == 1) blockSize = 192;
        else if (bsCode >= 2 && bsCode <= 5) blockSize = 576 << (bsCode - 2);
        else if (bsCode == 6) blockSize = static_cast<int>(br.bits(8)) + 1;
        else if (bsCode == 7) blockSize = static_cast<int>(br.bits(16)) + 1;
        else if (bsCode >= 8) blockSize = 256 << (bsCode - 8);
        if (srCode == 12) br.bits(8);
        else if (srCode == 13 || srCode == 14) br.bits(16);
        const std::size_t headerEnd = br.bytePos();
        const std::uint8_t crc = static_cast<std::uint8_t>(br.bits(8));
        if (br.bad || blockSize <= 0 || blockSize > 65536 || crc8(&b[start], headerEnd - start) != crc) {
            ++pos;  // a false sync, or a damaged header
            continue;
        }
        int sampleBits = bps;
        if (ssCode == 1) sampleBits = 8;
        else if (ssCode == 2) sampleBits = 12;
        else if (ssCode == 4) sampleBits = 16;
        else if (ssCode == 5) sampleBits = 20;
        else if (ssCode == 6) sampleBits = 24;
        else if (ssCode == 7) sampleBits = 32;
        int frameChannels = chCode <= 7 ? chCode + 1 : 2;
        if (chCode > 10 || frameChannels != channels) {
            error = "FLAC: a frame's channels do not match the stream's";
            return false;
        }
        bool ok = true;
        for (int c = 0; c < frameChannels && ok; ++c) {
            // The side channel has one bit more.
            const bool side = (chCode == 8 && c == 1) || (chCode == 9 && c == 0) || (chCode == 10 && c == 1);
            ok = subframe(br, blockSize, sampleBits + (side ? 1 : 0), &chan[c][0]);
        }
        if (!ok) {
            error = "FLAC: a damaged frame";
            return false;
        }
        br.align();
        const std::size_t frameEnd = br.bytePos();
        const std::uint16_t want = static_cast<std::uint16_t>(br.bits(16));
        if (br.bad || crc16(&b[start], frameEnd - start) != want) {
            error = "FLAC: a frame fails its checksum";
            return false;
        }
        pos = br.bytePos();
        // Decorrelation.
        for (int i = 0; i < blockSize; ++i) {
            std::int64_t& a = chan[0][static_cast<std::size_t>(i)];
            std::int64_t& s = chan[1][static_cast<std::size_t>(i)];
            if (chCode == 8) s = a - s;                                 // left, side -> right
            else if (chCode == 9) a = a + s;                            // side, right -> left
            else if (chCode == 10) {                                    // mid, side
                const std::int64_t mid = (a << 1) | (s & 1);
                const std::int64_t l = (mid + s) >> 1, r = (mid - s) >> 1;
                a = l;
                s = r;
            }
        }
        if (out.samples.size() + static_cast<std::size_t>(blockSize) * static_cast<std::size_t>(channels) > kMaxSamples) {
            error = "FLAC: the recording is too long";
            return false;
        }
        const double scale = 1.0 / static_cast<double>(1ull << (sampleBits - 1));
        for (int i = 0; i < blockSize; ++i)
            for (int c = 0; c < channels; ++c)
                out.samples.push_back(static_cast<float>(static_cast<double>(chan[c][static_cast<std::size_t>(i)]) * scale));
    }
    if (out.samples.empty()) {
        error = "FLAC: no audio frames";
        return false;
    }
    return true;
}

// -------------------------------------------------------------------- WAV --

bool readWav(const std::vector<unsigned char>& b, Recording& out, std::string& error) {
    if (b.size() < 12 || std::memcmp(&b[0], "RIFF", 4) != 0 || std::memcmp(&b[8], "WAVE", 4) != 0) {
        error = "not a WAV file";
        return false;
    }
    int format = 0, channels = 0, rate = 0, bits = 0;
    std::size_t pos = 12, dataAt = 0, dataLen = 0;
    while (pos + 8 <= b.size()) {
        const std::uint32_t len = le32(&b[pos + 4]);
        const std::size_t body = pos + 8;
        const std::size_t avail = b.size() - body;
        const std::size_t have = len < avail ? len : avail;  // a data chunk may claim more than the file holds
        if (std::memcmp(&b[pos], "fmt ", 4) == 0 && have >= 16) {
            format = le16(&b[body]);
            channels = le16(&b[body + 2]);
            rate = static_cast<int>(le32(&b[body + 4]));
            bits = le16(&b[body + 14]);
            if (format == 0xFFFE && have >= 26) format = le16(&b[body + 24]);  // the sub-format's code
        } else if (std::memcmp(&b[pos], "data", 4) == 0) {
            dataAt = body;
            dataLen = have;
        }
        pos = body + have + (have & 1);
        if (have < len) break;
    }
    if (!dataAt || channels <= 0 || channels > 32 || rate <= 0) {
        error = "WAV: no fmt or data chunk";
        return false;
    }
    const bool isFloat = format == 3;
    if (!(format == 1 || isFloat) || !(bits == 8 || bits == 16 || bits == 24 || bits == 32 || (isFloat && bits == 64)) ||
        (isFloat && bits != 32 && bits != 64)) {
        error = "WAV: only PCM 8/16/24/32-bit and 32/64-bit float are read";
        return false;
    }
    const std::size_t width = static_cast<std::size_t>(bits / 8), count = dataLen / width;
    if (count > kMaxSamples) {
        error = "WAV: the recording is too long";
        return false;
    }
    out = Recording();
    out.rate = rate;
    out.channels = channels;
    out.samples.resize(count);
    const unsigned char* p = &b[dataAt];
    for (std::size_t i = 0; i < count; ++i, p += width) {
        float v = 0;
        if (isFloat && bits == 32) {
            std::uint32_t u = le32(p);
            std::memcpy(&v, &u, 4);
        } else if (isFloat) {
            std::uint64_t u = le32(p) | (static_cast<std::uint64_t>(le32(p + 4)) << 32);
            double d;
            std::memcpy(&d, &u, 8);
            v = static_cast<float>(d);
        } else if (bits == 8) {
            v = (static_cast<int>(p[0]) - 128) / 128.0f;
        } else if (bits == 16) {
            v = static_cast<std::int16_t>(le16(p)) / 32768.0f;
        } else if (bits == 24) {
            std::int32_t s = static_cast<std::int32_t>((p[0] << 8) | (p[1] << 16) | (static_cast<std::uint32_t>(p[2]) << 24)) >> 8;
            v = static_cast<float>(s / 8388608.0);
        } else {
            v = static_cast<float>(static_cast<std::int32_t>(le32(p)) / 2147483648.0);
        }
        out.samples[i] = v;
    }
    return true;
}

bool readAudio(const std::vector<unsigned char>& bytes, Recording& out, std::string& error) {
    if (bytes.size() >= 4 && std::memcmp(&bytes[0], "fLaC", 4) == 0) return readFlac(bytes, out, error);
    if (bytes.size() >= 12 && std::memcmp(&bytes[0], "RIFF", 4) == 0) return readWav(bytes, out, error);
    error = "not a WAV or FLAC recording";
    return false;
}

bool readAudioFile(const std::string& path, Recording& out, std::string& error) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) {
        error = "cannot open " + path;
        return false;
    }
    std::vector<unsigned char> bytes;
    unsigned char buf[65536];
    std::size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) {
        bytes.insert(bytes.end(), buf, buf + n);
        if (bytes.size() > kMaxSamples) {
            std::fclose(f);
            error = path + ": too large";
            return false;
        }
    }
    std::fclose(f);
    return readAudio(bytes, out, error);
}

}  // namespace audio
