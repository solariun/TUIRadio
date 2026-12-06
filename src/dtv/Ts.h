// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/dtv/Ts.h
//  Layer:  Library libtuiradio-dtv (public header)
//
//  What this file does
//  -------------------
//  The MPEG-2 transport stream (ISO/IEC 13818-1) every digital-TV system
//  carries, and the service information (ETSI EN 300 468 / ABNT NBR 15603 /
//  ARIB STD-B10) that names what is in it:
//
//    TsDemux    188-byte packets in (resynchronising on 0x47), continuity
//               checked; PSI sections reassembled and CRC-checked; the
//               tables kept: PAT, PMT (each service's video, audio and PCR
//               PIDs), SDT (service and provider names), NIT (network
//               name), EIT present / following (now and next, on PID 0x0012
//               and the one-seg PID 0x0027), TDT / TOT (the station clock);
//               the PES of the PIDs asked for reassembled and handed over
//               with their PTS / DTS.
//    TsMux      the reverse, for the tests and the test modulator: sections
//               and PES packed into packets, and the tables built.
//
//  Text in the SI (names, event titles) comes out as UTF-8: ISO 8859-15 by
//  default (ABNT NBR 15603), or the 8859 part the leading selector byte
//  names (EN 300 468 Annex A).
// ============================================================================
#ifndef TUIRADIO_DTV_TS_H
#define TUIRADIO_DTV_TS_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace dtv {

const std::size_t kTsPacket = 188;
const int kTextIso6937 = 6937;  // siText's DVB default table

// Stream types (PMT) the decoders know.
enum StreamType : std::uint8_t {
    StreamMpeg2Video = 0x02,
    StreamMpeg1Audio = 0x03,
    StreamMpeg2Audio = 0x04,
    StreamAacAdts = 0x0f,
    StreamAacLatm = 0x11,
    StreamH264 = 0x1b,
    StreamHevc = 0x24,
    StreamAc3 = 0x81,
};
bool isVideoStream(std::uint8_t type);
bool isAudioStream(std::uint8_t type);

struct EsInfo {
    std::uint16_t pid = 0;
    std::uint8_t type = 0;
    std::string language;  // ISO 639 (descriptor 0x0a), if given
    // For private data (0x06): the DVB descriptor that says what it is
    // (0x6a AC-3, 0x7a E-AC-3, 0x7c AAC, 0x59 subtitles, 0x56 teletext), 0.
    std::uint8_t dvbTag = 0;
    bool ca = false;  // a CA descriptor (0x09) on the stream
};
// "HEVC", "AAC (LATM)", "E-AC-3", "subtitles", ...
const char* streamName(const EsInfo& e);

struct Event {
    std::uint16_t id = 0;
    long long start = 0;  // seconds since 1970 (as sent: UTC for DVB, local time for ISDB)
    int duration = 0;     // seconds
    std::string name, text;
    bool valid = false;
};

struct Service {
    std::uint16_t id = 0;  // program_number / service_id
    std::uint16_t pmtPid = 0, pcrPid = 0;
    std::uint8_t type = 0;  // service_type (0x01 TV, 0x02 radio, 0xc0 one-seg data / TV)
    std::string name, provider;
    std::vector<EsInfo> streams;
    Event present, following;
    bool hasPmt = false;
    int lcn = -1;          // logical channel number (NIT descriptor 0x83), -1: none
    bool freeCa = false;   // SDT free_CA_mode: some streams scrambled
    bool caPmt = false;    // a CA descriptor in its PMT
    bool scrambledSeen = false;  // its video / audio packets came scrambled
    // Encrypted: the packets say so, or (before they are seen) the tables.
    bool scrambled() const { return scrambledSeen || freeCa || caPmt; }
    // The first video / audio stream (0 if none).
    std::uint16_t videoPid() const;
    std::uint16_t audioPid() const;
    std::uint8_t videoType() const;
    std::uint8_t audioType() const;
};

struct TsStats {
    unsigned long long packets = 0, ccErrors = 0, teiPackets = 0, crcErrors = 0, resyncs = 0, partialPes = 0;
};

// One reassembled PES packet.
struct Pes {
    std::uint16_t pid = 0;
    std::uint8_t streamId = 0;
    long long pts = -1, dts = -1;  // 90 kHz, -1 if absent
    const std::uint8_t* data = 0;  // the elementary-stream bytes
    std::size_t size = 0;
    // Cut short by a lost packet (subscribe(pid, true) only): the start is
    // intact, the tail is missing.  The reader keeps the whole frames and
    // drops the one left incomplete.
    bool partial = false;
};

class TsDemux {
public:
    TsDemux();
    void reset();
    // Any number of bytes (packets need not be aligned; it finds the 0x47s).
    void feed(const std::uint8_t* p, std::size_t n);
    // One aligned packet.
    void feedPacket(const std::uint8_t* pkt);

    // PES of these PIDs go to the handler (set it before feeding).
    void setPesHandler(const std::function<void(const Pes&)>& h) { pesHandler_ = h; }
    // partial: a PES broken by a lost packet still goes to the handler, its
    // intact start flagged Pes::partial (for audio: one lost packet then costs
    // a frame or two, not the whole PES of a third of a second).
    void subscribe(std::uint16_t pid, bool partial = false);
    void unsubscribeAll();

    const std::map<std::uint16_t, Service>& services() const { return services_; }
    const Service* service(std::uint16_t id) const;
    std::uint16_t transportStreamId() const { return tsid_; }
    const std::string& networkName() const { return networkName_; }
    bool hasClock() const { return clockValid_; }
    long long clock() const { return clock_; }  // seconds since 1970, as sent
    int clockOffsetMinutes() const { return clockOffset_; }  // TOT local_time_offset, if any
    // Goes up whenever a table changes what services() says.
    unsigned generation() const { return generation_; }
    const TsStats& stats() const { return stats_; }
    // DVB (EN 300 468): text without a selector is ISO 6937.  Off (ISDB):
    // ISO 8859-15.
    void setDvb(bool on) { textTable_ = on ? kTextIso6937 : 15; }

private:
    struct PidState {
        int cc = -1;
        std::vector<std::uint8_t> sec;  // section being assembled
        std::vector<std::uint8_t> pes;
        bool pesOpen = false;
    };
    void sectionBytes(std::uint16_t pid, PidState& st, const std::uint8_t* p, std::size_t n, bool start);
    void section(std::uint16_t pid, const std::uint8_t* s, std::size_t n);
    void pesBytes(std::uint16_t pid, PidState& st, const std::uint8_t* p, std::size_t n, bool start);
    void pesDone(std::uint16_t pid, PidState& st, bool partial = false);
    void onPat(const std::uint8_t* s, std::size_t n);
    void onPmt(const std::uint8_t* s, std::size_t n);
    void onSdt(const std::uint8_t* s, std::size_t n);
    void onNit(const std::uint8_t* s, std::size_t n);
    void onEit(const std::uint8_t* s, std::size_t n);
    void onTime(const std::uint8_t* s, std::size_t n, bool tot);

    std::map<std::uint16_t, PidState> pids_;
    std::set<std::uint16_t> psiPids_, pesPids_, partialPids_;
    std::map<std::uint16_t, Service> services_;
    std::map<std::uint32_t, int> lcns_;     // (tsid << 16 | sid) -> LCN, from the NIT
    std::set<std::uint16_t> scrambledPids_; // PIDs seen with scrambling bits
    int textTable_;
    void applyLcns();
    void markScrambled();
    std::uint16_t tsid_;
    std::string networkName_;
    long long clock_;
    int clockOffset_;
    bool clockValid_;
    unsigned generation_;
    TsStats stats_;
    std::vector<std::uint8_t> carry_;  // unaligned bytes between feed() calls
    bool sync_, lostCounted_;
    std::function<void(const Pes&)> pesHandler_;
};

// SI text (with or without a character-table selector) to UTF-8.  Without
// a selector, defaultTable: 15 (ISO 8859-15, ISDB) or kTextIso6937 (DVB).
std::string siText(const std::uint8_t* p, std::size_t n, int defaultTable = 15);
// UTF-8 to ISO 8859-15 (what TsMux writes; no selector byte).
std::string toLatin9(const std::string& utf8);
// MJD + BCD hh mm ss (5 bytes) to seconds since 1970; -1 if undefined.
long long mjdBcdTime(const std::uint8_t* p);
// The reverse.
void timeToMjdBcd(long long t, std::uint8_t* p);

// ---------------------------------------------------------------------------
// Building a transport stream (tests and the test modulator).
class TsMux {
public:
    struct SdtEntry {
        std::uint16_t id;
        std::uint8_t type;
        std::string provider, name;
        bool freeCa;  // free_CA_mode: some of its streams scrambled
        SdtEntry() : id(0), type(0), freeCa(false) {}
    };

    // A PSI section with section_syntax_indicator = 1 and its CRC.
    static std::vector<std::uint8_t> section(std::uint8_t tableId, std::uint16_t idExt, std::uint8_t version,
                                             std::uint8_t secNum, std::uint8_t lastSecNum,
                                             const std::vector<std::uint8_t>& body);
    static std::vector<std::uint8_t> pat(std::uint16_t tsid, const std::vector<std::pair<std::uint16_t, std::uint16_t> >& programs);
    static std::vector<std::uint8_t> pmt(std::uint16_t program, std::uint16_t pcrPid, const std::vector<EsInfo>& streams);
    static std::vector<std::uint8_t> sdt(std::uint16_t tsid, std::uint16_t onid, const std::vector<SdtEntry>& services);
    static std::vector<std::uint8_t> nit(std::uint16_t nid, const std::string& name);
    // EIT present (secNum 0) or following (1), actual TS (table 0x4e).
    static std::vector<std::uint8_t> eitPf(std::uint16_t sid, std::uint16_t tsid, std::uint16_t onid, int secNum,
                                           const Event& e);
    static std::vector<std::uint8_t> tdt(long long t);
    static std::vector<std::uint8_t> tot(long long t, int offsetMinutes);

    // Packs a section into packets on pid (pointer field, 0xff stuffing).
    void putSection(std::uint16_t pid, const std::vector<std::uint8_t>& sec, std::vector<std::uint8_t>& ts);
    // Packs a PES (stream_id, PTS and DTS if >= 0) into packets on pid; pcr
    // (27 MHz) if >= 0 goes in the first packet's adaptation field.
    void putPes(std::uint16_t pid, std::uint8_t streamId, const std::uint8_t* es, std::size_t n, long long pts,
                long long dts, long long pcr, std::vector<std::uint8_t>& ts);
    // A null packet (PID 0x1fff).
    static void putNull(std::vector<std::uint8_t>& ts);

private:
    std::uint8_t nextCc(std::uint16_t pid) { return static_cast<std::uint8_t>(cc_[pid]++ & 0x0f); }
    std::map<std::uint16_t, unsigned> cc_;
};

}  // namespace dtv

#endif
