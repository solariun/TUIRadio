// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Js8.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  dec::Js8Decoder (Kind::Js8): JS8 (JS8Call) from USB audio.  Every
//  submode at once (Normal 15 s, Fast 10 s, Turbo 6 s, Slow 30 s; each can
//  be turned off): at the end of each of its UTC periods the last stretch of
//  audio is decoded (Js8Modem.h), each frame read (Js8Message.h), and the
//  frames put together as JS8Call does:
//    - band activity: per audio offset, the text heard there, frame after
//      frame (a message's first frame starts a new line);
//    - messages: a message is complete at its last frame (heartbeats and CQs
//      are one frame); who sent it, to whom (a call or @GROUP), the text;
//    - stations (call activity): every call heard, when, how strong, where
//      (its grid, distance and bearing from you), on which offset and speed,
//      what it last said.
//  The picture of all that, view(), is a snapshot to share with another
//  thread.  takeText() gives a line per frame and per completed message.
//
//  Receive only: TUIRadio does not transmit.
// ============================================================================
#ifndef TUIRADIO_DECODERS_JS8_H
#define TUIRADIO_DECODERS_JS8_H

#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "Decoder.h"
#include "Js8Message.h"
#include "Js8Modem.h"

namespace dec {

// One frame heard.
struct Js8Heard {
    Js8Heard() : time(0), submode(js8::Submode::Normal), offset(0), snr(0), dt(0) {}
    double time;                // the period's start (UTC seconds)
    js8::Submode submode;
    double offset;              // audio frequency of tone 0, Hz
    int snr;                    // dB in 2500 Hz
    double dt;                  // seconds late against the period's start + delay
    js8::Frame frame;
};

// A message, put together from its frames.
struct Js8Message {
    Js8Message() : time(0), submode(js8::Submode::Normal), offset(0), snr(0), complete(false), toMe(false), frames(0) {}
    double time;                // its first frame's period
    js8::Submode submode;
    double offset;
    int snr;                    // the last frame's
    std::string from, to;       // "" when unknown; to: a call, "@ALLCALL", "@HB", a group
    std::string cmd;            // the directed command ("SNR?", "HEARING?", "MSG", ...) or ""
    std::string text;           // the whole text, as JS8Call shows it
    bool complete;              // its last frame came
    bool toMe;                  // to your call (or one of your groups)
    int frames;
};

// A station heard.
struct Js8Station {
    Js8Station() : lastHeard(0), snr(0), offset(0), submode(js8::Submode::Normal), heard(0), distanceKm(-1), bearingDeg(0) {}
    std::string call, grid;
    double lastHeard;
    int snr;
    double offset;
    js8::Submode submode;
    int heard;                  // frames heard from it
    std::string lastText;       // its last message
    double distanceKm;          // from your grid (-1: unknown)
    double bearingDeg;
};

// Band activity: what is being said at one offset.
struct Js8Activity {
    Js8Activity() : offset(0), lastHeard(0), snr(0), submode(js8::Submode::Normal) {}
    double offset;
    double lastHeard;
    int snr;
    js8::Submode submode;
    std::string text;           // the latest text there (at most ~300 characters, the newest kept)
};

// One line of takeText(), with what it is (for colouring it and placing a
// label at its offset, TUIRadio D58).
struct Js8Line {
    Js8Line() : time(0), periodSeconds(0), offset(0), frame(false), cq(false), toMe(false) {}
    std::string text;           // the line as takeText() gives it, without its '\n'
    std::string body;           // the frame's or message's text alone
    double time;                // the period's start (UTC seconds)
    double periodSeconds;       // its submode's period
    double offset;              // audio frequency of tone 0, Hz
    std::string from;           // the sender ("" when not known)
    bool frame;                 // a frame's line (else a completed message's)
    bool cq;                    // CQ or heartbeat (or to @ALLCALL / @HB)
    bool toMe;                  // directed to your call (or one of your groups)
};

struct Js8View {
    Js8View() : frames(0), messagesTotal(0), now(0) {}
    std::vector<Js8Activity> activity;   // by offset
    std::vector<Js8Station> stations;    // most recently heard first
    std::vector<Js8Message> messages;    // oldest first (the last 300)
    std::vector<Js8Heard> recent;        // the last 100 frames, oldest first
    unsigned frames, messagesTotal;
    double now;                          // UTC seconds of the view
};

class Js8Decoder : public Decoder {
public:
    Js8Decoder();

    Kind kind() const override { return Kind::Js8; }
    void reset() override;
    void process(const float* audio, std::size_t n, double rate) override;
    void takeText(std::string& out) override;
    Status status() const override;
    double audioCenterHz() const override { return 1500; }
    void setTimestamp(double unixSeconds) override;
    void setClockOffset(double pcMinusTrue) override;

    // ---- settings ----
    // Which submodes are decoded (bit 1 << Submode; default all four).
    void setSubmodes(unsigned mask);
    unsigned submodes() const { return mask_; }
    void setMyCall(const std::string& call);
    // Groups you belong to ("@JS8NET"): messages to them are yours too.
    void setMyGroups(const std::vector<std::string>& groups);
    // Your locator: distances and bearings.  False (and cleared) if not one.
    bool setHome(const std::string& grid);
    void clearHome() { homeSet_ = false; }
    // Audio offsets searched (tone 0), Hz (default 200-3000).
    void setBand(double loHz, double hiHz);
    // Decode, subtract, decode again (default on).
    void setDeep(bool on) { deep_ = on; }
    // Stations and activity older than this are forgotten (default 1 hour).
    void setMaxAge(double seconds) { maxAge_ = seconds; }

    // ---- results ----
    std::shared_ptr<const Js8View> view() const { return view_; }
    // Decodes what is buffered now as if each submode's period had just
    // ended (recordings and tests).  The number of frames decoded.
    int decodeNow();
    // A frame as if heard (tests, the demo band): runs it through the
    // message assembly.
    void addHeard(const Js8Heard& h);
    // takeText()'s lines since the last call, described (appended to out;
    // at most the newest kMaxTextLines are waiting).
    void takeTextLines(std::vector<Js8Line>& out);
    static const std::size_t kMaxTextLines = 1000;

private:
    struct Ring {
        Ring() : rate(0), step(0), frac(1), prev(0), n(0) {}
        double rate, step, frac;
        float prev;
        std::vector<float> buf;
        long long n;
    };
    struct Open {             // a message still coming, per offset
        Js8Message msg;
        double lastTime;
    };
    void setInputRate(double rate);
    void chunk(const float* x, std::size_t n, double t0);
    void decodeSubmode(int m, double periodStart);
    void publish();
    double nowUtc() const;
    void lineFor(const Js8Heard& h);
    void keepLine(const Js8Line& l);
    bool mine(const std::string& to) const;   // your call or one of your groups
    void absorb(const Js8Heard& h);   // addHeard without publishing

    unsigned mask_;
    std::string myCall_;
    std::vector<std::string> myGroups_;
    bool homeSet_;
    double homeLat_, homeLon_;
    double fLo_, fHi_;
    bool deep_;
    double maxAge_;
    // timing (as FtxDecoder)
    bool tsPending_;
    double ts_, nextTs_, offset_;
    bool anchorSet_;
    double anchor_;           // computer time of ring 0's sample 0
    long long lastPeriod_[js8::kSubmodes];
    bool lastSet_[js8::kSubmodes];
    // input: a low-pass (when needed) then two rings, 12800 and 10240 S/s
    double inRate_;
    bool lowpass_;
    double bq_[3][5], z_[3][2];
    Ring ring12_, ring10_;
    std::vector<float> work_;
    js8::Engine engine_;
    std::vector<js8::Decode> raw_;
    // results
    std::map<long, Open> open_;            // by offset / 10 Hz
    std::map<long, Js8Activity> activity_;
    std::map<std::string, Js8Station> stations_;
    std::deque<Js8Message> messages_;
    std::deque<Js8Heard> recent_;
    unsigned frames_, messagesTotal_;
    std::string out_;
    std::deque<Js8Line> lines_;
    std::shared_ptr<const Js8View> view_;
    double lastMs_;
    unsigned lastNew_;
    int bestSnr_;
};

}  // namespace dec

#endif
