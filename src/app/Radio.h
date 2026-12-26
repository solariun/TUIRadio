// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Radio.h
//  Layer:  Application (the receiver engine)
//
//  What this file does
//  -------------------
//  app::Radio ties a Source, the DSP (dsp::Receiver, dsp::SpectrumAnalyzer)
//  and an audio::AudioOutput together, on one DSP thread:
//
//      Source --u8 IQ--> SampleQueue --> [DSP thread] --+--> SpectrumAnalyzer --> spectrum frames
//                                                       +--> Receiver --> AudioOutput
//
//  It owns the tuning logic: the dial frequency is anywhere inside the
//  stick's span; the stick's centre only moves when the dial leaves the
//  middle 80% of the span (then it is put a quarter span away from the
//  dial, keeping the DC spike off the signal).  Everything the user
//  interface reads (spectrum, levels, RDS, status) is copied under a mutex
//  into a Snapshot, so the UI thread never touches the DSP's state.
// ============================================================================
#ifndef TUIRADIO_APP_RADIO_H
#define TUIRADIO_APP_RADIO_H

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "../audio/AudioOutput.h"
#include "../decoders/Adsb.h"
#include "../decoders/Ble.h"
#include "../decoders/Decoder.h"
#include "../decoders/Heard.h"
#include "../decoders/Js8.h"
#include "../decoders/Gnss.h"
#include "../dsp/AudioAnalyzer.h"
#include "../dsp/AutoMode.h"
#include "../dsp/ChannelFeed.h"
#include "../dsp/Filters.h"
#include "../dsp/Receiver.h"
#include "../dsp/SignalMonitor.h"
#include "../dsp/ToneWaterfall.h"
#include "Source.h"
#include "ToneDecodes.h"

namespace dec {
struct LteView;    // decoders/Lte.h
struct PagerView;  // decoders/Pager.h
namespace nr { struct View; }     // decoders/Nr.h
namespace gsm { struct View; }    // decoders/Gsm.h
namespace sdars { struct View; }  // decoders/Sdars.h
namespace lmr { struct View; }    // decoders/LandMobile.h
struct TvInfo;  // decoders/IsdbtTv.h
}

namespace dec {
namespace vara {
struct VaraView;
}
}  // namespace dec

namespace app {

const double kUpconverterTopHz = 65e6;    // an HF upconverter converts below this
const double kMaxUpconverterHz = 6e9;     // offsets allowed (D56)
const double kMaxLnbHz = 30e9;
const double kForceRetune = -1e12;  // center_ that no dial is near: the next tune moves the receiver

struct RadioSettings {
    RadioSettings();
    double frequency;     // dial, Hz
    dsp::Mode mode;
    double bandwidth;     // Hz (0 = mode default)
    double volume;        // 0..2
    double squelchDb;     // dBFS, -200 = off
    double gainDb;        // < 0 = automatic
    double ppm;
    bool stereo;
    double deemphasisUs;
    bool biasTee;
    bool muted;
    int fftSize;
    int directSampling;   // 0 off, 1 I, 2 Q
    // Decoder modes (as the browser version): `frequency` is the signal's;
    // the receiver is tuned this much lower so its tones land at the
    // decoder's audio centre (RTTY/NAVTEX/DSC 1500 Hz, PSK/HELL 1000 Hz).
    double decoderShift;
    // Audio clean-up filters (dsp::Receiver; voice modes AM/SAM/USB/LSB, the
    // blanker and hum filter also CW, the limiter all modes).
    bool noiseBlanker;
    int noiseReduction;   // 0 off, 1 low, 2 medium, 3 high
    int humFilterHz;      // 0, 50, 60
    bool autoNotch;
    int voiceCleaner;     // AI voice cleaner (RNNoise): 0 off, 1 light, 2 medium, 3 strong, 4 full
    bool limiter;         // peak limiter + a short mute after a retune
    // Source options (the Settings panel, as SDR++'s Source section).
    bool offsetTuning;    // RTL-SDR E4000: librtlsdr's offset tuning (default on)
    bool rtlAgc;          // RTL-SDR: the RTL2832U's digital AGC (default off)
    bool iqCorrection;    // remove the DC offset from the IQ (default on)
    bool invertIq;        // swap I and Q: a mirrored spectrum put right (default off)
    // Radio options (as SDR++'s Radio section).
    bool rds;             // decode RDS in WFM (default on)
    bool audioHighPass;   // 300 Hz high-pass on the sound (default off)
    bool audioLowPass;    // WFM: 15 kHz audio low-pass (default on)
    // A receiver with gain stages (a HackRF, D35): its own gain, never
    // gainDb's (which stays the other receivers').
    int stageLna;         // dB (default 16)
    int stageVga;         // dB (default 24)
    bool stageAmp;        // RF amplifier (default off)
    bool stageAutoGain;   // the driver's software gain control (default off)
    double basebandFilterHz;  // 0 = automatic (follows the rate)
    // DATA (as a transceiver's USB-D / DATA mode): the sound for a digital
    // mode decoder, as it is.  Every clean-up filter and the audio high-pass
    // are bypassed (their settings kept for later) and SSB opens to at least
    // 3 kHz; a transceiver (ICOM) is put in its own data mode (USB-D).
    bool dataMode;        // default off
};

// The sound being played, measured (the audio panel): what comes out of the
// speakers now (the sound card's queue taken into account).
struct AudioView {
    AudioView() : rate(0) {}
    double rate;                  // Hz (0: no sound yet)
    std::vector<float> spectrum;  // dBFS, bins 0 .. rate / 2
    std::vector<float> scope;     // mono samples, from a rising zero crossing
    dsp::AudioLevels levels;      // over the last 50 ms
};

// What the user interface shows, copied out of the DSP thread.
// What the decoders of the Observatory show (D75): the one running has its
// view, the others are null.
struct SignalViews {
    std::shared_ptr<const dec::LteView> lte;
    std::shared_ptr<const dec::nr::View> nr;
    std::shared_ptr<const dec::gsm::View> gsm;
    std::shared_ptr<const dec::BleView> ble;
    std::shared_ptr<const dec::sdars::View> sdars;
    std::shared_ptr<const dec::PagerView> pager;
    std::shared_ptr<const dec::lmr::View> land;  // TETRA, P25, DMR
};

struct Snapshot {
    Snapshot();
    std::vector<float> spectrum;  // dBFS, full span, DC in the middle
    unsigned spectrumSerial;      // increments with every new frame
    // The span it covers when not centerHz +- sampleRate / 2 (a transceiver's
    // band scope); 0: centerHz / sampleRate.
    double spectrumCenterHz, spectrumSpanHz;
    double centerHz, sampleRate;
    double channelDbfs, noiseDbfs;
    bool stereoPilot, squelchOpen;
    dsp::RdsInfo rds;
    double audioQueued;           // seconds
    unsigned audioUnderruns, samplesDropped;
    unsigned decoderBlocksDropped;  // blocks the decoder fell too far behind to see
    double dspLoad;               // DSP thread busy fraction (0..1 of one core)
    double sampleRateMeasured;    // samples/s actually arriving
    bool overload;                // IQ samples hitting the rails (lower the gain)
    bool rateShort;               // the receiver delivers under kShortRatio of the rate asked (D59)
    // The receiver link (Radio::watchLoop): down = no samples, being
    // reopened every Radio::kRetrySeconds.
    bool sourceDown;
    std::string sourceStatus;     // why it is down (printable), "" when up
    double retryIn;               // seconds to the next attempt
    unsigned reconnects;          // times it came back
    double carrierHz;             // measured carrier offset from the dial (NaN = none)
    float voiceProbability;       // AI voice cleaner: speech probability (0..1)
    bool decoderOn;
    dec::Kind decoderKind;
    dec::Status decoder;          // the decoder's status (when on)
    // The decoder input contract (D48-D50): why the decoder could not start
    // on this receiver ("" = it did), and how its input is being made.
    std::string decoderRefused;
    unsigned decoderRefusals;     // counts refusals (a new one: show it)
    dsp::FeedStats feed;
};

class Radio {
public:
    Radio(std::unique_ptr<Source> source, std::unique_ptr<audio::AudioOutput> audio);
    ~Radio();

    // keepTrying: a stick or board that does not open yet does not fail the
    // start; the Radio runs and reopens it every kRetrySeconds (watchLoop).
    bool start(const RadioSettings& settings, std::string& error, bool keepTrying = true);
    void stop();
    // Replaces the receiver hardware while running (the Device menu): stops,
    // starts `next` with the current settings and sample rate; if it fails,
    // the previous source is started again and false + error is returned.
    // Interface thread only.
    bool switchSource(std::unique_ptr<Source> next, std::string& error);

    // ---- controls (any thread)
    void tune(double hz);                 // dial; may move the stick's centre
    // The dial moved a little to follow the signal being decoded (RTTY's lock): as tune(), but
    // the decoder keeps going (it follows its tones) instead of starting again.
    void nudge(double hz);
    // A network client's tune (Server.h): the stick's centre exactly there (rtl_tcp clients
    // place their own channel inside the span), the dial with it.
    void tuneCenter(double hz);
    // The stick's bytes as they arrive (u8 I, Q ...), for the network server; empty = none.
    // Called on the DSP thread.
    // Every block's bytes as they came, with the rate they came at.
    void setIqTap(std::function<void(const std::uint8_t*, std::size_t, double)> tap);
    // false: the samples are only handed to the tap (the headless server): no spectrum,
    // demodulation, sound or decoders, so a small computer serves a fast stick.
    void setDspEnabled(bool on) { dspEnabled_ = on; }
    void setMode(dsp::Mode mode);         // also resets the bandwidth to the mode default
    void setBandwidth(double hz);
    void setVolume(double v);
    void setSquelch(double dB);
    void setGain(double dB);              // < 0 = auto
    void setPpm(double ppm);
    void setStereo(bool on);
    void setDeemphasis(double us);
    bool setBiasTee(bool on);  // false: this receiver has no bias-tee (the setting is kept)
    // The Settings panel's options (each kept in settings()).
    bool setSampleRate(double hz);        // re-centres and re-tunes; false if the source refused
    void setDirectSampling(int mode);     // 0 off, 1 I, 2 Q
    void setOffsetTuning(bool on);
    void setRtlAgc(bool on);
    // Receivers with gain stages (a HackRF): the stages, the driver's gain
    // control, the baseband filter (Hz, 0 = automatic).
    bool hasGainStages() const;
    void setGainStages(const GainStages& g);
    GainStages gainStages() const;  // what the board has now (moved by its gain control)
    GainStageLimits gainStageLimits() const;
    void setStageAutoGain(bool on);
    void setBasebandFilter(double hz);
    std::vector<double> basebandFilters() const;
    // The gain in effect, dB (< 0: automatic), for whichever receiver.
    double currentGainDb() const;
    void setIqCorrection(bool on);
    void setInvertIq(bool on);
    void setRds(bool on);
    void setAudioHighPass(bool on);
    void setDataMode(bool on);   // DATA (RadioSettings::dataMode)
    void setAudioLowPass(bool on);
    void setMuted(bool on);
    void setFftSize(int n);
    // The clean-up filter fields of `f` (noiseBlanker ... limiter).
    void setFilters(const RadioSettings& f);

    // Text / picture decoder on the demodulated sound (libtuiradio-decoders).
    // setup (optional) runs on the new decoder before its first sample, on the
    // DSP thread: decoder-specific settings (AX.25 speed, time station ...).
    void setDecoder(bool on, dec::Kind kind = dec::Kind::Cw, std::function<void(dec::Decoder&)> setup = std::function<void(dec::Decoder&)>());
    void setDecoderShift(double hz);
    // The clock correction in use (PC - true seconds), passed to slot-based
    // decoders (FT8, FT4, WSPR) with every block.
    void setClockOffset(double pcMinusTrue);
    // Your Maidenhead locator (distances and bearings: FT8/FT4/WSPR, the
    // Heard list, AIS, APRS).  "" = unknown.
    void setLocator(const std::string& grid);
    // FT8 / FT4 / WSPR: a decoded slot's timings for the clock correction
    // (ClockCorrection::applyFtxTimings); false when there is none new.
    bool takeFtxTimings(std::string& proto, std::vector<double>& dts);
    // Runs `command` on the decoder, on the decoder's thread (e.g. choosing
    // a DAB service).  Ignored when no decoder is on.
    void decoderCommand(std::function<void(dec::Decoder&)> command);
    // Replaces the settings a decoder reset (or a new decoder) re-applies,
    // without restarting the running one (send a decoderCommand for now).
    void setDecoderSetup(std::function<void(dec::Decoder&)> setup);
    // The VARA HF decoder's panel snapshot (null when another decoder runs).
    std::shared_ptr<const dec::vara::VaraView> varaView() const;
    // True once the VARA decoder proved a VARA signal (AUTO's confirmation).
    bool varaConfirmed() const;
    // The ADS-B decoder's aircraft table, copied about twice a second by the
    // decoder thread (null when another decoder runs), and the receiver's
    // position it measures distances from (false: none).
    std::shared_ptr<const std::vector<dec::AdsbAircraft> > adsbAircraft() const;
    bool adsbHome(double& lat, double& lon) const;
    double adsbMessageRate() const;  // Mode S messages a second (0 when off)
    // JS8: band activity, stations and messages (empty when JS8 is off).
    std::shared_ptr<const dec::Js8View> js8View() const;
    // GSM, LTE, 5G, Bluetooth, SiriusXM, pagers, TETRA, P25, DMR (D75).
    SignalViews signalViews() const;
    // GNSS (D62): the receiver's view (satellites, fix, scopes) and the data
    // a warm / hot start needs, for gnss.ini (null when GNSS is off / before
    // there is any).
    std::shared_ptr<const gnss::View> gnssView() const;
    std::shared_ptr<const gnss::StoreData> gnssStore() const;
    // Digital TV (ISDB-T): the picture due now (timed against the sound the
    // sound card plays; null until one is decoded or when another decoder
    // runs), and the receiver's details, copied about twice a second.
    std::shared_ptr<const dec::Decoder::VideoFrame> videoFrame() const;
    std::shared_ptr<const dec::TvInfo> tvInfo() const;
    // Multi-service decoders (DAB, DRM): the services on offer (refreshed
    // about twice a second by the decoder thread).
    std::vector<dec::Service> decoderServices() const;
    // Whole pictures from the decoder (DAB/DRM slideshow) since the last call.
    void takeDecoderImages(std::vector<dec::Decoder::EncodedImage>& out);
    // The played sound's spectrum (fftSize points), waveform (scopeSamples)
    // and levels, as heard now (any thread).
    void audioView(int fftSize, int scopeSamples, AudioView& out) const;
    // The live constellation (D74): the last kToneIqSeconds of the sound as
    // heard, mixed down at toneHz and averaged over one symbol at baud (0:
    // kToneIqAverageSeconds); empty without sound.
    static const double kToneIqSeconds, kToneIqAverageSeconds;
    void toneIq(double toneHz, double baud, std::vector<std::complex<float> >& out) const;
    // The tone waterfall (D58): while on, every block sent to the sound card
    // also makes its rows (dsp::ToneWaterfall: an FFT each 0.1 s, bins up to
    // topHz), stamped with the computer's clock (seconds); off forgets them.
    void setToneWaterfall(bool on, double topHz);
    void takeToneRows(std::vector<dsp::ToneRow>& out);
    // FT8 / FT4 decodes and JS8 lines since the last call, classified and
    // labelled (ToneDecodes.h), made printable; at most kMaxToneDecodes wait.
    void takeToneDecodes(std::vector<ToneDecode>& out);
    // Bluetooth packets since the last call, oldest first; at most
    // kMaxBlePackets wait.
    void takeBlePackets(std::vector<dec::BlePacket>& out);
    static const std::size_t kMaxBlePackets = 512;
    // (Tests: a decode as if the decoder had made it.)
    void injectToneDecode(const ToneDecode& d);
    static const std::size_t kMaxToneDecodes = 1000;
    // Centre the stick exactly on the dial (DAB: the 1.5 MHz ensemble must
    // fit in the span) instead of a quarter span away.
    void setCenterOnDial(bool on);
    // A frequency converter in front of the receiver (D56, §6m), signed:
    // > 0 an HF upconverter (Ham It Up etc.): frequencies below
    // kUpconverterTopHz are tuned at frequency + offset; < 0 an LNB with its
    // oscillator at -offset (QO-100: -9750 MHz): frequencies above it are
    // tuned at frequency + offset, and maxFrequency() grows by it.  0 = none;
    // out of [-kMaxLnbHz, kMaxUpconverterHz] or not finite = none.
    void setUpconverter(double offsetHz);
    // The Heard summary (every FT8 / FT4 / WSPR decode, band by band) over
    // the last windowSeconds, as text lines.
    std::string heardText(double now, double windowSeconds, bool details = false) const;
    // Where the stations heard came from (FT8 / FT4 / WSPR decodes with a locator, given or
    // remembered): one per call, its latest decode in the window, for `proto` ("" = any).
    struct HeardSpot {
        std::string call, grid, band, proto;
        double lat, lon, t;
        int snr;
    };
    std::vector<HeardSpot> heardSpots(double now, double windowSeconds, const std::string& proto) const;
    bool heardHome(double& lat, double& lon) const;
    // Every station heard in the window, one each, most decodes first (the
    // FT8 / FT4 dashboard; `proto` / `band` "" = any), calls made printable.
    std::vector<dec::HeardActivity> heardActivity(double now, double windowSeconds, const std::string& proto,
                                                  const std::string& band) const;
    void resetDecoder();
    // New decoded text / Hell columns since the last call (UI thread).
    // raw (optional): the same text as the decoder gave it, unfiltered (the
    // emergency panel's flmsg checksum needs every byte; never shown).
    void takeDecoderText(std::string& out, std::string* raw = 0);
    void takeDecoderColumns(std::vector<std::vector<float> >& out);
    void takeDecoderLines(std::vector<dec::PictureLine>& out);  // FAX, SSTV

    // AUTO: listen near the dial and work out what the signal is
    // (dsp::AutoDetector).  takeAutoResult gives the answer once.
    void startAuto();
    bool autoListening() const;
    bool takeAutoResult(dsp::AutoResult& out);

    // The Signal Monitor (dsp::SignalMonitor): up to 8 signals measured all
    // the time from the stick's samples.
    int monitorAdd(double centreHz, double widthHz, const std::string& mode, const std::string& name);
    void monitorRemove(int index);
    int monitorCount() const;
    dsp::MonitorStats monitorStats(int index) const;
    double monitorCentre(int index) const;
    double monitorWidth(int index) const;
    std::string monitorName(int index) const;
    std::string monitorCsv(double unixAtZero) const;
    void monitorFollow(int index, bool on);
    bool monitorFollowing(int index) const;

    // The last seconds of the stick's raw samples (u8 IQ), kept in memory:
    //  - saveIq writes them as a .cu8 file (play it with --file);
    //  - startReplay plays them again through a second receiver that follows
    //    the dial and mode (tune around in the past), instead of the live
    //    sound, until the end or stopReplay.
    static const int kHistorySeconds = 20;
    bool saveIq(const std::string& path, std::string& error);
    bool startReplay(std::string& error);
    void stopReplay();
    bool replaying() const { return replaying_; }
    double replayPosition() const;  // seconds into the replay

    // Records the demodulated sound (16-bit stereo WAV at the audio rate).
    bool startRecording(const std::string& path, std::string& error, bool numbered = false, std::string* used = 0);
    void stopRecording();
    bool recording() const;
    double recordedSeconds() const;
    // Baseband recording: the raw unsigned 8-bit IQ as it arrives (rtl_sdr's
    // .cu8; play it back with --file NAME --center HZ --rate RATE).  Same
    // file rules as startRecording.
    bool startBasebandRecording(const std::string& path, std::string& error, bool numbered = false, std::string* used = 0);
    void stopBasebandRecording();
    bool basebandRecording() const;
    double basebandSeconds() const;

    // Digital TV (ISDB-T, DVB-T2): the decoded transport stream as it comes
    // (188-byte packets, the whole multiplex) into a .ts file.  Same file
    // rules as startRecording; ends by itself on a write error.
    bool startTsRecording(const std::string& path, std::string& error, bool numbered = false, std::string* used = 0);
    void stopTsRecording();
    bool tsRecording() const;
    double tsRecordedMegabytes() const;

    RadioSettings settings() const;
    void snapshot(Snapshot& out) const;
    std::string sourceName() const;
    std::string sourceAdvice() const;  // Source::advice (D73), printable
    std::string sourceId() const;  // Source::deviceId()
    // The transceiver's antenna tuner (Source::hasTuner / startTuner / tunerState).
    bool hasTuner() const;
    // A transceiver (ICOM): it demodulates at its own dial (Source::audioSource).
    bool transceiver() const;
    bool startTuner();
    int tunerState() const;
    // The transceiver's band scope width (Source::scopeSpans / scopeSpan / setScopeSpan).
    std::vector<double> scopeSpans() const;
    double scopeSpan() const;
    bool setScopeSpan(double hz);
    // The centre spike in the spectrum and waterfall (on by default): the
    // receiver's DC offset and the noise around it, strongest on zero-IF
    // tuners (E4000, HackRF), flattened to the floor around it in the
    // pictures only (the sound never comes from there: the dial is a
    // quarter span away).
    void setHideCentreSpike(bool on) { hideCentre_ = on; }
    bool hideCentreSpike() const { return hideCentre_; }
    // The flattening itself (dB per bin, DC in the middle), for tests.
    static void flattenCentre(std::vector<float>& db, double binHz, double maxHz = 12000);
    double maxFrequency() const;   // the receiver's top (Hz)
    double userSampleRate() const;  // the rate without what the decoder on asked for (it comes back after it)
    std::vector<Source::RateRange> sampleRateRanges() const;  // the rates the receiver can run
    std::string audioName() const;
    std::vector<double> gains() const;
    bool tunable() const;

private:
    void loop();
    void loopOnce();  // loop()'s body: runs until running_ is false
    void applyReceiver();  // call with mutex_ held
    double offset() const;

    std::unique_ptr<Source> source_;
    std::unique_ptr<audio::AudioOutput> audio_;
    std::unique_ptr<dsp::Receiver> receiver_;  // made in start() at the audio rate
    dsp::SpectrumAnalyzer spectrum_;

    mutable std::mutex mutex_;  // guards settings_, snap_, pending flags
    RadioSettings settings_;
    Snapshot snap_;
    bool receiverDirty_, fftDirty_, flushAudio_;
    double center_;  // guarded by mutex_ (the DSP thread copies it per block)
    std::mutex tapMutex_;
    std::function<void(const std::uint8_t*, std::size_t, double)> tap_;  // guarded by tapMutex_
    std::atomic<bool> dspEnabled_{true};

    std::atomic<bool> running_;
    std::atomic<bool> hideCentre_;

    // The receiver link: watchLoop() reopens a source that failed to start
    // or stopped sending samples, every kRetrySeconds (guarded by mutex_).
public:
    static const int kRetrySeconds = 5;
    // A 1 s window is short under this share of the rate in use; this many
    // short windows in a row set Snapshot::rateShort (D59).
    static constexpr double kShortRatio = 0.95;
    static const int kShortWindows = 3;
    // The interval (default kRetrySeconds; tests use less).  Before start().
    void setRetrySeconds(double s) { retrySeconds_ = s > 0.05 ? s : 0.05; }
private:
    double retrySeconds_;
    void watchLoop();
    bool reopenSource(std::string& error);  // with mutex_ held
    void applySourceSettings();             // gain, ppm, bias-tee, direct sampling (mutex_ held)
    void applyStages();                     // a HackRF's stages, gain control, filter (mutex_ held)
    std::thread watchThread_;
    std::atomic<double> lastBlockAt_;       // steady seconds of the last block
    bool sourceDown_;
    std::string sourceStatus_;
    double nextRetryAt_;
    unsigned reconnects_;
    std::thread thread_;

    // Decoder: owned by its own thread (decoderLoop), so a heavy decode
    // (FT8 / WSPR slots, ~1 s of CPU) never stalls the radio or the sound.
    // The DSP thread queues each block's decoder input (DecoderJob).
    struct DecoderJob {
        std::vector<float> audio;          // receiver tap (audio decoders)
        std::vector<dsp::Complex> iq;      // the stick's samples (IQ decoders)
        double audioRate, iqRate, timestamp, clockOffset, dial, center;
    };
    void decoderLoop();
    void runDecoder(DecoderJob& job, std::string& text, std::vector<std::vector<float> >& columns,
                    std::vector<dec::PictureLine>& lines);
    std::thread decoderThread_;
    std::mutex jobMutex_;
    std::condition_variable jobReady_;
    std::deque<DecoderJob> jobs_;
    DecoderJob pendingAudio_;              // (DSP thread) sound gathered to 10 ms for the decoder
    unsigned jobsDropped_;
    std::atomic<bool> decoderActive_;      // the DSP thread queues jobs only when on
    std::atomic<bool> decoderIq_;          // ... with IQ instead of audio
    std::atomic<bool> decoderBoth_;        // ... with IQ and audio (SpeedX: its profile picks one)
    // The decoder input contract (D48-D50, spec 6h).
    //   mutex_: what the receiver was set to for the decoder, to give back.
    double savedRate_, savedFilter_;       // 0 = nothing changed
    bool savedCenterOnDial_;               // the decoder's input turned centerOnDial_ on
    bool inputApplied_;
    bool dialAtCenter_;  // tuned by tuneCenter(): kept so when a decoder stops
    int savedData_ = -1;                   // DATA before a digital decoder turned it on (-1: untouched)
    double inputBandwidth_;                // the running IQ decoder's band (tune() keeps it in view)
    std::string decoderRefused_;
    unsigned decoderRefusals_;
    dsp::FeedStats feedStats_;
    //   decoder thread only: the feed and the audio blocks.
    dsp::ChannelFeed feed_;
    std::vector<dsp::Complex> feedBlock_;
    double feedTime_;                      // the computer's clock at the next IQ block's first sample
    std::unique_ptr<dsp::detail::Resampler> audioRs_;
    double audioRsIn_, audioRsOut_;
    std::vector<float> audioPend_, audioTmp_;
    double audioTime_;                     // ... at the next audio block's first sample
    double feedStatsAt_;
    double clockTrim_, clockTrimAt_;       // the feed's clock correction (ppm) and when it last moved
    std::atomic<bool> replanInput_;        // the decoder's band outgrew the rate: plan again
    void applyDecoderInput();              // mutex_ held: rate, filter, centre for decoder_ (or refuse)
    void applyDecoderFilter();             // mutex_ held
    void restoreDecoderInput();
    void applyAudioDecoderInput(const dec::InputSpec& spec);            // mutex_ held: give them back
    void tuneLocked(double hz);            // tune() with mutex_ held
    void feedIq(const DecoderJob& job);    // decoder thread
    void feedAudio(const DecoderJob& job);
    dec::Status decStatus_;                // guarded by mutex_
    bool decoderOn_;                       // guarded by mutex_
    std::unique_ptr<dec::Decoder> decoder_;  // decoder thread only
    bool decoderWanted_, decoderDirty_, decoderReset_;
    dec::Kind decoderKind_;
    std::function<void(dec::Decoder&)> decoderSetup_;
    double clockOffset_;
    std::string locator_;
    std::deque<std::function<void(dec::Decoder&)> > commands_;   // mutex_
    std::vector<dec::Service> services_;                         // mutex_
    std::shared_ptr<const dec::vara::VaraView> varaView_;        // mutex_
    bool varaConfirmed_;                                         // mutex_
    std::shared_ptr<const std::vector<dec::AdsbAircraft> > adsb_;  // mutex_
    double adsbRate_ = 0;                                          // mutex_
    std::shared_ptr<const dec::Js8View> js8_;                      // mutex_
    std::deque<dec::BlePacket> blePackets_;                        // mutex_
    SignalViews signals_;                                          // mutex_
    std::shared_ptr<const gnss::View> gnss_;                       // mutex_
    std::shared_ptr<const gnss::StoreData> gnssStore_;             // mutex_ (kept after GNSS stops: the last to save)
    bool adsbHasHome_;                                           // mutex_
    double adsbLat_, adsbLon_, adsbCopiedAt_;                    // mutex_ (adsbCopiedAt_: decoder thread)
    std::vector<dec::Decoder::EncodedImage> images_;             // mutex_
    std::shared_ptr<const dec::Decoder::VideoFrame> video_;      // mutex_
    std::shared_ptr<const dec::TvInfo> tv_;                      // mutex_
    double tvCopiedAt_;                                          // decoder thread
    std::atomic<bool> decoderAudio_;   // the decoder's sound replaces the receiver's
    // The decoder's sound waiting for the sound card (decoder thread only):
    // DRM decodes in 1.2 s windows, DAB in 24-120 ms frames, so it is
    // buffered first and then kept topped up.
    std::deque<float> decFifo_;        // stereo pairs at the sound card's rate
    const dec::Decoder* decFifoOwner_;
    bool decPlaying_;
    bool centerOnDial_;
    double upconverter_;
    double hardwareFrequency(double dial) const;  // with the converter (D56)
    void setDialCenter(double dialCenter);        // the receiver moved there through it; mutex_ held
    double dialTop() const;                       // the receiver's top, plus an LNB's LO (mutex_ held)
    dec::HeardList heard_;                         // guarded by mutex_
    std::string ftxProto_;                         // pending slot timings (mutex_)
    std::vector<double> ftxDts_;
    bool ftxPending_;
    std::string decText_;                          // waiting for the UI
    std::vector<std::vector<float> > decColumns_;  // waiting for the UI
    std::vector<dec::PictureLine> decLines_;       // waiting for the UI

    // Every block sent to the sound card (receiver, decoder, replay), for
    // audioView().
    void tapAudio(const float* stereo, std::size_t frames);
    mutable std::mutex audioTapMutex_;
    dsp::AudioAnalyzer audioTap_;
    // The tone waterfall's rows (D58), made in tapAudio while toneOn_.
    std::atomic<bool> toneOn_;
    std::mutex toneMutex_;
    dsp::ToneWaterfall tone_;
    std::deque<ToneDecode> toneDecodes_;           // waiting for the UI (mutex_)
    void keepToneDecode(const ToneDecode& d);      // mutex_ held

    // AUTO and the monitor (guarded by analysisMutex_, used by the DSP thread).
    mutable std::mutex analysisMutex_;
    dsp::AutoDetector auto_;
    bool autoListening_, autoReady_;
    dsp::SignalMonitor monitor_;

    // IQ history (ring of raw bytes) and replay.
    std::vector<std::uint8_t> history_;   // ring, guarded by historyMutex_
    size_t historyPos_, historyFill_;
    double historyCenter_, historyRate_;
    mutable std::mutex historyMutex_;
    void replayLoop(std::vector<std::uint8_t> bytes, double center, double rate);
    std::thread replayThread_;
    std::atomic<bool> replaying_, replayStop_;
    std::atomic<double> replayPos_;

    // WAV recording (guarded by mutex_; written by the DSP thread).
    void writeWav(const std::vector<float>& audio);
    void finishWav();
    FILE* wav_;
    FILE* iqRec_;                 // baseband recording (guarded by mutex_)
    FILE* tsRec_ = nullptr;       // transport stream recording (guarded by mutex_)
    unsigned long long tsRecBytes_ = 0;
    std::vector<unsigned char> tsBuf_;  // (the DSP thread's)
    unsigned long long iqRecBytes_;
    double iqRecRate_;
    unsigned long wavFrames_;
};

}  // namespace app

#endif
