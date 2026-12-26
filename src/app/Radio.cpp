// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Radio.cpp
//  Layer:  Application (the receiver engine)
//
//  What this file does
//  -------------------
//  Implementation of app::Radio (see Radio.h).
//
//  Timing
//  ------
//  The stick's clock and the sound card's clock differ by a few ppm, so the
//  audio queue slowly grows or shrinks.  The loop keeps it between ~40 ms
//  and 250 ms: above 250 ms it drops a block of audio (inaudible), so the
//  delay never builds up.  Underruns (queue empty) are counted and shown.
//
//  Contributing
//  ------------
//  Threads: the DSP thread (loop), the decoder thread (decoderLoop), the
//  replay thread and the interface share this object.  Anything the
//  interface writes (settings_, center_, wav_ ...) is read by the other
//  threads only under mutex_ (take a copy at the top of a block, as loop()
//  does with center_); never test a guarded pointer outside the lock.
//  Text that came from the air (RDS, decoder status, services, decoded
//  text, the Heard list) or from a peer (the source's name) leaves this
//  class only through printable(): snapshot(), decoderServices(),
//  takeDecoderText() ... do it, so neither the interface nor --headless
//  can print a control character.  A decoder throwing (bad_alloc on a
//  hostile signal) is caught on its thread and the decoder is reset: an
//  exception must never cross a thread boundary.
// ============================================================================
#include "Radio.h"

#include "../decoders/Ble.h"
#include "../decoders/Dmr.h"
#include "../decoders/Lte.h"
#include "../decoders/Gsm.h"
#include "../decoders/Nr.h"
#include "../decoders/P25.h"
#include "../decoders/Pager.h"
#include "../decoders/Sdars.h"
#include "../decoders/Tetra.h"

#include "../dsp/AudioFilters.h"
#include "../dsp/AudioPacer.h"
#include "../dsp/Hilbert.h"

#include "RatePlan.h"
#include "SafeText.h"

#include "../decoders/Ais.h"
#include "../decoders/Ax25.h"
#include "../decoders/Dstar.h"
#include "../decoders/IsdbtTv.h"
#include "../decoders/Dvbt2Tv.h"
#include "../decoders/Lora.h"
#include "../decoders/Callsign.h"
#include "../decoders/Ft8.h"
#include "../decoders/Wspr.h"
#include "../decoders/vara/Vara.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <utility>

namespace app {

RadioSettings::RadioSettings()
    : frequency(100e6),
      mode(dsp::Mode::WFM),
      bandwidth(0),
      volume(0.8),
      squelchDb(-200),
      gainDb(kAutoGain),
      ppm(0),
      stereo(true),
      deemphasisUs(50),
      biasTee(false),
      muted(false),
      fftSize(2048),
      directSampling(0),
      decoderShift(0),
      noiseBlanker(false),
      noiseReduction(0),
      humFilterHz(0),
      autoNotch(false),
      voiceCleaner(0),
      limiter(true),
      offsetTuning(true),
      rtlAgc(false),
      iqCorrection(true),
      invertIq(false),
      rds(true),
      audioHighPass(false),
      audioLowPass(true),
      stageLna(16),
      stageVga(24),
      stageAmp(false),
      stageAutoGain(false),
      basebandFilterHz(0),
      dataMode(false) {}

namespace {

const std::size_t kMaxAdviceChars = 400;  // a receiver's warning (D73), at most

// Seconds on the steady clock (for the receiver link's timers).
double steadySeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string fmtMhz(double hz) {
    char b[32];
    std::snprintf(b, sizeof b, "%.2f MHz", hz / 1e6);
    return b;
}

}  // namespace

const int Radio::kRetrySeconds;

Snapshot::Snapshot()
    : spectrumSerial(0),
      spectrumCenterHz(0),
      spectrumSpanHz(0),
      centerHz(0),
      sampleRate(0),
      channelDbfs(-120),
      noiseDbfs(-120),
      stereoPilot(false),
      squelchOpen(false),
      audioQueued(0),
      audioUnderruns(0),
      samplesDropped(0),
      decoderBlocksDropped(0),
      dspLoad(0),
      sampleRateMeasured(0),
      overload(false),
      rateShort(false),
      sourceDown(false),
      retryIn(0),
      reconnects(0),
      carrierHz(0),
      voiceProbability(0),
      decoderOn(false),
      decoderKind(dec::Kind::Cw),
      decoderRefusals(0) {}

Radio::Radio(std::unique_ptr<Source> source, std::unique_ptr<audio::AudioOutput> audio)
    : source_(std::move(source)),
      audio_(std::move(audio)),
      spectrum_(2048, 0.6),
      receiverDirty_(true),
      fftDirty_(false),
      flushAudio_(false),
      center_(0),
      running_(false),
      hideCentre_(true),
      retrySeconds_(kRetrySeconds),
      lastBlockAt_(0),
      sourceDown_(false),
      nextRetryAt_(0),
      reconnects_(0),
      jobsDropped_(0),
      decoderActive_(false),
      decoderIq_(false),
      decoderBoth_(false),
      savedRate_(0),
      savedFilter_(-1),
      savedCenterOnDial_(false),
      inputApplied_(false),
      dialAtCenter_(false),
      inputBandwidth_(0),
      decoderRefusals_(0),
      feedTime_(0),
      audioRsIn_(0),
      audioRsOut_(0),
      audioTime_(0),
      feedStatsAt_(0),
      clockTrim_(0),
      clockTrimAt_(0),
      replanInput_(false),
      decoderOn_(false),
      decoderWanted_(false),
      decoderDirty_(false),
      decoderReset_(false),
      decoderKind_(dec::Kind::Cw),
      clockOffset_(0),
      varaConfirmed_(false),
      adsbHasHome_(false),
      adsbLat_(0),
      adsbLon_(0),
      adsbCopiedAt_(0),
      tvCopiedAt_(0),
      decoderAudio_(false),
      decFifoOwner_(0),
      decPlaying_(false),
      centerOnDial_(false),
      upconverter_(0),
      ftxPending_(false),
      toneOn_(false),
      autoListening_(false),
      autoReady_(false),
      historyPos_(0),
      historyFill_(0),
      historyCenter_(0),
      historyRate_(0),
      replaying_(false),
      replayStop_(false),
      replayPos_(0),
      wav_(0),
      iqRec_(0),
      iqRecBytes_(0),
      iqRecRate_(0),
      wavFrames_(0) {}

Radio::~Radio() { stop(); }

double Radio::offset() const { return settings_.frequency - center_; }

bool Radio::start(const RadioSettings& s, std::string& error, bool keepTrying) {
    settings_ = s;
    if (!std::isfinite(settings_.frequency)) settings_.frequency = RadioSettings().frequency;
    settings_.frequency = std::max(24e3, std::min(dialTop(), settings_.frequency));
    std::string audioError;
    if (!audio_->open(48000, audioError)) {
        // No sound is not fatal: keep the radio running silently.
        audio_ = audio::AudioOutput::createNull();
        audio_->open(48000, audioError);
    }
    receiver_.reset(new dsp::Receiver(audio_->rate()));

    // Initial centre: a quarter span below the dial (DC spike off the signal).
    double rate = source_->sampleRate();
    if (!(rate > 0) || !std::isfinite(rate)) {
        error = "the source has no usable sample rate";
        return false;
    }
    // (a transceiver keeps its own dial: TUIRadio follows it, below)
    const bool transceiver = source_->audioSource();
    center_ = source_->tunable() && !transceiver ? settings_.frequency - rate / 4 : source_->centerFrequency();
    if (source_->tunable() && !transceiver && center_ <= 0) center_ = settings_.frequency + rate / 4;
    const double shift = source_->tunable() && !transceiver ? hardwareFrequency(center_) - center_ : 0;  // (D56)
    if (source_->tunable() && !transceiver) setDialCenter(center_);
    sourceDown_ = false;
    sourceStatus_.clear();
    if (!source_->start(error)) {
        // A stick or board that is not there yet (or not answering): the
        // program runs and keeps trying (watchLoop), every kRetrySeconds.
        if (!keepTrying || !source_->reconnectable()) return false;
        source_->stop();
        sourceDown_ = true;
        sourceStatus_ = printable(error, false, 200);
        nextRetryAt_ = steadySeconds() + retrySeconds_;
        error.clear();
    } else {
        applySourceSettings();
        center_ = source_->centerFrequency() - shift;
        if (transceiver && center_ > 0) settings_.frequency = center_;
    }
    lastBlockAt_ = steadySeconds();
    spectrum_.setSize(settings_.fftSize);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        applyReceiver();
    }
    running_ = true;
    thread_ = std::thread(&Radio::loop, this);
    decoderThread_ = std::thread(&Radio::decoderLoop, this);
    watchThread_ = std::thread(&Radio::watchLoop, this);
    return true;
}

// ------------------------------------------------------------ receiver link --

void Radio::applySourceSettings() {
    if (!source_->hasGainStages()) source_->setGain(settings_.gainDb);
    if (settings_.ppm != 0) source_->setPpm(settings_.ppm);
    if (settings_.biasTee) source_->setBiasTee(true);
    if (settings_.directSampling) source_->setDirectSampling(settings_.directSampling);
    if (!settings_.offsetTuning) source_->setOffsetTuning(false);
    if (settings_.rtlAgc) source_->setRtlAgc(true);
    applyStages();
}

// A receiver with gain stages takes its own gain (D35), not gainDb.
void Radio::applyStages() {
    if (!source_->hasGainStages()) return;
    if (settings_.stageAutoGain) {
        source_->setGain(kAutoGain);
    } else {
        const GainStages g = {settings_.stageLna, settings_.stageVga, settings_.stageAmp, 0};
        source_->setGainStages(g);
    }
    if (settings_.basebandFilterHz > 0) source_->setBasebandFilter(settings_.basebandFilterHz);
    if (settings_.dataMode && source_->audioSource()) source_->setRadioData(true);
}

bool Radio::reopenSource(std::string& error) {
    source_->stop();
    source_->queue().clear();
    if (source_->tunable() && !source_->audioSource() && center_ > 0) source_->setCenterFrequency(hardwareFrequency(center_));
    if (!source_->start(error)) {
        source_->stop();
        return false;
    }
    applySourceSettings();
    return true;
}

// Watches the samples: a source that sends nothing for kRetrySeconds (a
// stick unplugged, a USB error, a server gone) is reopened, and so is one
// that failed to start, every kRetrySeconds until it answers.  The dial,
// mode, filters and decoders are untouched: the radio carries on where it
// was.  The reopen holds mutex_ (tuning waits for it); an absent device
// fails at once, a present one opens in well under a second.
void Radio::watchLoop() {
    while (running_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(retrySeconds_ < 1 ? 20 : 250));
        if (!running_ || !source_->reconnectable()) continue;
        const double now = steadySeconds();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!sourceDown_) {
            if (now - lastBlockAt_.load() < retrySeconds_) continue;
            sourceDown_ = true;
            const std::string why = source_->lastError();
            sourceStatus_ = printable(why.empty() ? std::string("no samples from the receiver") : why, false, 200);
            nextRetryAt_ = now;  // the first attempt at once
        }
        if (now < nextRetryAt_) continue;
        std::string error;
        if (reopenSource(error)) {
            sourceDown_ = false;
            sourceStatus_.clear();
            ++reconnects_;
            lastBlockAt_ = steadySeconds();
            if (source_->tunable() && !source_->audioSource() && center_ > 0)
                center_ = source_->centerFrequency() - (hardwareFrequency(center_) - center_);  // (through the converter, D56)
            else
                center_ = source_->centerFrequency();
            receiverDirty_ = true;
        } else {
            sourceStatus_ = printable(error.empty() ? std::string("the receiver does not answer") : error, false, 200);
            nextRetryAt_ = steadySeconds() + retrySeconds_;
        }
    }
}

// The bins around DC that stand above the floor next to them are drawn at
// that floor.  The floor is the median of the bins from maxHz to 3 x maxHz
// on both sides; from the centre outwards, bins more than 3 dB above it are
// replaced until the first one that is not (at most maxHz each way), so a
// signal elsewhere is never touched.
void Radio::flattenCentre(std::vector<float>& db, double binHz, double maxHz) {
    const std::size_t n = db.size();
    if (n < 16 || !(binHz > 0)) return;
    const std::size_t c = n / 2;
    std::size_t w = static_cast<std::size_t>(maxHz / binHz);
    w = std::max<std::size_t>(2, std::min(w, n / 8));
    std::vector<float> around;
    for (std::size_t i = w; i <= 3 * w && i < c; ++i) {
        around.push_back(db[c - i]);
        if (c + i < n) around.push_back(db[c + i]);
    }
    if (around.empty()) return;
    std::nth_element(around.begin(), around.begin() + static_cast<long>(around.size() / 2), around.end());
    const float floorDb = around[around.size() / 2];
    if (db[c] <= floorDb + 3) return;  // no spike now
    db[c] = floorDb;
    for (std::size_t i = 1; i <= w; ++i) {
        bool any = false;
        if (c >= i && db[c - i] > floorDb + 3) {
            db[c - i] = floorDb;
            any = true;
        }
        if (c + i < n && db[c + i] > floorDb + 3) {
            db[c + i] = floorDb;
            any = true;
        }
        if (!any) break;
    }
}

bool Radio::switchSource(std::unique_ptr<Source> next, std::string& error) {
    if (!next) {
        error = "no receiver";
        return false;
    }
    const RadioSettings s = settings();
    const double rate = source_->sampleRate();
    stop();
    {
        // The decoder's input is planned again for the new receiver (what
        // was set on the old one is not given back to the new one).
        std::lock_guard<std::mutex> lock(mutex_);
        if (savedCenterOnDial_) centerOnDial_ = false;
        inputApplied_ = savedCenterOnDial_ = false;
        savedRate_ = 0;
        savedFilter_ = -1;
        inputBandwidth_ = 0;
        if (decoderWanted_) decoderDirty_ = true;
    }
    if (rate > 0) next->setSampleRate(std::max(rate, next->minSampleRate()));
    std::unique_ptr<Source> previous = std::move(source_);
    source_ = std::move(next);
    if (start(s, error, false)) return true;  // (a receiver that does not open: back to the previous one)
    stop();  // (whatever start() opened: the source, the sound)
    source_ = std::move(previous);
    std::string again;
    if (!start(s, again)) error += "; the previous receiver did not restart either: " + again;
    return false;
}

void Radio::stop() {
    stopReplay();
    running_ = false;
    if (watchThread_.joinable()) watchThread_.join();
    if (thread_.joinable()) thread_.join();
    jobReady_.notify_all();
    if (decoderThread_.joinable()) decoderThread_.join();
    stopRecording();
    stopBasebandRecording();
    stopTsRecording();
    if (source_) source_->stop();
    if (audio_) audio_->close();
}

// The settings' clean-up filters into a receiver configuration.
static void applyFilters(const RadioSettings& s, dsp::ReceiverConfig& c) {
    static const double kMix[] = {0, 0.5, 0.75, 0.9, 1.0};
    if (s.dataMode) {
        // DATA: the sound as it is for a decoder (no blanker, NR, notch, cleaner,
        // limiter, high-pass), SSB at least 3 kHz wide.
        c.noiseBlanker = c.noiseReduction = c.autoNotch = c.voiceCleaner = c.limiter = false;
        c.humFilterHz = 0;
        c.retuneMuteSeconds = 0;
        c.audioHighPass = false;
        if ((s.mode == dsp::Mode::USB || s.mode == dsp::Mode::LSB) && c.bandwidthHz < 3000) c.bandwidthHz = 3000;
        return;
    }
    c.noiseBlanker = s.noiseBlanker;
    c.noiseReduction = s.noiseReduction > 0;
    c.noiseReductionLevel = std::max(1, std::min(3, s.noiseReduction));
    c.humFilterHz = s.humFilterHz;
    c.autoNotch = s.autoNotch;
    c.voiceCleaner = s.voiceCleaner > 0;
    c.voiceCleanerMix = kMix[std::max(0, std::min(4, s.voiceCleaner))];
    c.limiter = s.limiter;
    c.retuneMuteSeconds = s.limiter ? 0.25 : 0;
}

void Radio::setFilters(const RadioSettings& f) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.noiseBlanker = f.noiseBlanker;
    settings_.noiseReduction = f.noiseReduction;
    settings_.humFilterHz = f.humFilterHz;
    settings_.autoNotch = f.autoNotch;
    settings_.voiceCleaner = f.voiceCleaner;
    settings_.limiter = f.limiter;
    receiverDirty_ = true;
}

void Radio::applyReceiver() {
    dsp::ReceiverConfig c;
    c.sampleRate = source_->sampleRate();
    c.offsetHz = offset() - settings_.decoderShift;
    c.mode = settings_.mode;
    c.bandwidthHz = settings_.bandwidth;
    c.stereo = settings_.stereo;
    c.deemphasisUs = settings_.deemphasisUs;
    c.squelchDb = settings_.squelchDb;
    c.volume = settings_.muted ? 0 : settings_.volume;
    c.rds = settings_.rds;
    c.audioHighPass = settings_.audioHighPass;
    c.audioLowPass = settings_.audioLowPass;
    applyFilters(settings_, c);   // (after the bandwidth and high-pass: DATA overrides them)
    if (source_->audioSource()) {
        // A transceiver's sound (made analytic, the dial at 0 Hz): its real
        // part as it is; the mode is the radio's own (setMode).
        c.offsetHz = 0;
        c.mode = dsp::Mode::DSB;
        c.bandwidthHz = 20000;
        c.stereo = false;
    }
    receiver_->configure(c);
    receiverDirty_ = false;
}

void Radio::tune(double hz) {
    std::lock_guard<std::mutex> lock(mutex_);
    tuneLocked(hz);
}

void Radio::tuneLocked(double hz) {
    hz = std::max(24e3, std::min(dialTop(), hz));
    if (!source_->tunable()) {
        // A recording: only inside its span.
        double half = source_->sampleRate() / 2 * 0.95;
        hz = std::max(center_ - half, std::min(center_ + half, hz));
    }
    settings_.frequency = hz;
    dialAtCenter_ = false;
    if (source_->audioSource()) {  // a transceiver: its dial is the centre
        center_ = hz;
        source_->setCenterFrequency(hz);
        receiverDirty_ = true;
        decoderReset_ = true;
        return;
    }
    double rate = source_->sampleRate();
    // The stick moves when the dial leaves its view; with an IQ decoder on,
    // when the decoder's band would no longer fit beside the centre (6h R6h.5).
    const double room = std::max(0.0, rate * 0.45 - inputBandwidth_ / 2);
    const bool move = centerOnDial_ ? std::fabs(hz - center_) > 1 : std::fabs(hz - center_) > std::min(rate * 0.4, room);
    if (source_->tunable() && move) {
        center_ = centerOnDial_ ? hz : hz - rate / 4;
        if (center_ < 0) center_ = hz + rate / 4;
        setDialCenter(center_);
        flushAudio_ = true;
    }
    receiverDirty_ = true;
    decoderReset_ = true;  // a new signal: the decoder starts again
}

void Radio::tuneCenter(double hz) {
    std::lock_guard<std::mutex> lock(mutex_);
    hz = std::max(24e3, std::min(dialTop(), hz));
    if (!source_->tunable()) return;  // (a recording: its centre is its own)
    settings_.frequency = hz;
    dialAtCenter_ = true;
    setDialCenter(hz);
    flushAudio_ = true;
    receiverDirty_ = true;
    decoderReset_ = true;
}

void Radio::setIqTap(std::function<void(const std::uint8_t*, std::size_t, double)> tap) {
    std::lock_guard<std::mutex> lock(tapMutex_);
    tap_ = tap;
}

void Radio::nudge(double hz) {
    const bool wasReset = [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        return decoderReset_;
    }();
    tune(hz);
    std::lock_guard<std::mutex> lock(mutex_);
    decoderReset_ = wasReset;  // (a reset already asked for stays asked for)
}

void Radio::setMode(dsp::Mode m) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (source_->audioSource()) {  // (the radio demodulates; a mode change ends its data mode)
        source_->setRadioMode(dsp::modeName(m));
        if (settings_.dataMode) source_->setRadioData(true);
    }
    settings_.mode = m;
    settings_.bandwidth = 0;
    receiverDirty_ = true;
    flushAudio_ = true;
}

#define RADIO_SETTER(name, type, field)        \
    void Radio::name(type v) {                 \
        std::lock_guard<std::mutex> lock(mutex_); \
        settings_.field = v;                   \
        receiverDirty_ = true;                 \
    }
RADIO_SETTER(setBandwidth, double, bandwidth)
RADIO_SETTER(setVolume, double, volume)
RADIO_SETTER(setSquelch, double, squelchDb)
RADIO_SETTER(setStereo, bool, stereo)
RADIO_SETTER(setDeemphasis, double, deemphasisUs)
RADIO_SETTER(setMuted, bool, muted)
#undef RADIO_SETTER

void Radio::setGain(double dB) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (source_->hasGainStages()) {
        // One figure (the control bar, G / g) split over the stages.
        settings_.stageAutoGain = isAutoGain(dB);
        source_->setGain(dB);
        if (!isAutoGain(dB)) {
            const GainStages g = source_->gainStages();
            settings_.stageLna = g.lna;
            settings_.stageVga = g.vga;
            settings_.stageAmp = g.amp;
        }
        return;
    }
    settings_.gainDb = dB;
    source_->setGain(dB);
}

bool Radio::hasGainStages() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return source_->hasGainStages();
}

void Radio::setGainStages(const GainStages& g) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.stageLna = g.lna;
    settings_.stageVga = g.vga;
    settings_.stageAmp = g.amp;
    settings_.stageAutoGain = false;
    source_->setGainStages(g);
}

GainStages Radio::gainStages() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return source_->gainStages();
}

GainStageLimits Radio::gainStageLimits() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return source_->gainStageLimits();
}

void Radio::setStageAutoGain(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.stageAutoGain = on;
    if (on) {
        source_->setGain(kAutoGain);
    } else {
        // Back to manual where the control left the board (no jump).
        const GainStages g = source_->gainStages();
        settings_.stageLna = g.lna;
        settings_.stageVga = g.vga;
        settings_.stageAmp = g.amp;
        source_->setGainStages(g);
    }
}

void Radio::setBasebandFilter(double hz) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.basebandFilterHz = hz > 0 ? hz : 0;
    source_->setBasebandFilter(settings_.basebandFilterHz);
}

std::vector<double> Radio::basebandFilters() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return source_->basebandFilters();
}

double Radio::currentGainDb() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!source_->hasGainStages()) return settings_.gainDb;
    return settings_.stageAutoGain ? kAutoGain : source_->gainStages().total();
}

void Radio::setPpm(double ppm) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.ppm = ppm;
    source_->setPpm(ppm);
}

bool Radio::setBiasTee(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.biasTee = on;
    return source_->setBiasTee(on);
}

double Radio::userSampleRate() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return savedRate_ > 0 ? savedRate_ : source_->sampleRate();
}

bool Radio::setSampleRate(double hz) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!(hz > 0) || !source_->setSampleRate(hz)) return false;
    if (savedRate_ > 0) savedRate_ = hz;  // (the rate to come back to, not the one before)
    // The dial a quarter span above the centre again, at the new rate (or on
    // it, for a decoder that wants the stick centred: DAB, ADS-B).
    if (source_->tunable()) {
        center_ = settings_.frequency - (centerOnDial_ ? 0 : source_->sampleRate() / 4);
        if (center_ <= 0) center_ = settings_.frequency + source_->sampleRate() / 4;
        setDialCenter(center_);
    }
    receiverDirty_ = true;
    return true;
}

void Radio::setDirectSampling(int mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.directSampling = std::max(0, std::min(2, mode));
    source_->setDirectSampling(settings_.directSampling);
}

void Radio::setOffsetTuning(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.offsetTuning = on;
    source_->setOffsetTuning(on);
}

void Radio::setRtlAgc(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.rtlAgc = on;
    source_->setRtlAgc(on);
}

void Radio::setIqCorrection(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.iqCorrection = on;
}

void Radio::setInvertIq(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.invertIq = on;
}

void Radio::setRds(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.rds = on;
    receiverDirty_ = true;
}

void Radio::setDataMode(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.dataMode = on;
    savedData_ = -1;  // (by hand: kept when the decoder stops)
    if (source_->audioSource()) source_->setRadioData(on);
    receiverDirty_ = true;
}

void Radio::setAudioHighPass(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.audioHighPass = on;
    receiverDirty_ = true;
}

void Radio::setAudioLowPass(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.audioLowPass = on;
    receiverDirty_ = true;
}

void Radio::setFftSize(int n) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.fftSize = n;
    fftDirty_ = true;
}

RadioSettings Radio::settings() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return settings_;
}

void Radio::snapshot(Snapshot& out) const {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        out = snap_;
        // The decoder as chosen, now: the receiver loop copies it into snap_ only while samples
        // flow, so with no receiver (or before it starts) the panel showed the previous kind
        // (CW, the default) and the menu no check.
        if (out.decoderKind != decoderKind_) out.decoder = dec::Status();
        out.decoderKind = decoderKind_;
        out.decoderOn = decoderDirty_ ? decoderWanted_ : decoderOn_;
        out.decoderRefused = decoderRefused_;
        out.decoderRefusals = decoderRefusals_;
        out.feed = feedStats_;
        out.sourceDown = sourceDown_;
        out.sourceStatus = sourceStatus_;
        if (!dspEnabled_) {  // (the server: the DSP loop publishes nothing, the source is the truth)
            out.centerHz = center_;
            out.sampleRate = source_->sampleRate();
        }
        out.retryIn = sourceDown_ ? std::max(0.0, nextRetryAt_ - steadySeconds()) : 0;
        out.reconnects = reconnects_;
    }
    // Text from the air: shown on the terminal and printed by --headless.
    out.rds.ps = printable(out.rds.ps, false, 64);
    out.rds.radioText = printable(out.rds.radioText, false, 256);
    out.rds.ptyName = printable(out.rds.ptyName, false, 64);
    out.rds.clock = printable(out.rds.clock, false, 64);
    out.decoder.mode = printable(out.decoder.mode, false, 128);
    out.decoder.info = printable(out.decoder.info, false, 512);
}

std::string Radio::sourceName() const { return printable(source_->name(), false, 160); }
std::string Radio::sourceAdvice() const { return printable(source_->advice(), false, kMaxAdviceChars); }
std::string Radio::audioName() const { return audio_->name(); }
std::vector<double> Radio::gains() const { return source_->gains(); }

std::string Radio::sourceId() const { return source_->deviceId(); }
bool Radio::hasTuner() const { return source_->hasTuner(); }
bool Radio::startTuner() { return source_->startTuner(); }
int Radio::tunerState() const { return source_->tunerState(); }
std::vector<double> Radio::scopeSpans() const { return source_->scopeSpans(); }
double Radio::scopeSpan() const { return source_->scopeSpan(); }
bool Radio::setScopeSpan(double hz) { return source_->setScopeSpan(hz); }

double Radio::maxFrequency() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dialTop();
}
std::vector<Source::RateRange> Radio::sampleRateRanges() const { return source_->sampleRateRanges(); }
bool Radio::tunable() const { return source_->tunable(); }
bool Radio::transceiver() const { return source_->audioSource(); }

// ----------------------------------------------------------------- decoders --

void Radio::setDecoder(bool on, dec::Kind kind, std::function<void(dec::Decoder&)> setup) {
    std::lock_guard<std::mutex> lock(mutex_);
    decoderWanted_ = on;
    decoderKind_ = kind;
    decoderSetup_ = setup;
    // IQ or the receiver's sound: as the decoder declares (D48); SpeedX gets
    // both, its profile chooses.
    decoderIq_ = dec::inputFor(kind, settings_.frequency).iq || kind == dec::Kind::SpeedX;
    if (on) decoderRefused_.clear();
    decoderBoth_ = kind == dec::Kind::SpeedX;
    adsb_.reset();
    gnss_.reset();
    signals_ = SignalViews();
    blePackets_.clear();
    video_.reset();
    tv_.reset();
    decoderAudio_ = on && dec::hasOwnSound(kind);   // (its own sound replaces the receiver's)
    decoderActive_ = on;
    services_.clear();
    flushAudio_ = true;
    decoderDirty_ = true;
}

void Radio::setDecoderShift(double hz) {
    std::lock_guard<std::mutex> lock(mutex_);
    settings_.decoderShift = hz;
    receiverDirty_ = true;
}

void Radio::setClockOffset(double pcMinusTrue) {
    std::lock_guard<std::mutex> lock(mutex_);
    clockOffset_ = pcMinusTrue;
}

void Radio::setLocator(const std::string& grid) {
    std::lock_guard<std::mutex> lock(mutex_);
    locator_ = grid;
    double lat, lon;
    if (dec::Locator::toLatLon(grid, lat, lon)) heard_.setHomeLatLon(lat, lon);
    decoderReset_ = true;  // the decoder gets it at its next setup
}

bool Radio::takeFtxTimings(std::string& proto, std::vector<double>& dts) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ftxPending_) return false;
    ftxPending_ = false;
    proto = ftxProto_;
    dts.swap(ftxDts_);
    ftxDts_.clear();
    return true;
}

std::vector<Radio::HeardSpot> Radio::heardSpots(double now, double windowSeconds, const std::string& proto) const {
    std::vector<HeardSpot> out;
    std::map<std::string, size_t> at;  // call -> index in out
    std::lock_guard<std::mutex> lock(mutex_);
    const std::deque<dec::HeardEntry>& log = heard_.log();
    for (size_t i = 0; i < log.size(); ++i) {
        const dec::HeardEntry& e = log[i];
        if (e.t < now - windowSeconds || e.t > now + 60 || (!proto.empty() && e.proto != proto) || e.call.empty()) continue;
        const std::string grid = e.grid.empty() ? heard_.gridOf(e.call) : e.grid;
        double lat = 0, lon = 0;
        if (grid.empty() || !dec::Locator::toLatLon(grid, lat, lon)) continue;
        HeardSpot s;
        s.call = printable(e.call, false, 16);  // (from the air)
        s.grid = printable(grid, false, 8);
        s.band = e.band;
        s.proto = e.proto;
        s.lat = lat;
        s.lon = lon;
        s.t = e.t;
        s.snr = e.snr;
        std::map<std::string, size_t>::iterator k = at.find(e.call);
        if (k == at.end()) {
            at[e.call] = out.size();
            out.push_back(s);
        } else if (e.t >= out[k->second].t) {
            out[k->second] = s;
        }
    }
    return out;
}

std::vector<dec::HeardActivity> Radio::heardActivity(double now, double windowSeconds, const std::string& proto,
                                                     const std::string& band) const {
    std::vector<dec::HeardActivity> v;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        v = heard_.activity(now, windowSeconds, proto, band);
    }
    for (size_t i = 0; i < v.size(); ++i) {  // (from the air)
        v[i].call = printable(v[i].call, false, 16);
        v[i].grid = printable(v[i].grid, false, 8);
    }
    return v;
}

bool Radio::heardHome(double& lat, double& lon) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return heard_.home(lat, lon);
}

std::string Radio::heardText(double now, double windowSeconds, bool details) const {
    std::string text;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        text = heard_.text(now, windowSeconds, details);
    }
    return printable(text, true);  // (callsigns and grids decoded from the air)
}

// The converter in front of the receiver (D56, §6m): an HF upconverter
// (offset > 0) below kUpconverterTopHz; an LNB (offset < 0, -LO) above its LO.
double Radio::hardwareFrequency(double dial) const {
    if (upconverter_ > 0) return dial < kUpconverterTopHz ? dial + upconverter_ : dial;
    if (upconverter_ < 0) return dial > -upconverter_ ? dial + upconverter_ : dial;
    return dial;
}

// The receiver tuned so that the dial frequency `dialCenter` is the span's
// centre (through the converter); center_ the dial frequency it reached.
void Radio::setDialCenter(double dialCenter) {
    const double shift = hardwareFrequency(dialCenter) - dialCenter;
    source_->setCenterFrequency(dialCenter + shift);
    center_ = source_->centerFrequency() - shift;
}

double Radio::dialTop() const {
    return source_->maxFrequency() + (upconverter_ < 0 ? -upconverter_ : 0);
}

void Radio::setCenterOnDial(bool on) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        centerOnDial_ = on;
        if (source_ && inputApplied_ && inputBandwidth_ > 0) applyDecoderFilter();
    }
    tune(settings().frequency);
}

void Radio::setUpconverter(double offsetHz) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        upconverter_ = std::isfinite(offsetHz) && offsetHz >= -kMaxLnbHz && offsetHz <= kMaxUpconverterHz ? offsetHz : 0;
        if (!receiver_) return;  // before start(): start() tunes through it (a saved QO-100 dial kept)
        if (source_->tunable()) center_ = kForceRetune;  // (a recording: its centre is its own)
    }
    tune(settings().frequency);
}

void Radio::setDecoderSetup(std::function<void(dec::Decoder&)> setup) {
    std::lock_guard<std::mutex> lock(mutex_);
    decoderSetup_ = setup;
}

std::shared_ptr<const dec::vara::VaraView> Radio::varaView() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ && decoderKind_ == dec::Kind::Vara ? varaView_ : std::shared_ptr<const dec::vara::VaraView>();
}

std::shared_ptr<const dec::Decoder::VideoFrame> Radio::videoFrame() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ && dec::isTvKind(decoderKind_) ? video_
                                                                                                   : std::shared_ptr<const dec::Decoder::VideoFrame>();
}

std::shared_ptr<const dec::TvInfo> Radio::tvInfo() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ && dec::isTvKind(decoderKind_) ? tv_ : std::shared_ptr<const dec::TvInfo>();
}

bool Radio::varaConfirmed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ && decoderKind_ == dec::Kind::Vara && varaConfirmed_;
}

std::shared_ptr<const std::vector<dec::AdsbAircraft> > Radio::adsbAircraft() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ && decoderKind_ == dec::Kind::Adsb ? adsb_ : std::shared_ptr<const std::vector<dec::AdsbAircraft> >();
}

std::shared_ptr<const gnss::View> Radio::gnssView() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ && decoderKind_ == dec::Kind::Gnss ? gnss_ : std::shared_ptr<const gnss::View>();
}

SignalViews Radio::signalViews() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ ? signals_ : SignalViews();
}

std::shared_ptr<const gnss::StoreData> Radio::gnssStore() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return gnssStore_;
}

std::shared_ptr<const dec::Js8View> Radio::js8View() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ && decoderKind_ == dec::Kind::Js8 ? js8_ : std::shared_ptr<const dec::Js8View>();
}

double Radio::adsbMessageRate() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return decoderOn_ && decoderKind_ == dec::Kind::Adsb ? adsbRate_ : 0;
}

bool Radio::adsbHome(double& lat, double& lon) const {
    std::lock_guard<std::mutex> lock(mutex_);
    lat = adsbLat_;
    lon = adsbLon_;
    return decoderOn_ && decoderKind_ == dec::Kind::Adsb && adsbHasHome_;
}

void Radio::decoderCommand(std::function<void(dec::Decoder&)> command) {
    std::lock_guard<std::mutex> lock(mutex_);
    commands_.push_back(command);
}

std::vector<dec::Service> Radio::decoderServices() const {
    std::vector<dec::Service> v;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        v = services_;
    }
    for (size_t i = 0; i < v.size(); ++i) {  // DAB/DRM labels: text from the air
        v[i].label = printable(v[i].label, false, 128);
        v[i].detail = printable(v[i].detail, false, 256);
    }
    return v;
}

void Radio::takeDecoderImages(std::vector<dec::Decoder::EncodedImage>& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out.insert(out.end(), images_.begin(), images_.end());
    images_.clear();
}

void Radio::resetDecoder() {
    std::lock_guard<std::mutex> lock(mutex_);
    decoderReset_ = true;
}

void Radio::takeDecoderText(std::string& out, std::string* raw) {
    std::string text;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        text.swap(decText_);
    }
    out += printable(text, true);  // decoded from the air: line breaks only
    if (raw) *raw += text;
}

void Radio::takeDecoderLines(std::vector<dec::PictureLine>& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out.insert(out.end(), decLines_.begin(), decLines_.end());
    decLines_.clear();
}

void Radio::takeDecoderColumns(std::vector<std::vector<float> >& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out.insert(out.end(), decColumns_.begin(), decColumns_.end());
    decColumns_.clear();
}

// ---------------------------------------------------------------- recording --

namespace {

void put16(FILE* f, unsigned v) {
    std::fputc(static_cast<int>(v & 0xFF), f);
    std::fputc(static_cast<int>((v >> 8) & 0xFF), f);
}
void put32(FILE* f, unsigned long v) {
    put16(f, static_cast<unsigned>(v & 0xFFFF));
    put16(f, static_cast<unsigned>((v >> 16) & 0xFFFF));
}

// 44-byte header of a 16-bit stereo PCM WAV with `frames` frames.
void wavHeader(FILE* f, int rate, unsigned long frames) {
    unsigned long data = frames * 4;
    std::fwrite("RIFF", 1, 4, f);
    put32(f, 36 + data);
    std::fwrite("WAVEfmt ", 1, 8, f);
    put32(f, 16);
    put16(f, 1);  // PCM
    put16(f, 2);  // channels
    put32(f, static_cast<unsigned long>(rate));
    put32(f, static_cast<unsigned long>(rate) * 4);
    put16(f, 4);
    put16(f, 16);
    std::fwrite("data", 1, 4, f);
    put32(f, data);
}

}  // namespace

bool Radio::startRecording(const std::string& path, std::string& error, bool numbered, std::string* used) {
    if (recording()) return true;
    // Opened before taking mutex_ (the DSP thread needs it every block).
    // numbered: path is a base name; a new file path.wav, path-2.wav ...
    // (never over another file).  Otherwise path is the user's own (--wav):
    // a regular file, truncated, never through a link, never a FIFO.
    std::string name = path;
    std::FILE* f = numbered ? createNumberedFile(path, ".wav", name) : openForWriting(path);
    if (!f) {
        error = "cannot create " + name + ": " + std::strerror(errno);
        return false;
    }
    if (used) *used = name;
    std::lock_guard<std::mutex> lock(mutex_);
    if (wav_) {  // started meanwhile
        std::fclose(f);
        return true;
    }
    wav_ = f;
    wavFrames_ = 0;
    wavHeader(wav_, audio_->rate(), 0);  // sizes fixed when it ends
    return true;
}

bool Radio::startBasebandRecording(const std::string& path, std::string& error, bool numbered, std::string* used) {
    if (basebandRecording()) return true;
    std::string name = path;
    std::FILE* f = numbered ? createNumberedFile(path, ".cu8", name) : openForWriting(path);
    if (!f) {
        error = "cannot create " + name + ": " + std::strerror(errno);
        return false;
    }
    if (used) *used = name;
    std::lock_guard<std::mutex> lock(mutex_);
    if (iqRec_) {
        std::fclose(f);
        return true;
    }
    iqRec_ = f;
    iqRecBytes_ = 0;
    iqRecRate_ = source_->sampleRate();
    return true;
}

bool Radio::startTsRecording(const std::string& path, std::string& error, bool numbered, std::string* used) {
    if (tsRecording()) return true;
    std::string name = path;
    std::FILE* f = numbered ? createNumberedFile(path, ".ts", name) : openForWriting(path);
    if (!f) {
        error = "cannot create " + name + ": " + std::strerror(errno);
        return false;
    }
    if (used) *used = name;
    std::lock_guard<std::mutex> lock(mutex_);
    if (tsRec_) {
        std::fclose(f);
        return true;
    }
    tsRec_ = f;
    tsRecBytes_ = 0;
    return true;
}

void Radio::stopTsRecording() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (tsRec_) std::fclose(tsRec_);
    tsRec_ = nullptr;
}

bool Radio::tsRecording() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return tsRec_ != nullptr;
}

double Radio::tsRecordedMegabytes() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<double>(tsRecBytes_) / 1e6;
}

void Radio::stopBasebandRecording() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (iqRec_) std::fclose(iqRec_);
    iqRec_ = 0;
}

bool Radio::basebandRecording() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return iqRec_ != 0;
}

double Radio::basebandSeconds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return iqRecRate_ > 0 ? static_cast<double>(iqRecBytes_) / (2 * iqRecRate_) : 0;
}

void Radio::stopRecording() {
    std::lock_guard<std::mutex> lock(mutex_);
    finishWav();
}

void Radio::finishWav() {
    if (!wav_) return;
    std::fseek(wav_, 0, SEEK_SET);
    wavHeader(wav_, audio_->rate(), wavFrames_);
    std::fclose(wav_);
    wav_ = 0;
}

bool Radio::recording() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return wav_ != 0;
}

double Radio::recordedSeconds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<double>(wavFrames_) / audio_->rate();
}

void Radio::writeWav(const std::vector<float>& audio) {
    if (!wav_) return;
    // A RIFF file holds at most 4 GiB: the recording ends there (about 6
    // hours at 48 kHz) instead of writing sizes that wrap around.
    const unsigned long kMaxFrames = (0xFFFFFFFFul - 36ul) / 4ul;
    const size_t frames = audio.size() / 2;
    if (wavFrames_ + frames > kMaxFrames) {
        finishWav();
        return;
    }
    for (size_t i = 0; i < 2 * frames; ++i) {
        float v = audio[i] * 32767.0f;
        int s = !(v == v) ? 0 : v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : static_cast<int>(v));  // (NaN: 0)
        put16(wav_, static_cast<unsigned>(s) & 0xFFFF);
    }
    wavFrames_ += frames;
    if (std::ferror(wav_)) finishWav();  // disk full: stop, keep what was written
}

// ------------------------------------------------------------ audio panel --

void Radio::tapAudio(const float* stereo, std::size_t frames) {
    {
        std::lock_guard<std::mutex> lock(audioTapMutex_);
        audioTap_.push(stereo, frames, audio_->rate());
    }
    if (toneOn_) {   // (its own lock: the FFT does not hold up the audio panel)
        const double now = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        std::lock_guard<std::mutex> lock(toneMutex_);
        tone_.push(stereo, frames, audio_->rate(), now);
    }
}

void Radio::setToneWaterfall(bool on, double topHz) {
    std::lock_guard<std::mutex> lock(toneMutex_);
    tone_.setTopHz(topHz);
    if (on != toneOn_) tone_.reset();
    toneOn_ = on;
}

void Radio::takeToneRows(std::vector<dsp::ToneRow>& out) {
    std::lock_guard<std::mutex> lock(toneMutex_);
    tone_.take(out);
}

void Radio::keepToneDecode(const ToneDecode& d) {
    toneDecodes_.push_back(d);
    while (toneDecodes_.size() > kMaxToneDecodes) toneDecodes_.pop_front();
}

void Radio::takeBlePackets(std::vector<dec::BlePacket>& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out.assign(blePackets_.begin(), blePackets_.end());
    blePackets_.clear();
}

void Radio::injectToneDecode(const ToneDecode& d) {
    std::lock_guard<std::mutex> lock(mutex_);
    keepToneDecode(d);
}

void Radio::takeToneDecodes(std::vector<ToneDecode>& out) {
    std::deque<ToneDecode> got;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        got.swap(toneDecodes_);
    }
    for (size_t i = 0; i < got.size(); ++i) out.push_back(safeToneDecode(got[i]));   // decoded from the air
}

const double Radio::kToneIqSeconds = 0.25;
const double Radio::kToneIqAverageSeconds = 0.01;

void Radio::toneIq(double toneHz, double baud, std::vector<std::complex<float> >& out) const {
    out.clear();
    const double queued = audio_ ? audio_->queuedSeconds() : 0;
    std::vector<float> mono;
    unsigned long long first = 0;
    double rate = 0;
    {
        std::lock_guard<std::mutex> lock(audioTapMutex_);
        rate = audioTap_.frames() ? audioTap_.rate() : 0;
        if (!(rate > 0)) return;
        audioTap_.recent(static_cast<int>(kToneIqSeconds * rate), queued, mono, first);
    }
    const double average = baud > 0 && std::isfinite(baud) ? rate / baud : kToneIqAverageSeconds * rate;
    dsp::toneConstellation(mono.empty() ? 0 : &mono[0], mono.size(), first, rate, toneHz, average, out);
}

void Radio::audioView(int fftSize, int scopeSamples, AudioView& out) const {
    const double queued = audio_ ? audio_->queuedSeconds() : 0;
    std::lock_guard<std::mutex> lock(audioTapMutex_);
    out.rate = audioTap_.frames() ? audioTap_.rate() : 0;
    if (!out.rate) {
        out.spectrum.clear();
        out.scope.clear();
        out.levels = dsp::AudioLevels();
        return;
    }
    audioTap_.spectrum(fftSize, queued, out.spectrum);
    audioTap_.waveform(scopeSamples, queued, out.scope);
    out.levels = audioTap_.levels(0.05, queued);
}

// ---------------------------------------------------------- AUTO, monitor --

void Radio::startAuto() {
    double dial = settings().frequency;
    std::lock_guard<std::mutex> al(analysisMutex_);
    auto_.reset();
    if (auto_.begin(dial)) {  // decided by the frequency alone
        autoListening_ = false;
        autoReady_ = true;
    } else {
        autoListening_ = true;
        autoReady_ = false;
    }
}

bool Radio::autoListening() const {
    std::lock_guard<std::mutex> al(analysisMutex_);
    return autoListening_;
}

bool Radio::takeAutoResult(dsp::AutoResult& out) {
    std::lock_guard<std::mutex> al(analysisMutex_);
    if (!autoReady_) return false;
    autoReady_ = false;
    out = auto_.result();
    return true;
}

int Radio::monitorAdd(double centreHz, double widthHz, const std::string& mode, const std::string& name) {
    // The name may be an RDS name or a label, and ends up in the monitor's
    // CSV: no separators, no formula (csvText).
    const std::string safeName = csvText(name), safeMode = csvText(mode);
    std::lock_guard<std::mutex> al(analysisMutex_);
    return monitor_.add(centreHz, widthHz, safeMode, safeName, false);
}

void Radio::monitorRemove(int index) {
    std::lock_guard<std::mutex> al(analysisMutex_);
    monitor_.remove(index);
}

int Radio::monitorCount() const {
    std::lock_guard<std::mutex> al(analysisMutex_);
    return monitor_.count();
}

dsp::MonitorStats Radio::monitorStats(int index) const {
    std::lock_guard<std::mutex> al(analysisMutex_);
    return monitor_.stats(index);
}

double Radio::monitorCentre(int index) const {
    std::lock_guard<std::mutex> al(analysisMutex_);
    return monitor_.centreHz(index);
}

double Radio::monitorWidth(int index) const {
    std::lock_guard<std::mutex> al(analysisMutex_);
    return monitor_.widthHz(index);
}

std::string Radio::monitorName(int index) const {
    std::lock_guard<std::mutex> al(analysisMutex_);
    return printable(monitor_.name(index));
}

std::string Radio::monitorCsv(double unixAtZero) const {
    std::lock_guard<std::mutex> al(analysisMutex_);
    return monitor_.csv(unixAtZero);
}

bool Radio::monitorFollowing(int index) const {
    std::lock_guard<std::mutex> al(analysisMutex_);
    return monitor_.follow(index);
}

void Radio::monitorFollow(int index, bool on) {
    std::lock_guard<std::mutex> al(analysisMutex_);
    monitor_.setFollow(index, on);
}

// -------------------------------------------------------------------- replay --

bool Radio::saveIq(const std::string& path, std::string& error) {
    std::vector<std::uint8_t> bytes;
    {
        std::lock_guard<std::mutex> hl(historyMutex_);
        if (historyFill_ == 0) {
            error = "nothing received yet";
            return false;
        }
        const size_t cap = history_.size(), start = (historyPos_ + cap - historyFill_) % cap;
        bytes.resize(historyFill_);
        for (size_t i = 0; i < historyFill_; ++i) bytes[i] = history_[(start + i) % cap];
    }
    FILE* f = createNewFile(path);  // a new file (never over another, never through a link)
    if (!f) {
        error = "cannot create " + path + ": " + std::strerror(errno);
        return false;
    }
    bool ok = std::fwrite(&bytes[0], 1, bytes.size(), f) == bytes.size();
    ok = std::fclose(f) == 0 && ok;
    if (!ok) error = "cannot write " + path;
    return ok;
}

bool Radio::startReplay(std::string& error) {
    stopReplay();
    std::vector<std::uint8_t> bytes;
    double center, rate;
    {
        std::lock_guard<std::mutex> hl(historyMutex_);
        if (historyFill_ < static_cast<size_t>(historyRate_)) {  // at least half a second
            error = "not enough received yet to replay";
            return false;
        }
        const size_t cap = history_.size(), start = (historyPos_ + cap - historyFill_) % cap;
        bytes.resize(historyFill_);
        for (size_t i = 0; i < historyFill_; ++i) bytes[i] = history_[(start + i) % cap];
        center = historyCenter_;
        rate = historyRate_;
    }
    replayStop_ = false;
    replaying_ = true;
    audio_->flush();
    replayThread_ = std::thread(&Radio::replayLoop, this, bytes, center, rate);
    return true;
}

void Radio::stopReplay() {
    replayStop_ = true;
    if (replayThread_.joinable()) replayThread_.join();
    if (replaying_) audio_->flush();
    replaying_ = false;
}

double Radio::replayPosition() const { return replayPos_; }

// Plays the history through its own receiver, in real time, following the
// dial and mode (offset from the history's centre).
void Radio::replayLoop(std::vector<std::uint8_t> bytes, double center, double rate) {
    dsp::Receiver rx(audio_->rate());
    std::vector<dsp::Complex> iq;
    std::vector<float> sound;
    if (!(rate > 0)) {
        replaying_ = false;
        return;
    }
    const size_t chunk = std::max<size_t>(2, static_cast<size_t>(rate * 2 * 0.02));  // 20 ms of bytes (never 0)
    dsp::DcBlocker dc(rate);  // (the history is raw bytes: its DC offset too)
    typedef std::chrono::steady_clock Clock;
    Clock::time_point begin = Clock::now();
    for (size_t at = 0; at < bytes.size() && !replayStop_; at += chunk) {
        RadioSettings st = settings();
        dsp::ReceiverConfig c;
        c.sampleRate = rate;
        c.offsetHz = st.frequency - center - st.decoderShift;
        c.mode = st.mode;
        c.bandwidthHz = st.bandwidth;
        c.stereo = st.stereo;
        c.deemphasisUs = st.deemphasisUs;
        c.squelchDb = st.squelchDb;
        c.volume = st.muted ? 0 : st.volume;
        applyFilters(st, c);
        rx.configure(c);
        const size_t n = std::min(chunk, bytes.size() - at) & ~static_cast<size_t>(1);
        if (n == 0) break;
        dsp::convertU8(&bytes[at], n, iq);
        if (!iq.empty()) dc.process(&iq[0], iq.size(), center);
        sound.clear();
        if (!iq.empty()) rx.process(&iq[0], iq.size(), sound);
        if (!sound.empty()) {
            audio_->write(&sound[0], sound.size() / 2);
            tapAudio(&sound[0], sound.size() / 2);
        }
        replayPos_ = static_cast<double>(at) / (2 * rate);
        // Real time: sleep until this chunk is due.
        std::this_thread::sleep_until(begin + std::chrono::microseconds(static_cast<long long>((at + n) / (2 * rate) * 1e6)));
    }
    replaying_ = false;
}

// ------------------------------------------------ decoder input (D48-D50) --

// The receiver set for the decoder's input (mutex_ held): the rate (never
// lowered; raised to the exact rate or the next one up), the baseband filter,
// the centre.  A receiver that cannot reach the need: the decoder is not
// started and decoderRefused_ says why (spec 6h R6h.2-R6h.5, R6h.8).
void Radio::applyDecoderInput() {
    if (!decoder_ || !source_) return;
    dec::InputSpec spec = decoder_->input(settings_.frequency);
    // A receiver too slow for all of it: less, when the decoder can do with
    // it (LTE on an RTL-SDR, D75).
    while (spec.iq && !planRate(spec, source_->sampleRateRanges(), source_->sampleRate()).ok && decoder_->narrower())
        spec = decoder_->input(settings_.frequency);
    if (!spec.iq) {
        applyAudioDecoderInput(spec);
        return;
    }
    // A fixed channel above what the receiver tunes (GNSS on an FC0012 / FC0013
    // stick, D63): refused, saying so.
    if (spec.channelHz > 0 && spec.channelHz > dialTop()) {
        decoderRefused_ = std::string(dec::kindTitle(decoder_->kind())) + " cannot start on " + printable(source_->name(), false, 60) +
                          ": it tunes up to " + fmtMhz(dialTop()) + " and the signal is on " + fmtMhz(spec.channelHz) + ".";
        ++decoderRefusals_;
        decoder_.reset();
        decoderWanted_ = false;
        decoderActive_ = false;
        return;
    }
    const RatePlan plan = planRate(spec, source_->sampleRateRanges(), source_->sampleRate());
    if (!plan.ok) {
        decoderRefused_ = std::string(dec::kindTitle(decoder_->kind())) + " cannot start on " +
                          printable(source_->name(), false, 60) + ": it " + plan.reason + ".";
        ++decoderRefusals_;
        decoder_.reset();
        decoderWanted_ = false;
        decoderActive_ = false;
        return;
    }
    decoderRefused_.clear();
    if (!inputApplied_) {
        savedRate_ = 0;
        savedFilter_ = -1;
        inputApplied_ = true;
    }
    if (plan.change && std::fabs(source_->sampleRate() - plan.rate) >= 1) {
        if (savedRate_ == 0) savedRate_ = source_->sampleRate();
        source_->setSampleRate(plan.rate);
    }
    const double rate = source_->sampleRate();
    inputBandwidth_ = spec.bandwidthHz;
    // Centred on the channel when the decoder copes with DC there, or when
    // there is no room beside it; savedCenterOnDial_: this turned it on.
    if ((spec.dcInside || spec.bandwidthHz / 2 + rate / 4 > 0.45 * rate) && !centerOnDial_) {
        centerOnDial_ = true;
        savedCenterOnDial_ = true;
    }
    applyDecoderFilter();
    if (source_->tunable()) {
        center_ = kForceRetune;  // placed again for the decoder's band (a recording: its centre is its own)
        tuneLocked(settings_.frequency);
    }
    receiverDirty_ = true;
}

// The baseband filter for the decoder's band (mutex_ held).  It is about the
// receiver's centre: with the channel beside it (a quarter of the rate off)
// a filter as narrow as the channel would cut the channel itself off (heard
// on a HackRF from 4 MS/s up, D75), so there it stays the receiver's own.
void Radio::applyDecoderFilter() {
    const std::vector<double> filters = source_->basebandFilters();
    if (filters.empty()) return;
    if (savedFilter_ < 0) savedFilter_ = settings_.basebandFilterHz;
    source_->setBasebandFilter(centerOnDial_ ? planFilter(inputBandwidth_, filters) : savedFilter_);
}

// The receiver as it was before the decoder (mutex_ held).
// A decoder of the sound (every digital mode but CW) gets it as a
// transceiver's DATA mode would give it, the moment it starts: DATA on (the
// clean-up filters bypassed; an ICOM put in USB-D), the decoder's filter
// width, and a receiver rate that holds its band (raised when below it, when
// the receiver can run more; never lowered).  restoreDecoderInput puts DATA
// back as it was.
void Radio::applyAudioDecoderInput(const dec::InputSpec& spec) {
    inputBandwidth_ = 0;
    if (!inputApplied_) {
        savedRate_ = 0;
        savedFilter_ = -1;
        inputApplied_ = true;
    }
    if (spec.mode == dsp::Mode::CW) return;
    if (!settings_.dataMode) {
        if (savedData_ < 0) savedData_ = 0;
        settings_.dataMode = true;
        if (source_->audioSource()) source_->setRadioData(true);
    }
    if (settings_.mode == spec.mode && spec.filterHz > 0) settings_.bandwidth = spec.filterHz;
    // the rate: the audio band (filter and shift) as a band of the receiver's samples
    dec::InputSpec band = spec;
    band.iq = true;
    band.bandwidthHz = 2 * (spec.filterHz + std::fabs(spec.shiftHz));
    band.rate = 48000;
    band.rates.clear();
    const RatePlan plan = planRate(band, source_->sampleRateRanges(), source_->sampleRate());
    if (plan.ok && plan.change && std::fabs(source_->sampleRate() - plan.rate) >= 1) {
        savedRate_ = source_->sampleRate();
        source_->setSampleRate(plan.rate);
        if (source_->tunable() && !source_->audioSource()) {
            center_ = kForceRetune;
            tuneLocked(settings_.frequency);
        }
    }
    receiverDirty_ = true;
}

void Radio::restoreDecoderInput() {
    if (savedData_ >= 0) {  // (unless DATA was turned off by hand meanwhile)
        if (settings_.dataMode && savedData_ == 0) {
            settings_.dataMode = false;
            if (source_->audioSource()) source_->setRadioData(false);
            receiverDirty_ = true;
        }
        savedData_ = -1;
    }
    if (!inputApplied_) return;
    inputApplied_ = false;
    if (savedRate_ > 0 && std::fabs(source_->sampleRate() - savedRate_) >= 1) source_->setSampleRate(savedRate_);
    if (savedFilter_ >= 0) source_->setBasebandFilter(savedFilter_);
    if (savedCenterOnDial_) centerOnDial_ = false;
    savedRate_ = 0;
    savedFilter_ = -1;
    savedCenterOnDial_ = false;
    inputBandwidth_ = 0;
    // (this runs a moment after setDecoder(false): a tuneCenter() since then holds)
    if (source_->tunable() && dialAtCenter_) {
        setDialCenter(settings_.frequency);
        flushAudio_ = receiverDirty_ = true;
    } else if (source_->tunable()) {
        center_ = kForceRetune;
        tuneLocked(settings_.frequency);
    }
    feedStats_ = dsp::FeedStats();
}

// IQ: the channel cut out of the receiver's samples, at the decoder's exact
// rate, in its blocks (decoder thread).
void Radio::feedIq(const DecoderJob& job) {
    dec::InputSpec spec = decoder_->input(job.dial);
    if (!spec.iq || !(spec.rate > 0) || !(job.iqRate > 0)) return;
    spec.rate = dec::exactRate(spec, job.iqRate);
    if (spec.bandwidthHz * dec::kInputGuard > job.iqRate + 1) replanInput_ = true;  // (its band grew: LoRa 500 kHz ...)
    if (!feed_.setFor(job.iqRate, spec.rate, spec.bandwidthHz, spec.block)) {
        feed_.setup(job.iqRate, spec.rate, spec.bandwidthHz, spec.block);
        feedTime_ = job.timestamp;
        clockTrim_ = 0;
    }
    // The decoder's clock error is of what it receives (already trimmed):
    // the trim follows it slowly, once a second (D50).
    const double now0 = steadySeconds();
    if (now0 - clockTrimAt_ >= 1.0 || now0 < clockTrimAt_) {
        clockTrimAt_ = now0;
        const double residual = decoder_->clockErrorPpm();
        if (residual == residual) clockTrim_ = std::max(-300.0, std::min(300.0, clockTrim_ + 0.25 * residual));
        feed_.setClockErrorPpm(clockTrim_);
    }
    const double channel = spec.channelHz > 0 ? spec.channelHz : job.dial;
    if (feed_.pendingSamples() == 0) feedTime_ = job.timestamp;
    feed_.process(&job.iq[0], job.iq.size(), channel - job.center);
    while (feed_.takeBlock(feedBlock_)) {
        decoder_->setTimestamp(feedTime_);
        decoder_->processIq(&feedBlock_[0], feedBlock_.size(), spec.rate, channel, job.dial);
        feedTime_ += static_cast<double>(feedBlock_.size()) / spec.rate;
    }
    const double now = steadySeconds();
    if (now - feedStatsAt_ >= 0.5 || now < feedStatsAt_) {
        feedStatsAt_ = now;
        std::lock_guard<std::mutex> lock(mutex_);
        feedStats_ = feed_.stats();
    }
}

// Audio: the receiver's sound at the decoder's exact rate, in its blocks.
void Radio::feedAudio(const DecoderJob& job) {
    const dec::InputSpec spec = decoder_->input(job.dial);
    const double out = spec.rate > 0 ? spec.rate : job.audioRate;
    const std::size_t block = std::max<std::size_t>(1, spec.block);
    if (audioPend_.empty()) audioTime_ = job.timestamp;
    if (std::fabs(job.audioRate - out) >= 1) {
        if (!audioRs_ || audioRsIn_ != job.audioRate || audioRsOut_ != out) {
            audioRs_.reset(new dsp::detail::Resampler);
            const double low = std::min(job.audioRate, out);
            audioRs_->setup(job.audioRate, out, 0.45 * low, 0.5 * low);
            audioRsIn_ = job.audioRate;
            audioRsOut_ = out;
        }
        audioTmp_.resize(audioRs_->maxOutput(job.audio.size()));
        const std::size_t m = audioRs_->process(&job.audio[0], 0, job.audio.size(), audioTmp_.empty() ? 0 : &audioTmp_[0], 0);
        audioPend_.insert(audioPend_.end(), audioTmp_.begin(), audioTmp_.begin() + static_cast<std::ptrdiff_t>(m));
    } else {
        audioPend_.insert(audioPend_.end(), job.audio.begin(), job.audio.end());
    }
    std::size_t at = 0;
    while (audioPend_.size() - at >= block) {
        decoder_->setTimestamp(audioTime_);
        decoder_->process(&audioPend_[at], block, out);
        at += block;
        audioTime_ += static_cast<double>(block) / out;
    }
    audioPend_.erase(audioPend_.begin(), audioPend_.begin() + static_cast<std::ptrdiff_t>(at));
}

// ----------------------------------------------------------- decoder thread --

void Radio::decoderLoop() {
    std::string text;
    std::vector<std::vector<float> > columns;
    std::vector<dec::PictureLine> lines;
    while (running_) {
        DecoderJob job;
        bool have = false;
        {
            std::unique_lock<std::mutex> lock(jobMutex_);
            jobReady_.wait_for(lock, std::chrono::milliseconds(100), [this] { return !jobs_.empty() || !running_; });
            if (!jobs_.empty()) {
                job.audio.swap(jobs_.front().audio);
                job.iq.swap(jobs_.front().iq);
                job.audioRate = jobs_.front().audioRate;
                job.iqRate = jobs_.front().iqRate;
                job.timestamp = jobs_.front().timestamp;
                job.clockOffset = jobs_.front().clockOffset;
                job.dial = jobs_.front().dial;
                job.center = jobs_.front().center;
                jobs_.pop_front();
                have = true;
            }
        }
        // Create / replace / reset the decoder as asked.
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (decoderDirty_) {
                decoderDirty_ = false;
                decoderReset_ = false;
                decoder_.reset();
                restoreDecoderInput();
                if (decoderWanted_) {
                    decoder_ = dec::makeDecoder(decoderKind_);
                    if (decoder_ && decoderSetup_) decoderSetup_(*decoder_);
                    double lat, lon;
                    if (decoder_ && dec::Locator::toLatLon(locator_, lat, lon)) {
                        if (dec::FtxDecoder* f = dynamic_cast<dec::FtxDecoder*>(decoder_.get())) f->setHomeLatLon(lat, lon);
                        if (dec::AisDecoder* a = dynamic_cast<dec::AisDecoder*>(decoder_.get())) a->setHome(lat, lon);
                        if (dec::Ax25Decoder* x = dynamic_cast<dec::Ax25Decoder*>(decoder_.get())) x->setHome(lat, lon);
                        if (dec::LoraDecoder* x = dynamic_cast<dec::LoraDecoder*>(decoder_.get())) x->setHome(lat, lon);
                        if (dec::DstarDecoder* x = dynamic_cast<dec::DstarDecoder*>(decoder_.get())) x->setHome(lat, lon);
                        if (dec::Js8Decoder* x = dynamic_cast<dec::Js8Decoder*>(decoder_.get())) x->setHome(locator_);
                        double hl, ho;  // (ADS-B: a position set in its own settings wins over the locator's square)
                        if (dec::AdsbDecoder* x = dynamic_cast<dec::AdsbDecoder*>(decoder_.get()))
                            if (!x->home(hl, ho)) x->setHome(lat, lon);
                    }
                }
                if (decoder_) applyDecoderInput();  // (may refuse: decoder_ is then gone)
                decoderReset_ = false;
                decoderOn_ = decoder_ != 0;
                decStatus_ = dec::Status();
                feed_.setup(0, 0, 0, 1);
                clockTrim_ = 0;
                audioPend_.clear();
                audioRs_.reset();
            }
            if (replanInput_ && decoder_) {
                replanInput_ = false;
                applyDecoderInput();
                decoderOn_ = decoder_ != 0;
            }
            if (decoderReset_) {
                decoderReset_ = false;
                if (decoder_) {
                    decoder_->reset();
                    if (decoderSetup_) decoderSetup_(*decoder_);  // settings that reset() may clear
                }
            }
        }
        if (decoder_) {  // commands from the UI, run here (the decoder's thread)
            std::deque<std::function<void(dec::Decoder&)> > cmds;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                cmds.swap(commands_);
            }
            try {
                for (size_t i = 0; i < cmds.size(); ++i) cmds[i](*decoder_);
            } catch (const std::exception&) {
                std::lock_guard<std::mutex> lock(mutex_);
                decoderReset_ = true;
            }
        }
        if (!have || !decoder_) continue;
        try {
            runDecoder(job, text, columns, lines);
        } catch (const std::exception&) {
            // (a decoder fed something it could not handle: out of memory, a
            //  length error...): start it again rather than end the program
            std::lock_guard<std::mutex> lock(mutex_);
            decoderReset_ = true;
            decFifo_.clear();
            decPlaying_ = false;
        }
    }
}

// One block through the decoder (decoder thread; may throw).
void Radio::runDecoder(DecoderJob& job, std::string& text, std::vector<std::vector<float> >& columns,
                       std::vector<dec::PictureLine>& lines) {
    {
        // WSPR reports RF frequencies and the stick's error from the dial.
        dec::WsprDecoder* wspr = dynamic_cast<dec::WsprDecoder*>(decoder_.get());
        dec::FtxDecoder* ftx = dynamic_cast<dec::FtxDecoder*>(decoder_.get());
        if (wspr) wspr->setDialFrequency(job.dial);
        if (ftx) ftx->setDial(job.dial);
        decoder_->setTimestamp(job.timestamp);
        decoder_->setClockOffset(job.clockOffset);
        if (decoder_->wantsIq()) {
            if (!job.iq.empty()) feedIq(job);
        } else if (!job.audio.empty()) {
            feedAudio(job);
        }
        text.clear();
        lines.clear();
        columns.clear();
        if (decoder_->hasPicture()) decoder_->takeLines(lines);
        if (dec::vara::VaraDecoder* v = dynamic_cast<dec::vara::VaraDecoder*>(decoder_.get())) {
            std::shared_ptr<const dec::vara::VaraView> view = v->view();
            const bool proof = v->confirmed();
            std::lock_guard<std::mutex> lock(mutex_);
            varaView_ = view;
            varaConfirmed_ = proof;
        }
        if (dec::Js8Decoder* j = dynamic_cast<dec::Js8Decoder*>(decoder_.get())) {
            std::shared_ptr<const dec::Js8View> v = j->view();
            std::vector<dec::Js8Line> js8Lines;
            j->takeTextLines(js8Lines);
            std::lock_guard<std::mutex> lock(mutex_);
            js8_ = v;
            for (size_t i = 0; i < js8Lines.size(); ++i) keepToneDecode(js8ToneDecode(js8Lines[i]));
        }
        if (dec::GnssDecoder* g = dynamic_cast<dec::GnssDecoder*>(decoder_.get())) {
            std::shared_ptr<const gnss::View> v = g->view();
            std::shared_ptr<const gnss::StoreData> st = g->storeSnapshot();
            std::lock_guard<std::mutex> lock(mutex_);
            gnss_ = v;
            if (st) gnssStore_ = st;
        }
        {
            SignalViews v;
            std::vector<dec::BlePacket> packets;
            switch (decoder_->kind()) {
                case dec::Kind::Lte: v.lte = static_cast<dec::LteDecoder*>(decoder_.get())->view(); break;
                case dec::Kind::Nr: v.nr = static_cast<dec::NrDecoder*>(decoder_.get())->view(); break;
                case dec::Kind::Gsm: v.gsm = static_cast<dec::GsmDecoder*>(decoder_.get())->view(); break;
                case dec::Kind::Ble:
                    v.ble = static_cast<dec::BleDecoder*>(decoder_.get())->view();
                    static_cast<dec::BleDecoder*>(decoder_.get())->takePackets(packets);
                    break;
                case dec::Kind::Sdars: v.sdars = static_cast<dec::SdarsDecoder*>(decoder_.get())->view(); break;
                case dec::Kind::Pager: v.pager = static_cast<dec::PagerDecoder*>(decoder_.get())->view(); break;
                case dec::Kind::Tetra: v.land = static_cast<dec::TetraDecoder*>(decoder_.get())->view(); break;
                case dec::Kind::P25: v.land = static_cast<dec::P25Decoder*>(decoder_.get())->view(); break;
                case dec::Kind::Dmr: v.land = static_cast<dec::DmrDecoder*>(decoder_.get())->view(); break;
                default: break;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            if (!decoderDirty_ && decoderKind_ == decoder_->kind()) {  // (not the last decoder's, late)
                signals_ = v;
                for (size_t i = 0; i < packets.size(); ++i) blePackets_.push_back(packets[i]);
                while (blePackets_.size() > kMaxBlePackets) blePackets_.pop_front();
            }
        }
        if (dec::AdsbDecoder* a = dynamic_cast<dec::AdsbDecoder*>(decoder_.get())) {
            const double now = steadySeconds();
            if (now - adsbCopiedAt_ >= 0.5 || now < adsbCopiedAt_) {  // (the table twice a second is plenty)
                adsbCopiedAt_ = now;
                std::shared_ptr<const std::vector<dec::AdsbAircraft> > table(new std::vector<dec::AdsbAircraft>(a->aircraft()));
                double hl = 0, ho = 0;
                const bool home = a->home(hl, ho);
                const double rate = a->messageRate();
                std::lock_guard<std::mutex> lock(mutex_);
                adsb_ = table;
                adsbRate_ = rate;
                adsbHasHome_ = home;
                adsbLat_ = hl;
                adsbLon_ = ho;
            }
        }
        decoder_->takeText(text);
        if (decoder_->hasImage()) decoder_->takeColumns(columns);
        // Decoders with their own sound (DAB, DRM, TV, FreeDV): played instead of the
        // receiver's, resampled (linear) to the sound card's rate.
        if (decoder_->hasAudio()) {
            if (decFifoOwner_ != decoder_.get()) {
                decFifoOwner_ = decoder_.get();
                decFifo_.clear();
                decPlaying_ = false;
            }
            std::vector<float> pcm;
            decoder_->takeAudio(pcm);
            double inRate = decoder_->audioRate();
            const double outRate = audio_->rate();
            if (!(inRate >= 4000 && inRate <= 384000)) inRate = -1;  // (a rate the stream could not have: not resampled)
            float gain;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                gain = settings_.muted ? 0.f : static_cast<float>(settings_.volume);
            }
            if (pcm.size() >= 2 && inRate > 0) {
                const size_t inFrames = pcm.size() / 2;
                if (inRate == outRate) {
                    for (size_t i = 0; i < 2 * inFrames; ++i) decFifo_.push_back(pcm[i] * gain);
                } else {
                    // Linear resampling to the sound card's rate.
                    const size_t outFrames = static_cast<size_t>(inFrames * outRate / inRate);
                    for (size_t i = 0; i < outFrames; ++i) {
                        const double pos = i * inRate / outRate;
                        const size_t k = static_cast<size_t>(pos);
                        const float f = static_cast<float>(pos - k);
                        const size_t k1 = std::min(k + 1, inFrames - 1);
                        decFifo_.push_back((pcm[2 * k] * (1 - f) + pcm[2 * k1] * f) * gain);
                        decFifo_.push_back((pcm[2 * k + 1] * (1 - f) + pcm[2 * k1 + 1] * f) * gain);
                    }
                }
            }
            // Buffer first (DRM: more than one 1.2 s window), then keep the
            // sound card's queue (it holds about 1 s; decoder blocks come
            // every 0.1-0.3 s) at 0.7 s; more than 4 s waiting: the oldest
            // goes (the decoder ran ahead).
            const double target = decoder_->kind() == dec::Kind::Drm ? 1.6 : 0.4, queueTarget = 0.7;
            const double fifoSeconds = decFifo_.size() / 2 / outRate, queued = audio_->queuedSeconds();
            if (fifoSeconds > 4) decFifo_.erase(decFifo_.begin(), decFifo_.begin() + static_cast<long>(2 * static_cast<size_t>((fifoSeconds - target) * outRate)));
            if (!decPlaying_ && fifoSeconds + queued >= target) decPlaying_ = true;
            if (decPlaying_) {
                const size_t want = queued < queueTarget ? static_cast<size_t>((queueTarget - queued) * outRate) : 0;
                const size_t n = std::min(want, decFifo_.size() / 2);
                if (n > 0) {
                    std::vector<float> out(decFifo_.begin(), decFifo_.begin() + static_cast<long>(2 * n));
                    decFifo_.erase(decFifo_.begin(), decFifo_.begin() + static_cast<long>(2 * n));
                    audio_->write(&out[0], n);
                    tapAudio(&out[0], n);
                }
                if (decFifo_.empty() && queued < 0.02) decPlaying_ = false;  // ran dry: buffer again
            }
        }
        // Digital TV: the picture due once the sound just queued is heard.
        if (decoder_->hasVideo()) {
            const double outRate = audio_->rate() > 0 ? audio_->rate() : 48000.0;
            const double delay = decFifo_.size() / 2 / outRate + audio_->queuedSeconds();
            std::shared_ptr<dec::Decoder::VideoFrame> frame(new dec::Decoder::VideoFrame());
            const bool fresh = decoder_->takeVideoFrame(*frame, delay);
            std::lock_guard<std::mutex> lock(mutex_);
            if (fresh) video_ = frame;
        }
        // Digital TV (ISDB-T, DVB-T2, DATV): what it receives, twice a second,
        // and the transport stream into the .ts recording.
        if (dec::TvDecoder* tv = dynamic_cast<dec::TvDecoder*>(decoder_.get())) {
            const double now = steadySeconds();
            if (now - tvCopiedAt_ >= 0.5 || now < tvCopiedAt_) {
                tvCopiedAt_ = now;
                std::shared_ptr<const dec::TvInfo> info(new dec::TvInfo(tv->tv()));
                std::lock_guard<std::mutex> lock(mutex_);
                tv_ = info;
            }
            bool want;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                want = tsRec_ != nullptr;
            }
            tv->setKeepTs(want);
            if (want) {
                tsBuf_.clear();
                tv->takeTs(tsBuf_);
                std::lock_guard<std::mutex> lock(mutex_);
                if (tsRec_ && !tsBuf_.empty()) {
                    if (std::fwrite(&tsBuf_[0], 1, tsBuf_.size(), tsRec_) == tsBuf_.size()) {
                        tsRecBytes_ += tsBuf_.size();
                    } else {
                        std::fclose(tsRec_);
                        tsRec_ = nullptr;
                    }
                }
            }
        }
        std::vector<dec::Decoder::EncodedImage> images;
        decoder_->takeImages(images);
        static unsigned serviceTick = 0;
        const bool refreshServices = (++serviceTick % 32) == 0;
        std::vector<dec::Service> services;
        if (refreshServices) services = decoder_->services();
        dec::Status st = decoder_->status();
        // FT8 / FT4 / WSPR: decodes to the Heard list, slot timings to the clock.
        std::vector<dec::FtxDecode> ftxDecodes;
        std::vector<dec::WsprDecode> wsprDecodes;
        std::vector<double> dts;
        std::string proto;
        bool timings = false;
        if (ftx) {
            ftx->takeDecodes(ftxDecodes);
            timings = ftx->takeSlotTimings(dts);
            proto = ftx->protoName();
        }
        if (wspr) {
            wspr->takeDecodes(wsprDecodes);
            if (wspr->newSlotDone()) {
                dts = wspr->lastSlotDts();
                timings = !dts.empty();
                proto = "WSPR";
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        decStatus_ = st;
        if (refreshServices) services_ = services;
        if (!images.empty()) {
            images_.insert(images_.end(), images.begin(), images.end());
            if (images_.size() > 16) images_.erase(images_.begin(), images_.end() - 16);
        }
        for (size_t i = 0; i < ftxDecodes.size(); ++i) {
            const dec::FtxDecode& d = ftxDecodes[i];
            if (!d.caller.empty()) heard_.note(d.slotTime, job.dial, d.proto, d.caller, d.gridFromEarlier ? "" : d.grid, d.snr);
            keepToneDecode(ftxToneDecode(d));
        }
        for (size_t i = 0; i < wsprDecodes.size(); ++i)
            heard_.note(wsprDecodes[i].slotStart, job.dial, "WSPR", wsprDecodes[i].call, wsprDecodes[i].grid, wsprDecodes[i].snrDb);
        if (timings) {
            ftxProto_ = proto;
            ftxDts_ = dts;
            ftxPending_ = true;
        }
        if (!text.empty()) {
            decText_ += text;
            if (decText_.size() > 65536) decText_.erase(0, decText_.size() - 65536);
        }
        if (!lines.empty()) {
            decLines_.insert(decLines_.end(), lines.begin(), lines.end());
            if (decLines_.size() > 8000) decLines_.erase(decLines_.begin(), decLines_.end() - 8000);
        }
        if (!columns.empty()) {
            decColumns_.insert(decColumns_.end(), columns.begin(), columns.end());
            if (decColumns_.size() > 4000) decColumns_.erase(decColumns_.begin(), decColumns_.end() - 4000);
        }
    }
}

// --------------------------------------------------------------------- loop --

// The DSP thread: an exception (out of memory for a history buffer, say)
// must not end the program (std::terminate): the loop starts again.
void Radio::loop() {
    while (running_) {
        try {
            loopOnce();
        } catch (const std::exception&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}

void Radio::loopOnce() {
    typedef std::chrono::steady_clock Clock;
    std::vector<std::uint8_t> block;
    std::vector<dsp::Complex> iq;
    std::vector<float> audio;
    double busy = 0, windowStart = 0;
    double windowSamples = 0;
    unsigned windowDropped = source_->queue().dropped();  // (a window with drops is the DSP's fault, not the receiver's)
    bool windowSkipped = false;                           // (blocks not counted: the DSP was off)
    int shortWindows = 0;
    double windowRate = 0;  // (the rate at the window's start: a window across a rate change is not judged)
    Clock::time_point t0 = Clock::now();
    unsigned rails = 0, railsTotal = 0;
    // The receiver's DC offset (a spike at the centre of the span, strongest
    // on zero-IF tuners: the E4000, the HackRF), removed from the IQ before
    // everything else sees it, as dsp::DcBlocker's contract asks.
    dsp::DcBlocker dc;
    double dcRate = 0;
    // a network receiver: the sound paced through a jitter buffer (below)
    const bool network = source_->deviceId().compare(0, 4, "tcp:") == 0;
    double netTarget = 0.4;  // seconds of sound kept queued (deepened by 0.15 s each time it runs dry, at most 1 s)
    bool netStarted = false;
    dsp::AudioPacer pacer;
    std::vector<float> paced, netSilence;
    // a transceiver's sound (ICOM): 16-bit mono, made analytic for the IQ path
    const bool transceiver = source_->audioSource();
    dsp::Hilbert hilbert;
    std::vector<float> pcm;
    // its band scope, when it sends one: shown instead of the sound's spectrum
    Source::ScopeFrame scope;
    double scopeAt = -1e9;

    while (running_) {
        double arrived = 0;
        if (!source_->queue().pop(block, 50, &arrived) || block.size() < 2) continue;
        {
            // Baseband recording: the bytes as they came; a write error (a
            // full disk) ends it rather than leaving a hole.
            std::lock_guard<std::mutex> lock(mutex_);
            if (iqRec_ && !transceiver) {
                if (std::fwrite(&block[0], 1, block.size(), iqRec_) == block.size()) {
                    iqRecBytes_ += block.size();
                } else {
                    std::fclose(iqRec_);
                    iqRec_ = 0;
                }
            }
        }
        lastBlockAt_ = steadySeconds();
        {
            std::lock_guard<std::mutex> lock(tapMutex_);
            if (tap_ && !transceiver) tap_(&block[0], block.size(), source_->sampleRate());  // (the network server copies it into its clients' queues)
        }
        if (!dspEnabled_) {
            windowSkipped = true;
            continue;
        }
        Clock::time_point begin = Clock::now();
        double center;  // this block's centre (center_ is written by the interface thread)
        bool iqCorrection = true, invertIq = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (transceiver) {
                // The radio's own dial or mode turned: TUIRadio follows.
                double hz = 0;
                std::string m;
                if (source_->takeRadioChange(hz, m)) {
                    if (hz > 0 && std::fabs(hz - center_) >= 1) {
                        settings_.frequency = center_ = hz;
                        decoderReset_ = true;
                    }
                    dsp::Mode mode;
                    if (!m.empty() && dsp::parseMode(m, mode)) settings_.mode = mode;
                    receiverDirty_ = true;
                }
            }
            center = center_;
            iqCorrection = settings_.iqCorrection;
            invertIq = settings_.invertIq;
            if (receiverDirty_) applyReceiver();
            if (fftDirty_) {
                spectrum_.setSize(settings_.fftSize);
                fftDirty_ = false;
            }
            if (flushAudio_) {
                audio_->flush();
                flushAudio_ = false;
            }
        }
        if (transceiver) {
            pcm.resize(block.size() / 2);
            for (size_t i = 0; i < pcm.size(); ++i) {
                const short v = static_cast<short>(block[2 * i] | block[2 * i + 1] << 8);
                pcm[i] = v / 32768.0f;
                ++railsTotal;
                if (v < -32700 || v > 32700) ++rails;  // (the radio's AF output clipping)
            }
            hilbert.process(pcm.empty() ? 0 : &pcm[0], pcm.size(), iq);
        } else {
            // Overload: count samples at the very ends of the 8-bit range.
            for (size_t i = 0; i < block.size(); i += 16) {
                ++railsTotal;
                if (block[i] < 2 || block[i] > 253) ++rails;
            }
            dsp::convertU8(&block[0], block.size(), iq);  // count = bytes
        }
        if (iq.empty()) continue;
        if (source_->sampleRate() != dcRate) {
            dcRate = source_->sampleRate();
            dc.setSampleRate(dcRate > 0 ? dcRate : 2048000);
            dc.reset();
        }
        // Invert IQ: I and Q swapped (a mirrored spectrum put right); IQ
        // correction: the DC offset removed (both from the Settings panel).
        if (invertIq)
            for (std::size_t k = 0; k < iq.size(); ++k) iq[k] = dsp::Complex(iq[k].imag(), iq[k].real());
        if (!iq.empty() && iqCorrection && !transceiver) dc.process(&iq[0], iq.size(), center);
        {
            // AUTO (while listening) and the Signal Monitor see every block.
            std::lock_guard<std::mutex> al(analysisMutex_);
            if (autoListening_ && auto_.feedIq(&iq[0], iq.size(), source_->sampleRate(), center)) {
                autoListening_ = false;
                autoReady_ = true;
            }
            if (monitor_.count() > 0) monitor_.feedIq(&iq[0], iq.size(), source_->sampleRate(), center);
        }
        {
            // The IQ history ring (replay, Save IQ); restarted when the
            // centre or rate changes (old samples no longer line up).
            std::lock_guard<std::mutex> hl(historyMutex_);
            const double r = source_->sampleRate();
            // (rates are within kMaxSampleRate: at most 800 MB at 20 MS/s; 0 = none kept)
            const size_t cap = r > 0 && r <= 20e6 && !transceiver ? static_cast<size_t>(r * 2 * kHistorySeconds) : 0;
            if (history_.size() != cap || historyCenter_ != center || historyRate_ != r) {
                history_.assign(cap, 127);
                historyPos_ = historyFill_ = 0;
                historyCenter_ = center;
                historyRate_ = r;
            }
            for (size_t i = 0; i < block.size() && cap > 0; ++i) {
                history_[historyPos_] = block[i];
                if (++historyPos_ == cap) historyPos_ = 0;
            }
            historyFill_ = std::min(cap, historyFill_ + block.size());
        }
        double rate = source_->sampleRate();
        bool frame = spectrum_.push(&iq[0], iq.size(), rate, 30);
        audio.clear();
        receiver_->process(&iq[0], iq.size(), audio);
        size_t frames = audio.size() / 2;
        if (!decoderAudio_ && !replaying_ && network) {
            // A receiver on the network delivers in bursts (Wi-Fi: gaps of 100-250 ms):
            // a jitter buffer of netTarget seconds, held there by playing a fraction of a
            // percent faster or slower (no block thrown away, no click).  At the start the
            // cushion is laid at once; run dry, it is laid again and made deeper (one
            // short gap rather than a crackle, and the next stall of that size covered).
            double q = audio_->queuedSeconds();
            if (q < 0.02 && audio_->rate() > 0) {
                if (netStarted) netTarget = std::min(1.0, netTarget + 0.15);
                netStarted = true;
                netSilence.assign(static_cast<size_t>(audio_->rate() * netTarget) * 2, 0.0f);
                audio_->write(&netSilence[0], netSilence.size() / 2);
                pacer.reset();
                q = audio_->queuedSeconds();
            }
            if (q < netTarget + 0.8 && frames > 0) {
                const double ratio = 1 + std::max(-0.005, std::min(0.005, (q - netTarget) * 0.02));
                paced.clear();
                pacer.process(&audio[0], frames, ratio, paced);
                if (!paced.empty()) audio_->write(&paced[0], paced.size() / 2);
            } else if (frames > 0) {
                pacer.reset();  // far too much queued (a long stall's burst): this block goes
            }
            tapAudio(audio.empty() ? 0 : &audio[0], frames);
        } else if (!decoderAudio_ && !replaying_ && audio_->queuedSeconds() < 0.25) {
            // Keep the audio delay bounded (clock drift between stick and card).
            audio_->write(audio.empty() ? 0 : &audio[0], frames);
            tapAudio(audio.empty() ? 0 : &audio[0], frames);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);  // (wav_ is set and closed by the interface thread)
            if (wav_) writeWav(audio);
        }
        // The decoder (on its own thread) gets the receiver's tap (before
        // squelch / volume), or the stick's samples for IQ decoders.
        if (!decoderActive_ || decoderIq_) pendingAudio_.audio.clear();
        if (decoderActive_) {
            DecoderJob job;
            if (decoderIq_) job.iq = iq;
            if (!decoderIq_ || decoderBoth_) job.audio = receiver_->decoderAudio();
            job.audioRate = audio_->rate();
            job.iqRate = rate;
            // The computer's clock at this block's first sample: when it
            // arrived (= its last sample), minus its length.
            job.timestamp = arrived - static_cast<double>(iq.size()) / rate;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                job.clockOffset = clockOffset_;
                job.dial = settings_.frequency;
            }
            job.center = center;
            // Audio decoders get their sound in pieces of 10 ms or more,
            // whatever the sample rate: at 20 MS/s a block of the stick's
            // is 0.8 ms (~39 samples of sound), and decoders tuned on the
            // usual ~8 ms pieces (PSK's speed choice) went wrong on them.
            // The piece keeps the time of its first sample.
            bool queue = true;
            if (!decoderIq_) {
                if (pendingAudio_.audio.empty()) {
                    pendingAudio_.timestamp = job.timestamp;
                    pendingAudio_.clockOffset = job.clockOffset;
                }
                pendingAudio_.audio.insert(pendingAudio_.audio.end(), job.audio.begin(), job.audio.end());
                if (pendingAudio_.audio.size() < static_cast<std::size_t>(0.01 * job.audioRate)) {
                    queue = false;
                } else {
                    job.audio.swap(pendingAudio_.audio);
                    pendingAudio_.audio.clear();
                    job.timestamp = pendingAudio_.timestamp;
                    job.clockOffset = pendingAudio_.clockOffset;
                }
            }
            if (queue) {
                std::lock_guard<std::mutex> lock(jobMutex_);
                // ~2 s of work at most: a decoder that falls that far behind
                // loses the whole backlog at once (counted) rather than the
                // radio stalling.  One clean gap: dropping the oldest block
                // each time left a gap every few blocks, and an OFDM decoder
                // (ISDB-T, DVB-T2, DAB) never saw a run long enough to lock.
                const size_t maxJobs = static_cast<size_t>(2.0 * rate / std::max<size_t>(1, iq.size())) + 1;
                if (jobs_.size() >= maxJobs) {
                    jobsDropped_ += static_cast<unsigned>(jobs_.size());
                    jobs_.clear();
                }
                jobs_.push_back(DecoderJob());
                jobs_.back().audio.swap(job.audio);
                jobs_.back().iq.swap(job.iq);
                jobs_.back().audioRate = job.audioRate;
                jobs_.back().iqRate = job.iqRate;
                jobs_.back().timestamp = job.timestamp;
                jobs_.back().clockOffset = job.clockOffset;
                jobs_.back().dial = job.dial;
                jobs_.back().center = job.center;
                jobReady_.notify_one();
            }
        }

        Clock::time_point end = Clock::now();
        busy += std::chrono::duration<double>(end - begin).count();
        windowSamples += static_cast<double>(iq.size());
        double now = std::chrono::duration<double>(end - t0).count();

        std::lock_guard<std::mutex> lock(mutex_);
        if (transceiver && source_->takeScope(scope) && !scope.db.empty() && scope.spanHz > 0) {
            scopeAt = now;
            snap_.spectrum.swap(scope.db);
            snap_.spectrumCenterHz = scope.centerHz;
            snap_.spectrumSpanHz = scope.spanHz;
            ++snap_.spectrumSerial;
        } else if (transceiver && now - scopeAt > 2) {
            snap_.spectrumSpanHz = 0;  // (no scope, or it stopped: the sound's spectrum)
        }
        if (frame && snap_.spectrumSpanHz <= 0) {
            snap_.spectrum = spectrum_.powerDb();
            if (hideCentre_ && !transceiver && !snap_.spectrum.empty())  // (a transceiver's sound has no DC spike)
                flattenCentre(snap_.spectrum, rate / static_cast<double>(snap_.spectrum.size()));
            ++snap_.spectrumSerial;
        }
        snap_.centerHz = center_;
        snap_.sampleRate = rate;
        snap_.channelDbfs = receiver_->channelDbfs();
        snap_.voiceProbability = receiver_->voiceProbability();
        snap_.noiseDbfs = receiver_->noiseDbfs();
        snap_.stereoPilot = receiver_->stereoPilot();
        snap_.squelchOpen = receiver_->squelchOpen();
        if (settings_.mode == dsp::Mode::WFM) snap_.rds = receiver_->rds();
        else snap_.rds = dsp::RdsInfo();
        snap_.carrierHz = receiver_->carrierOffsetHz();
        snap_.decoderOn = decoderOn_;
        snap_.decoderKind = decoderKind_;
        snap_.decoder = decStatus_;
        snap_.audioQueued = audio_->queuedSeconds();
        snap_.audioUnderruns = audio_->underruns();
        snap_.samplesDropped = source_->queue().dropped();
        {
            std::lock_guard<std::mutex> jl(jobMutex_);
            snap_.decoderBlocksDropped = jobsDropped_;
        }
        if (now - windowStart >= 1.0) {
            snap_.dspLoad = busy / (now - windowStart);
            snap_.sampleRateMeasured = windowSamples / (now - windowStart);
            snap_.overload = railsTotal > 0 && rails * 1000 > railsTotal;  // > 0.1% at the rails
            // A receiver that delivers less than asked (D59): judged only on
            // whole windows, without queue drops and at an unchanged rate.
            const unsigned dropped = source_->queue().dropped();
            if (dropped == windowDropped && !windowSkipped && rate > 0 && rate == windowRate) {
                if (snap_.sampleRateMeasured < kShortRatio * rate) ++shortWindows;
                else shortWindows = 0;
                snap_.rateShort = shortWindows >= kShortWindows;
            }
            windowDropped = dropped;
            windowSkipped = false;
            windowRate = rate;
            busy = 0;
            windowSamples = 0;
            windowStart = now;
            rails = railsTotal = 0;
        }
    }
}

}  // namespace app
