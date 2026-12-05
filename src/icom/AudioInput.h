// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/icom/AudioInput.h
//  Layer:  Library libtuiradio-icom (public header)
//
//  What this file does
//  -------------------
//  icom::AudioInput: sound captured from a sound card (an ICOM radio's USB
//  audio, "USB Audio CODEC"), 16-bit mono at the rate asked for.
//
//    macOS  AudioQueue input (AudioToolbox), the device chosen by its
//           CoreAudio UID; audioInputs() lists the devices with inputs.
//    Linux  ALSA through arecord (alsa-utils), started with fork + exec, the
//           device as "plughw:CARD=<id>,DEV=0" (plughw converts the rate);
//           audioInputs() reads /proc/asound/cards.
//
//  The samples arrive on the capture's own thread (onAudio).
// ============================================================================
#ifndef TUIRADIO_ICOM_AUDIOINPUT_H
#define TUIRADIO_ICOM_AUDIOINPUT_H

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace icom {

struct AudioDevice {
    std::string id;    // to open ("" = the system's default input)
    std::string name;  // to show ("USB Audio CODEC")
};
std::vector<AudioDevice> audioInputs();
// The first input whose name looks like an ICOM radio's ("USB Audio CODEC",
// "IC-705" ...), or "" (none).
std::string guessRadioInput(const std::vector<AudioDevice>& inputs);

class AudioInput {
public:
    AudioInput();
    ~AudioInput();
    bool open(const std::string& id, int rate, std::string& error);
    void close();
    bool isOpen() const;
    std::function<void(const short*, std::size_t)> onAudio;  // mono samples

    struct Impl;

private:
    AudioInput(const AudioInput&);
    AudioInput& operator=(const AudioInput&);
    Impl* impl_;
};

}  // namespace icom

#endif
