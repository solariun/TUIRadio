// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/IcomSource.h
//  Layer:  Application
//
//  What this file does
//  -------------------
//  app::IcomSource: an ICOM transceiver as TUIRadio's receiver, from an
//  icom::Profile.  Network: icom::IcomLan (CI-V and the receive audio over
//  the radio's network remote).  USB: icom::Serial for CI-V and
//  icom::AudioInput for the radio's USB sound.
//
//  The radio demodulates; TUIRadio gets its sound (Source::audioSource()),
//  shows it as a spectrum above the dial, plays it and feeds the decoders.
//  Tuning and the mode go to the radio by CI-V; turning the radio's own dial
//  or changing its mode comes back (takeRadioChange).  The S-meter is read
//  four times a second and shown in name().
// ============================================================================
#ifndef TUIRADIO_APP_ICOMSOURCE_H
#define TUIRADIO_APP_ICOMSOURCE_H

#include "../icom/Profiles.h"
#include "Source.h"

#include <memory>

namespace app {

std::unique_ptr<Source> makeIcomSource(const icom::Profile& profile);
// CI-V mode codes and TUIRadio's mode names ("USB" <-> 0x01; "" / -1 if none).
std::string icomModeToName(unsigned char code);
int icomModeFromName(const std::string& name);

}  // namespace app

#endif
