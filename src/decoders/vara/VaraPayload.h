// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/vara/VaraPayload.h
//  Layer:  Decoders (VARA HF)
//
//  What this file does
//  -------------------
//  Everything about what a VARA HF frame carries, once a receiver has its
//  bytes:
//    describe            one line about a data frame (control byte, the
//                        connection header, payload as hex / text, the
//                        text-compressed payload expanded);
//    unpackCallsign      the six bytes of the callsign frame after a CQ;
//    readBroadcasts      the pass over all events that reads unconnected
//                        broadcasts (KISS-style objects of one or several
//                        blocks: APRS-like packets, chat-program beacons
//                        and CQs) and notes what they say;
//    transmissions       connected data put together into transmissions,
//                        and the broadcasts heard;
//    chatMessages / readChat / conversation   a transmission read as the
//                        messages of a chat program, with its control tags
//                        explained;
//    filesIn             files a transmission carries (<SF:...> header,
//                        base64 of the gzipped file, MD5 check);
//    saveTransmissions   all of that written into a folder.
//
//  The data frame layout
//  ---------------------
//  frame = field, control byte, 2-byte checksum.  Control bits: 0x01 full
//  (the whole field is payload), 0x02 "has next" (the field's last byte is
//  the next level offered), 0x20 text-compressed (VaraPhrases.h).  A frame
//  that is not full ends its payload with the byte 0x14 (the last one in
//  the field), filler after it.  The first data frame of a connection is a
//  header: the caller's packed callsign, a zero byte and a flags byte whose
//  top bit is always set.
//
//  Text
//  ----
//  What comes from the air is bytes (Latin-1, as the original reads them).
//  Every line made here is printable UTF-8: Latin-1 letters become UTF-8,
//  and control characters (C0, DEL, C1) become '?' (the original prints
//  them as they are).  Saved files get names of [A-Za-z0-9._-] only, never
//  starting with a dot, inside the folder given, never over a file that is
//  there already (carried files).
//
//  How it fits in
//  --------------
//  A C++11 port of the frame-contents half of vara_turbo_decode.py
//  (vara-by-ear, github.com/whatthebaud/vara-by-ear, MIT): describe,
//  unpack_callsign, read_broadcasts and the broadcast unpacker,
//  transmissions, conversation, files_in, save_transmissions, control_span,
//  with_note.  The receivers (VaraFsk, VaraPsk, VaraOfdm, VaraControl) make
//  the Events; this file only reads their text and bytes.
//
//  Contributing
//  ------------
//  The texts are the original's, word for word: the TUI and the scratch
//  comparison against the original depend on them.  transmissions() reads
//  the lines of other events ("control frame  ACK", "connection header from
//  X,"): keep those words in step with the receivers that write them.
// ============================================================================
#ifndef TUIRADIO_DECODERS_VARA_VARAPAYLOAD_H
#define TUIRADIO_DECODERS_VARA_VARAPAYLOAD_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "VaraTypes.h"

namespace dec {
namespace vara {

class Phrases;

// ---- one frame --------------------------------------------------------------

// A data frame's payload (see the layout above); empty for a frame too short.
std::vector<std::uint8_t> payloadOf(const std::vector<std::uint8_t>& frame);

// One line about a data frame (after the receiver's "500 Hz level 2 ...  ").
// show: also its payload as hex and as text, expanded when compressed (the
// original's default; --brief turns it off).  raw: also every byte of the
// frame.  phrases: the phrase list, or null when none is loaded (a
// compressed frame then says so).
std::string describe(const std::vector<std::uint8_t>& frame, const Phrases* phrases, bool show = true, bool raw = false);

// The six bytes after a CQ -> (callsign, bandwidth in Hz; 0 when the
// bandwidth code is none of 500, 2300, 2750).
std::pair<std::string, int> unpackCallsign(const std::uint8_t* six);

// Adds a note to the first line of an event's text, before any detail lines.
std::string withNote(const std::string& text, const std::string& note);

// Seconds a control frame lasts, from the "format N" its line names (31, 15
// or 7 symbols of 2048 samples).
double controlSpan(const std::string& text);

// ---- unconnected broadcasts -------------------------------------------------

struct Broadcast {
    Broadcast() : addressed(false) {}
    bool addressed;                // false: a raw payload (command 2), no addresses
    std::string source, to;        // Latin-1
    std::vector<std::string> via;  // digipeaters, '*' when already repeated
    std::string text;              // Latin-1
};

// A complete broadcast object (its first byte the header) -> what it says.
// Command 0 and 1 carry addresses (six or seven characters), 2 a raw
// payload.  False when it does not read as one.
bool unpackBroadcast(const std::vector<std::uint8_t>& object, int command, Broadcast& out);

// One line for a broadcast (printable UTF-8), or false when it does not look
// like one (a frame of ordinary traffic read as a broadcast is nonsense).
bool describeBroadcast(const Broadcast& b, std::string& line);

// What the two characters in a chat program's beacon say about the station.
std::vector<std::string> beaconTag(const std::string& tag);

// The pass over all events, in time order: adds to each 500 Hz level 1, 2
// or 4 data frame that is a block of a broadcast what the broadcast says.
// An object of several blocks is put together and its checksum checked;
// its text goes on the last block's line.  A control event starts a new
// object.  Other events pass unchanged.
std::vector<Event> readBroadcasts(const std::vector<Event>& events);

// ---- connected transmissions ------------------------------------------------

struct Transmission {
    Transmission() : start(0), frames(0) {}
    double start;            // seconds
    std::string caller;      // from the connection header, if heard
    int frames;              // data frames in it
    std::string data;        // their payloads in order (compressed text expanded), bytes
    // Frames that carried the same bytes as the one before with no
    // acknowledgement heard between: (place in data, bytes), left out as
    // repeats; a carried file's checksum may show they belong in.
    std::vector<std::pair<std::size_t, std::string> > unsure;
};

struct HeardBroadcast {
    double when;
    std::string text;  // as on the event's line, e.g. "beacon from KD6HWZ in CN86QV, ..."
};

// Groups the events into connected transmissions (a run of data frames,
// ended by a connection header, a gap of more than 30 s, or the end; exact
// repeats dropped) and the broadcasts heard.  phrases may be null.
void transmissions(const std::vector<Event>& events, const Phrases* phrases, std::vector<Transmission>& runs,
                   std::vector<HeardBroadcast>& broadcasts);

// Every way a transmission's data may read: as put together, then with each
// combination of the unsure frames put back in (at most `limit` in all).
// `use` returns false to stop.
void readings(const Transmission& run, const std::function<bool(const std::string&)>& use, std::size_t limit = 1024);

// The messages in connected data, as chat programs frame them ("<length>
// <text>"); data not framed so comes back as one piece.  Bytes in, bytes out.
std::vector<std::string> chatMessages(const std::string& stream);

// One chat message -> what its control tags mean (Latin-1) and the text left.
void readChat(const std::string& message, std::vector<std::string>& notes, std::string& text);

struct ConversationLine {
    bool note;         // a tag's meaning (shown in parentheses), else text
    std::string line;  // printable UTF-8
};

// A transmission as lines to read: chat messages with what their tags mean.
std::vector<ConversationLine> conversation(const Transmission& run, std::size_t limit = 400);

// ---- carried files ----------------------------------------------------------

struct CarriedFile {
    CarriedFile() : complete(false) {}
    std::string name;      // as sent, cleaned as the original cleans it (Latin-1)
    bool complete;         // every byte arrived (the MD5 in the header proves it) and it unpacked
    std::string contents;  // when complete
    std::string note;      // what became of it
};

// Files carried in connected data: header <SF:name.VarAC_gzip|size|MD5>,
// then <SFB> and the whole gzipped file in base64.
std::vector<CarriedFile> filesIn(const std::string& stream);

struct SavedFile {
    std::string path;  // written there; "(file NAME)" for a file that could not be saved
    std::string what;  // what it is
};

// Writes what was received into `folder` (made if missing): each connected
// transmission's data as <stem>-<start>s[-CALLER].bin, each complete file it
// carried, and the broadcasts as <stem>-broadcasts.txt, where stem is the
// recording's name without folder and extension.  False (and why) on a
// write error; `saved` lists what was done until then.
bool saveTransmissions(const std::vector<Event>& events, const Phrases* phrases, const std::string& folder,
                       const std::string& recordingName, std::vector<SavedFile>& saved, std::string& error);

// ---- text -------------------------------------------------------------------

// Latin-1 bytes -> printable UTF-8 ('?' for C0, DEL and C1 controls).
std::string printable(const std::string& latin1);
// A name from the air -> a safe file name: [A-Za-z0-9._-] only, no leading
// dot, at most 120 characters, "file" if nothing is left.
std::string safeFileName(const std::string& name);

}  // namespace vara
}  // namespace dec

#endif
