// ============================================================================
//  tuiradio-decoders - reusable C++11 decoders for radio text and picture
//  modes (part of TUIRadio, https://github.com/solariun/TUIRadio).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/decoders/Js8Message.h
//  Layer:  Library libtuiradio-decoders (public header)
//
//  What this file does
//  -------------------
//  JS8 (JS8Call) message layer, namespace dec::js8: turns the 12-character
//  frames the JS8 modem decodes (72 bits, 6 per character over
//  "0-9A-Za-z-+") and their 3-bit transmission type into what JS8Call shows,
//  and builds the frames for a message to send.  A port of JS8Call's
//  varicode.cpp (packing / unpacking, tables, buildMessageFrames), jsc.cpp
//  (the JSC dictionary compression) and decodedtext.cpp (the unpack order and
//  display text), by Jordan Sherer KN4CRD and the JS8Call contributors,
//  GPL-3.0-or-later (https://github.com/js8call/js8call).  The JSC
//  dictionary itself is generated data (Js8JscData.h, data/js8/).
//
//  Frames (the first 3 of the 72 bits, unless bits3 has TxData):
//      000 heartbeat / CQ       [3][50 callsign][11+5 grid|flag][3 hb/cq #]
//      001 compound             [3][50 callsign][16 grid]
//      010 compound directed    [3][50 callsign][16 command + SNR]
//      011 directed             [3][28 from][28 to][5 cmd][2 /P][6 number]
//      1cx data (normal)        c: 1 = JSC compressed, 0 = huffman
//      TxData set: fast data    all 72 bits JSC compressed
//
//  Text: every std::string here that carries message text is UTF-8 (JSC
//  words are Latin-1 and come out as UTF-8).  Text to send is taken to
//  Latin-1 first, as JS8Call's QString::toLatin1() does: a character
//  outside Latin-1 (or a byte that is not UTF-8) becomes '?'.
//
//  Nothing here throws on bad input: functions return false or empty.
// ============================================================================
#ifndef TUIRADIO_DECODERS_JS8MESSAGE_H
#define TUIRADIO_DECODERS_JS8MESSAGE_H

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace dec {
namespace js8 {

// Varicode::TransmissionType: the 3 bits the modem carries next to a frame.
enum TransmissionType {
    TxNormal = 0,  // any other frame of a message
    TxFirst = 1,   // the first frame of a message
    TxLast = 2,    // the last frame of a message
    TxData = 4     // flagged: a fast data frame (no frame-type header)
};

// Varicode::SubmodeType (buildFrames: Normal sends the older data frames,
// the others fast data frames).
enum VaricodeSubmode { SubmodeNormal = 0, SubmodeFast = 1, SubmodeTurbo = 2, SubmodeSlow = 4, SubmodeUltra = 8 };

// Varicode::FrameType.  DecodedText calls every data frame FrameData; here a
// JSC-compressed one (normal with the compressed bit, or fast data) is
// DataCompressed and a huffman one Data.
enum class FrameType : unsigned char {
    Heartbeat = 0,
    Compound = 1,
    CompoundDirected = 2,
    Directed = 3,
    Data = 4,
    DataCompressed = 6,
    Unknown = 255
};

// One decoded frame, as DecodedText holds it.
struct Frame {
    FrameType type;
    std::string text;   // DecodedText::message(): "K1ABC: @ALLCALL CQ CQ CQ FN42 ",
                        // "K1ABC: W2XYZ SNR -12 ", data text; frames of one
                        // message concatenate (JS8Call keeps the trailing space)
    std::string from;   // sender ("<....>" when a compound frame carries it)
    std::string to;     // addressee: callsign or @GROUP; "@ALLCALL" for CQ, "@HB" for HB
    std::string cmd;    // command without its leading space: "SNR", "SNR?", "?", "HEARTBEAT", "CQ DX"
    std::string num;    // the number: an SNR "-12" / "+05" or a plain number
    std::string grid;   // 4-character locator when the frame has one
    std::string extra;  // DecodedText::extra(): heartbeat grid, compound " FN42" or " SNR -12"
    bool isHeartbeat;   // heartbeat or CQ frame
    bool isCq;          // DecodedText::isAlt(): the heartbeat frame is a CQ
    bool isData;        // a data frame (text continues a message)
    std::string frame;  // the 12 characters as received
    int bits3;          // the transmission type as received
    Frame();
};

// Unpacks one frame the way DecodedText does: fast data (only when bits3 has
// TxData), data, heartbeat, compound, directed, the first that works.  False
// (type Unknown, text = the frame) if none does or the frame is not 12
// characters of the frame alphabet.
bool unpackFrame(const std::string& frame12, int bits3, Frame& out);

// buildMessageFrames' extra output.
struct MessageInfo {
    std::string dirTo, dirCmd, dirNum;
};

// Varicode::buildMessageFrames: the frames (12 characters, bits3) that send
// `text` from `mycall` (grid `mygrid`, used when a compound callsign needs a
// compound frame).  selectedCall is prepended as JS8Call does when a station
// is selected; forceIdentify adds "MYCALL: " to a bare data message;
// forceData sends everything as data.  Empty if the text cannot be sent
// (JS8Call would loop for ever there).
std::vector<std::pair<std::string, int> > buildFrames(const std::string& mycall, const std::string& mygrid,
                                                      const std::string& text,
                                                      const std::string& selectedCall = std::string(),
                                                      bool forceIdentify = false, bool forceData = false,
                                                      int submode = SubmodeNormal, MessageInfo* info = 0);

// ---- Lower level: Varicode's functions, same names and semantics ----------

// The frame's 72 bits: 64 + 8 (6 bits per character).  unpack72bits is false
// for a character outside the alphabet or a short string.
bool unpack72bits(const std::string& text, std::uint64_t& value, std::uint8_t& rem);
std::string pack72bits(std::uint64_t value, std::uint8_t rem);

// Base-41 text for numbers ("0-9A-Z+-./?"): checksums.
std::uint16_t unpack16bits(const std::string& value);
std::string pack16bits(std::uint16_t packed);
std::uint32_t unpack32bits(const std::string& value);
std::string pack32bits(std::uint32_t packed);
std::uint64_t unpack64bits(const std::string& value);
std::string pack64bits(std::uint64_t packed);

std::uint32_t packAlphaNumeric22(const std::string& value, bool isFlag);
std::string unpackAlphaNumeric22(std::uint32_t packed, bool* isFlag);
std::uint64_t packAlphaNumeric50(const std::string& value);
std::string unpackAlphaNumeric50(std::uint64_t packed);

// Callsigns (28 bits; the groups and "<....>" are values past nbasecall).
std::uint32_t packCallsign(const std::string& value, bool* pPortable);
std::string unpackCallsign(std::uint32_t value, bool portable);

// Maidenhead locators (WSJT convention: longitude positive west).
std::string deg2grid(float dlong, float dlat);
void grid2deg(const std::string& grid, float& dlong, float& dlat);
std::uint16_t packGrid(const std::string& value);
std::string unpackGrid(std::uint16_t value);

std::uint8_t packNum(const std::string& num, bool* ok);
std::uint8_t packCmd(std::uint8_t cmd, std::uint8_t num, bool* pPackedNum);
std::uint8_t unpackCmd(std::uint8_t value, std::uint8_t* pNum);
std::string formatSNR(int snr);

// The directed command table (directed_cmds; keys have JS8Call's leading
// space, e.g. " SNR?", "?", " ").  commandValue: -2 if not a command.
int commandValue(const std::string& cmd);
std::string commandName(int value);  // directed_cmds.key(value): "" if none
bool isSNRCommand(const std::string& cmd);
bool isCommandAllowed(const std::string& cmd);
bool isCommandBuffered(const std::string& cmd);
int isCommandChecksumed(const std::string& cmd);  // 0, 16 or 32
bool isCommandAutoreply(const std::string& cmd);

bool isValidCallsign(const std::string& callsign, bool* pIsCompound);
bool isCompoundCallsign(const std::string& callsign);
bool isGroupAllowed(const std::string& group);
std::vector<std::string> parseCallsigns(const std::string& input);
std::vector<std::string> parseGrids(const std::string& input);

std::string cqString(int number);
std::string hbString(int number);
bool startsWithCQ(const std::string& text);
bool startsWithHB(const std::string& text);

// CRC-16/KERMIT and CRC-32/BZIP2 of the text's UTF-8 bytes, as 3 / 6 base-41
// characters (what buffered commands such as MSG append).
std::string checksum16(const std::string& input);
bool checksum16Valid(const std::string& checksum, const std::string& input);
std::string checksum32(const std::string& input);
bool checksum32Valid(const std::string& checksum, const std::string& input);

// Each frame kind (frames are 12 characters; pack* set *n to the number of
// characters of `text` they took, 0 when they cannot pack it).  The unpack*
// return JS8Call's QStringList parts, empty on failure.
std::string packHeartbeatMessage(const std::string& text, const std::string& callsign, int* n);
std::vector<std::string> unpackHeartbeatMessage(const std::string& frame, std::uint8_t* pType, bool* isAlt,
                                                std::uint8_t* pBits3);
std::string packCompoundMessage(const std::string& text, int* n);
std::vector<std::string> unpackCompoundMessage(const std::string& frame, std::uint8_t* pType, std::uint8_t* pBits3);
std::string packCompoundFrame(const std::string& callsign, std::uint8_t type, std::uint16_t num, std::uint8_t bits3);
std::vector<std::string> unpackCompoundFrame(const std::string& frame, std::uint8_t* pType, std::uint16_t* pNum,
                                             std::uint8_t* pBits3);
std::string packDirectedMessage(const std::string& text, const std::string& mycall, std::string* pTo,
                                bool* pToCompound, std::string* pCmd, std::string* pNum, int* n);
std::vector<std::string> unpackDirectedMessage(const std::string& frame, std::uint8_t* pType);
std::string packDataMessage(const std::string& text, int* n);
std::string unpackDataMessage(const std::string& frame);
std::string packFastDataMessage(const std::string& text, int* n);
std::string unpackFastDataMessage(const std::string& frame);

// The huffman code of the older data frames (hufftable).
std::vector<std::pair<int, std::vector<bool> > > huffEncode(const std::string& text);
std::string huffDecode(const std::vector<bool>& bits);

// JSC: (s,c)-dense coding of dictionary words (s = 7, c = 9, 4-bit bytes).
struct JscCodeword {
    std::vector<bool> bits;
    unsigned chars;  // characters of the text this codeword stands for
};
std::vector<JscCodeword> jscCompress(const std::string& text);
std::string jscDecompress(const std::vector<bool>& bits);
std::vector<bool> jscCodeword(std::uint32_t index, bool separate);
bool jscLookup(const std::string& word, std::uint32_t* index);  // prefix / whole-word match
bool jscExists(const std::string& word, std::uint32_t* index);  // whole-word match only
std::uint32_t jscSize();
std::string jscWord(std::uint32_t index);  // UTF-8; "" past the end

}  // namespace js8
}  // namespace dec

#endif
