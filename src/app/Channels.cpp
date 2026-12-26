// ============================================================================
//  TUIRadio - a terminal software-defined radio receiver, in C++11.
//  Based on OFFgrid-SDR by diddy-boy (https://github.com/solariun/offgrid-sdr).
//  SPDX-License-Identifier: GPL-3.0-or-later
// ----------------------------------------------------------------------------
//  File:   src/app/Channels.cpp
//  Layer:  Application (where each decoder's signals are)
//
//  What this file does
//  -------------------
//  The channel tables of Channels.h.  The frequencies are the ones AUTO
//  knows (src/dsp/AutoMode.cpp, from the browser version), the FT8 / FT4
//  dials of src/decoders/Ft8.cpp and the DAB channels of Bands.cpp, with
//  names; a few more where the decoder reads a well-known service (the DWD's
//  RTTY weather, the QRP CW frequencies, HF APRS, the ISS).
// ============================================================================
#include "Channels.h"

#include <map>

#include "Bands.h"
#include "../decoders/Ft8.h"
#include "../decoders/IsdbtTv.h"
#include "../decoders/Dvbt2Tv.h"

namespace app {

namespace {

struct Row {
    const char* name;
    double khz;
};

std::vector<Channel> rows(const Row* r, std::size_t n) {
    std::vector<Channel> v;
    for (std::size_t i = 0; i < n; ++i) {
        Channel c;
        c.name = r[i].name;
        c.hz = r[i].khz * 1e3;
        v.push_back(c);
    }
    return v;
}

#define ROWS(a) rows(a, sizeof(a) / sizeof((a)[0]))

const Row kLte[] = {{"Band 20 low (EU)", 796000},     {"Band 20 middle (EU)", 806000}, {"Band 20 high (EU)", 816000},
                    {"Band 8 low", 931000},          {"Band 8 middle", 942500},       {"Band 8 high", 954000},
                    {"Band 3 low", 1811000},         {"Band 3 middle", 1842500},      {"Band 3 high", 1874000},
                    {"Band 1 low", 2116000},         {"Band 1 high", 2164000},        {"Band 7 (EU)", 2650000},
                    {"Band 5 (Americas)", 881500},   {"Band 12 (US)", 737500},        {"Band 13 (US)", 751000},
                    {"Band 14 FirstNet", 763000},    {"Band 2 PCS", 1960000},         {"Band 66 AWS", 2145000},
                    {"Starlink direct to cell", 1992500}, {"Band 40 (Asia)", 2350000}, {"Band 41 (US)", 2593000}};
const Row kGsm[] = {{"GSM 900 low", 937000},     {"GSM 900 middle", 947400},   {"GSM 900 high", 957800},
                    {"E-GSM 900", 926800},       {"GSM 1800 low", 1807000},    {"GSM 1800 middle", 1842400},
                    {"GSM 1800 high", 1878000},  {"GSM 850 (Americas)", 881400}, {"GSM 1900 (Americas)", 1960000}};
const Row kNr[] = {{"n28 (EU, Asia)", 773000},   {"n1", 2140000},              {"n3", 1842500},
                   {"n78 low", 3420000},         {"n78 middle", 3550000},      {"n78 high", 3700000},
                   {"n71 (US)", 634500},         {"n41 (US)", 2593000},        {"n77 C band (US)", 3840000},
                   {"n79 (Asia)", 4900000}};
const Row kBle[] = {{"Channel 37", 2402000}, {"Channel 38", 2426000}, {"Channel 39", 2480000}};
const Row kSdars[] = {{"Sirius TDM 1", 2322293}, {"Sirius TDM 2", 2330207}, {"XM 1A", 2333465},
                      {"XM 2A", 2335305},        {"XM 2B", 2342205},        {"XM 1B", 2344045}};
const Row kPager[] = {{"P2000 (NL) FLEX", 169650},    {"POCSAG DAPNET", 439987.5},     {"POCSAG (UK) 153", 153350},
                      {"POCSAG (UK) 138", 138175},    {"e*Message (DE)", 466075},      {"BOS (DE) 448", 448425},
                      {"US medical 152", 152007.5},   {"US medical 157", 157450},      {"US FLEX 929", 929662.5},
                      {"US FLEX 931", 931937.5}};
const Row kTetra[] = {{"Emergency services (EU)", 390012.5}, {"Emergency services (EU)", 392500}, {"Civil (EU)", 420012.5},
                      {"Civil (EU)", 427500}};
const Row kP25[] = {{"7CALL50 (US)", 769243.75}, {"7CALL70 (US)", 773256.25}};
const Row kDmr[] = {{"Simplex calling (EU)", 433450}, {"dPMR / DMR 446", 446103.125}, {"Simplex (US)", 441000},
                    {"Simplex 2 m", 145790}};
const Row kCw[] = {{"160 m QRP", 1836},   {"80 m QRP", 3560},    {"40 m QRP", 7030},    {"30 m QRP", 10116},
                   {"20 m QRP", 14060},   {"17 m QRP", 18086},   {"15 m QRP", 21060},   {"12 m QRP", 24906},
                   {"10 m QRP", 28060},   {"6 m QRP", 50060}};
const Row kRtty[] = {{"DWD weather, LW", 147.3},  {"DWD weather", 4583},      {"DWD weather", 7646},
                     {"DWD weather", 10100.8},     {"DWD weather", 11039},     {"DWD weather", 14467.3},
                     {"160 m", 1838},              {"80 m", 3590},             {"40 m", 7040},
                     {"30 m", 10140},              {"20 m", 14080},            {"17 m", 18100},
                     {"15 m", 21080},              {"12 m", 24920},            {"10 m", 28080}};
const Row kPsk[] = {{"160 m", 1838}, {"80 m", 3580},   {"40 m", 7040},   {"40 m (R2)", 7070}, {"30 m", 10142},
                    {"20 m", 14070}, {"17 m", 18100},  {"15 m", 21070},  {"12 m", 24920},     {"10 m", 28120}};
const Row kNavtex[] = {{"International", 518}, {"National", 490}, {"HF NAVTEX", 4209.5}};
const Row kDsc[] = {{"2 MHz distress", 2187.5}, {"4 MHz distress", 4207.5},  {"6 MHz distress", 6312},
                    {"8 MHz distress", 8414.5}, {"12 MHz distress", 12577},  {"16 MHz distress", 16804.5}};
const Row kFax[] = {{"DWD Hamburg", 3855},       {"DWD Hamburg", 7880},       {"DWD Hamburg", 13882.5},
                    {"Northwood UK", 2618.5},    {"Northwood UK", 4610},      {"Northwood UK", 8040},
                    {"Northwood UK", 11086.5},   {"Boston NOAA", 4235},       {"Boston NOAA", 6340.5},
                    {"Boston NOAA", 9110},       {"Boston NOAA", 12750},      {"New Orleans", 4317.9},
                    {"New Orleans", 8503.9},     {"New Orleans", 12789.9},    {"New Orleans", 17146.4},
                    {"Point Reyes", 4346},       {"Point Reyes", 8682},       {"Point Reyes", 12786},
                    {"Point Reyes", 17151.2},    {"Point Reyes", 22527},      {"Kodiak", 2054},
                    {"Kodiak", 4298},            {"Kodiak", 8459},            {"Kodiak", 12410.6},
                    {"Honolulu", 9982.5},        {"Honolulu", 11090},         {"Honolulu", 16135}};
const Row kSstv[] = {{"80 m", 3845},   {"40 m", 7171},    {"20 m", 14230},  {"20 m", 14233},
                     {"15 m", 21340},  {"10 m", 28680},   {"ISS", 145800}};
const Row kTime[] = {{"WWV / WWVH", 2500}, {"CHU Canada", 3330},  {"RWM Russia", 4996},  {"WWV / WWVH", 5000},
                     {"CHU Canada", 7850}, {"RWM Russia", 9996},  {"WWV / WWVH", 10000}, {"CHU Canada", 14670},
                     {"RWM Russia", 14996}, {"WWV / WWVH", 15000}, {"WWV", 20000},       {"WWV", 25000}};
const Row kAx25[] = {{"APRS Europe, Africa", 144800}, {"APRS N. America", 144390}, {"APRS Australia", 145175},
                     {"APRS New Zealand", 144575},    {"APRS Argentina", 144930},  {"APRS Brazil", 145570},
                     {"APRS Asia", 144640},           {"APRS Asia", 144660},       {"ISS digipeater", 145825},
                     {"HF APRS, 300 Bd", 10147.6}};
const Row kAcars[] = {{"Worldwide primary", 131550}, {"Europe primary", 131725}, {"Europe", 131525},
                      {"Europe", 131825},            {"Europe", 136900},         {"Europe", 136750},
                      {"N. America", 130025},        {"N. America", 129125},     {"N. America", 130450},
                      {"N. America", 136800},        {"Japan", 131450}};
// VDL2 and AIS read every channel at once from one dial (DecoderPlan.h)
const Row kVdl2[] = {{"All channels 136.6-137", 136800}};
const Row kAis[] = {{"AIS 1 + 2 (161.975/162.025)", 162000}};
const Row kWspr[] = {{"2200 m", 136},     {"630 m", 474.2},   {"160 m", 1836.6},  {"80 m", 3568.6},  {"60 m", 5287.2},
                     {"40 m", 7038.6},    {"30 m", 10138.7},  {"20 m", 14095.6},  {"17 m", 18104.6}, {"15 m", 21094.6},
                     {"12 m", 24924.6},   {"10 m", 28124.6},  {"6 m", 50293},     {"2 m", 144489}};
// JS8Call's dials (its FrequencyList defaults)
const Row kJs8[] = {{"160 m", 1842},   {"80 m", 3578},    {"40 m", 7078},    {"30 m", 10130},   {"20 m", 14078},
                    {"17 m", 18104},  {"15 m", 21078},   {"12 m", 24922},   {"10 m", 28078},   {"6 m", 50318},
                    {"2 m", 144178}};
// FreeDV's calling frequencies (USB; freedv-gui's list and the FreeDV
// Reporter's usual activity)
const Row kFreeDv[] = {{"80 m", 3625},   {"80 m (EU)", 3643}, {"60 m", 5403.5}, {"40 m", 7177},  {"20 m", 14236},
                       {"17 m", 18118},  {"15 m", 21313},     {"12 m", 24933},  {"10 m", 28330}};
// DATV: QO-100's wide-band beacon (DVB-S2, 1.5 MS/s; on the dial with an
// LNB offset of -9750 MHz, D56).  Others to be added as Gustavo confirms them.
const Row kDatv[] = {{"QO-100 beacon", 10491500}};  // (kHz)
// the Feld Hell Club's activity frequencies
const Row kHell[] = {{"160 m", 1837.5},  {"80 m", 3577.5},   {"40 m", 7077.5},   {"30 m", 10137.5},
                     {"20 m", 14077.5},  {"17 m", 18102.5},  {"15 m", 21077.5},  {"12 m", 24927.5},
                     {"10 m", 28077.5}};
// DRM: the broadcast bands it is heard in (stations and schedules change each season)
const Row kDrm[] = {{"MW (India, Europe)", 1000}, {"75 m", 3950},   {"60 m", 4900},   {"49 m", 6050},
                    {"41 m", 7400},              {"31 m", 9600},   {"25 m", 11800},  {"22 m", 13700},
                    {"19 m", 15400},             {"16 m", 17700},  {"13 m", 21600},  {"11 m", 25800}};
// VARA HF: the Winlink (automatic) segments, a dial in each; gateways' own lists are exact
const Row kVara[] = {{"80 m Winlink", 3590},   {"40 m Winlink", 7102},  {"30 m Winlink", 10145},
                     {"20 m Winlink", 14105},  {"17 m Winlink", 18107}, {"15 m Winlink", 21095},
                     {"12 m Winlink", 24927},  {"10 m Winlink", 28150}};
// Meshtastic: the LongFast default channel's slot in each region (djb2("LongFast") mod
// the region's 250 kHz channels, as the firmware picks it)
const Row kMesh[] = {{"US 915", 906875},     {"EU 868", 869525},   {"EU 433", 433875},   {"ANZ 915", 919875},
                     {"CN 470", 478875},     {"JP 920", 925675},   {"KR 920", 922875},   {"TW / TH 920", 923875},
                     {"RU 868", 869075},     {"IN 865", 865875},   {"NZ 865", 864875},   {"UA 868", 868375},
                     {"MY 919", 922875},     {"SG 923", 917875},   {"PH 915", 917875}};
// LoRa: LoRa APRS and LoRaWAN's common channels (the plan sets SF / sync word for each)
const Row kLora[] = {{"LoRa APRS (EU) SF12", 433775}, {"LoRaWAN EU 868.1", 868100}, {"LoRaWAN EU 868.3", 868300},
                     {"LoRaWAN EU 868.5", 868500},    {"LoRaWAN EU 867.1", 867100}, {"LoRaWAN EU 867.3", 867300},
                     {"LoRaWAN EU 867.5", 867500},    {"LoRaWAN EU RX2", 869525},   {"LoRaWAN EU 433.175", 433175},
                     {"LoRaWAN US sb2 903.9", 903900}, {"LoRaWAN US sb2 904.1", 904100}, {"LoRaWAN US sb2 904.3", 904300},
                     {"LoRaWAN US sb2 904.5", 904500}, {"LoRaWAN AU sb2 916.8", 916800}, {"LoRaWAN AS 923.2", 923200},
                     {"LoRaWAN AS 923.4", 923400},    {"LoRaWAN IN 865.0625", 865062.5}};
// D-STAR: simplex DV calling frequencies (repeaters: their own outputs)
const Row kDstar[] = {{"DV calling IARU R1 2 m", 145375}, {"DV calling IARU R1 70 cm", 433450},
                      {"DV simplex US 2 m", 145670}};
const Row kAdsb[] = {{"ADS-B / Mode S", 1090000}};
const Row kGnss[] = {{"GPS L1 C/A", 1575420}};  // (kHz)

std::vector<Channel> ftx(const std::vector<dec::FtxDial>& d) {
    std::vector<Channel> v;
    for (std::size_t i = 0; i < d.size(); ++i) {
        Channel c;
        c.name = d[i].band;
        c.hz = d[i].hz;
        v.push_back(c);
    }
    return v;
}

std::vector<Channel> make(dec::Kind k) {
    switch (k) {
        case dec::Kind::Cw: return ROWS(kCw);
        case dec::Kind::Rtty: return ROWS(kRtty);
        case dec::Kind::Psk: return ROWS(kPsk);
        case dec::Kind::Navtex: return ROWS(kNavtex);
        case dec::Kind::Dsc: return ROWS(kDsc);
        case dec::Kind::Fax: return ROWS(kFax);
        case dec::Kind::Sstv: return ROWS(kSstv);
        case dec::Kind::Time: return ROWS(kTime);
        case dec::Kind::Ax25: return ROWS(kAx25);
        case dec::Kind::Acars: return ROWS(kAcars);
        case dec::Kind::Vdl2: return ROWS(kVdl2);
        case dec::Kind::Ais: return ROWS(kAis);
        case dec::Kind::Ft8: return ftx(dec::ft8Dials());
        case dec::Kind::Ft4: return ftx(dec::ft4Dials());
        case dec::Kind::Wspr: return ROWS(kWspr);
        case dec::Kind::Js8: return ROWS(kJs8);
        case dec::Kind::FreeDv: return ROWS(kFreeDv);
        case dec::Kind::Adsb: return ROWS(kAdsb);
        case dec::Kind::Hell: return ROWS(kHell);
        case dec::Kind::Drm: return ROWS(kDrm);
        case dec::Kind::Vara: return ROWS(kVara);
        case dec::Kind::Lora: return ROWS(kLora);
        case dec::Kind::Meshtastic: return ROWS(kMesh);
        case dec::Kind::Dstar: return ROWS(kDstar);
        case dec::Kind::Dab: {
            std::vector<Channel> v;
            const std::vector<DabChannel>& d = dabChannels();
            for (std::size_t i = 0; i < d.size(); ++i) {
                Channel c;
                c.name = d[i].name;
                c.hz = d[i].hz;
                v.push_back(c);
            }
            return v;
        }
        case dec::Kind::Isdbt: {
            std::vector<Channel> v;
            const std::vector<dec::TvChannel>& d = dec::isdbtChannels();
            for (std::size_t i = 0; i < d.size(); ++i) {
                Channel c;
                c.name = "TV " + std::to_string(d[i].number);
                c.hz = d[i].hz;
                v.push_back(c);
            }
            return v;
        }
        case dec::Kind::Dvbt2: {
            std::vector<Channel> v;
            const std::vector<dec::TvChannel>& d = dec::dvbtChannels();
            for (std::size_t i = 0; i < d.size(); ++i) {
                Channel c;
                c.name = "TV " + std::to_string(d[i].number);
                c.hz = d[i].hz;
                v.push_back(c);
            }
            return v;
        }
        case dec::Kind::Datv: return ROWS(kDatv);
        case dec::Kind::Gnss: return ROWS(kGnss);
        case dec::Kind::Lte: return ROWS(kLte);
        case dec::Kind::Nr: return ROWS(kNr);
        case dec::Kind::Gsm: return ROWS(kGsm);
        case dec::Kind::Ble: return ROWS(kBle);
        case dec::Kind::Sdars: return ROWS(kSdars);
        case dec::Kind::Pager: return ROWS(kPager);
        case dec::Kind::Tetra: return ROWS(kTetra);
        case dec::Kind::P25: return ROWS(kP25);
        case dec::Kind::Dmr: return ROWS(kDmr);
        default: return std::vector<Channel>();  // SpeedX, MTX: none yet
    }
}

}  // namespace

const std::vector<Channel>& channelsFor(dec::Kind kind) {
    static std::map<int, std::vector<Channel> > cache;  // (built once, from the interface's thread)
    std::map<int, std::vector<Channel> >::iterator i = cache.find(static_cast<int>(kind));
    if (i == cache.end()) i = cache.insert(std::make_pair(static_cast<int>(kind), make(kind))).first;
    return i->second;
}

std::string channelsNote(dec::Kind kind) {
    switch (kind) {
        case dec::Kind::Cw: return "QRP calling frequencies; CW is in the bottom of every band";
        case dec::Kind::Rtty: return "DWD (Germany) weather, 50 Bd; amateur RTTY dials";
        case dec::Kind::Psk: return "PSK31 activity centres";
        case dec::Kind::Navtex: return "coast stations' broadcasts";
        case dec::Kind::Dsc: return "ships' calls, MF/HF distress channels";
        case dec::Kind::Hell: return "Feld Hell activity frequencies";
        case dec::Kind::Fax: return "weather fax stations";
        case dec::Kind::Sstv: return "SSTV calling frequencies; the ISS on events";
        case dec::Kind::Time: return "time stations";
        case dec::Kind::Ax25: return "APRS (1200 Bd on VHF, 300 Bd on HF)";
        case dec::Kind::Acars: return "VHF ACARS channels";
        case dec::Kind::Vdl2: return "VDL2: one dial covers every channel";
        case dec::Kind::Ais: return "AIS: one dial covers both channels";
        case dec::Kind::Ft8: return "FT8 dials";
        case dec::Kind::Ft4: return "FT4 dials";
        case dec::Kind::Wspr: return "WSPR dials";
        case dec::Kind::Js8: return "JS8Call dials";
        case dec::Kind::FreeDv: return "FreeDV calling frequencies (USB)";
        case dec::Kind::Dab: return "DAB Band III channels";
        case dec::Kind::Drm: return "broadcast bands with DRM; check the stations' schedules";
        case dec::Kind::Vara: return "Winlink segments; gateways list their exact dials";
        case dec::Kind::Adsb: return "aircraft on 1090 MHz";
        case dec::Kind::SpeedX: return "none yet: SpeedX is still being settled";
        case dec::Kind::Mtx: return "none yet: MTX has no calling frequencies";
        case dec::Kind::Lora: return "LoRa APRS and LoRaWAN channels";
        case dec::Kind::Meshtastic: return "LongFast default channel, by region";
        case dec::Kind::Dstar: return "DV simplex calling; repeaters on their outputs";
        case dec::Kind::Isdbt: return "Brazil ISDB-Tb channels (VHF 7-13, UHF 14-51)";
        case dec::Kind::Dvbt2: return "Europe TV channels (VHF 5-12, UHF 21-48)";
        case dec::Kind::Datv: return "DATV (QO-100 with an LNB)";
        case dec::Kind::Gnss: return "GPS L1 C/A: an active antenna on the bias-tee";
        case dec::Kind::Lte: return "LTE: every carrier in 13 MHz around the dial is found";
        case dec::Kind::Nr: return "5G: every cell in 13 MHz around the dial is found";
        case dec::Kind::Gsm: return "GSM: every cell in 3.7 MHz around the dial is found";
        case dec::Kind::Ble: return "Bluetooth LE's three advertising channels";
        case dec::Kind::Sdars: return "North America: the satellites' carriers";
        case dec::Kind::Pager: return "paging: fire, ambulance, hospitals; look up your region's";
        case dec::Kind::Tetra: return "TETRA downlinks every 25 kHz: look for steady carriers";
        case dec::Kind::P25: return "P25: control channels are the steady carriers";
        case dec::Kind::Dmr: return "DMR: repeaters on their outputs";
    }
    return std::string();
}

}  // namespace app
