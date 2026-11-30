#pragma once

#include "MacFrameParser.h"

#include <chrono>
#include <complex>

enum class WifiPhyFormat;

namespace wifi {

using Sc16 = std::complex<int16_t>;
using ObservationTime = std::chrono::system_clock::time_point;

enum class Band { GHz24, GHz5 };

struct Channel
{
    Band band;
    unsigned number;
    unsigned frequency_mhz;

    double frequencyHz() const { return 1e6 * frequency_mhz; }
    bool operator==(const Channel&) const = default;
};

struct RxSettings
{
    double frequency_hz = 0;
    double rate_hz = 0;
    double rx_gain_db = 0;
};

struct DwellContext
{
    Channel channel;
    uint64_t segment;
    RxSettings rx;
    ObservationTime acquisition_start;
};

struct PhyStatistics
{
    uint64_t lstf_candidates = 0;
    uint64_t lltf_confirmed = 0;
    uint64_t valid_lsig = 0;
    uint64_t legacy_ppdus = 0;
    uint64_t ht_ppdus = 0;
    uint64_t unsupported_ht = 0;
    uint64_t legacy_mpdus = 0;
    uint64_t ht_mpdus = 0;

    uint64_t unclassified() const { return lltf_confirmed - legacy_ppdus - ht_ppdus; }
    uint64_t verifiedMpdus() const { return legacy_mpdus + ht_mpdus; }
    PhyStatistics& operator+=(const PhyStatistics& rhs);
};

struct SampleInterval
{
    uint64_t first, end; // Half-open, relative to the dwell start.
};

struct VerifiedMpdu
{
    uint64_t ppdu_start;
    size_t subframe;
    WifiPhyFormat phy;
    MacFrameType type;
    uint8_t subtype;
    std::optional<MacAddress> ta, ra;
    double lltf_power;
};

struct DwellDecode
{
    PhyStatistics phy;
    std::vector<SampleInterval> occupied;
    std::vector<VerifiedMpdu> mpdus;
    std::string error;
};

}
