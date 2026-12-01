#pragma once

#include "MacFrameParser.h"
#include "WifiDiagnostics.h"

#include <chrono>
#include <complex>

enum class WifiPhyFormat;

namespace wifi {

using Sc16 = std::complex<int16_t>;
using ObservationTime = rx::ObservationTime;
using RxSettings = rx::Settings;

enum class Band { GHz24, GHz5 };

struct Channel
{
    Band band;
    unsigned number;
    unsigned frequency_mhz;

    double frequencyHz() const { return 1e6 * frequency_mhz; }
    bool operator==(const Channel&) const = default;
};

struct DwellContext
{
    Channel channel;
    uint64_t segment;
    RxSettings rx;
    ObservationTime acquisition_start;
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
    std::vector<double> packet_powers;
    std::vector<PacketDiagnostic> diagnostics;
    std::string error;
};

}
