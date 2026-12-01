#pragma once

#include "RxDiagnostics.h"

#include <string>
#include <utility>
#include <vector>

enum class WifiPhyFormat;

namespace wifi {

enum class Stage { Rx, Lltf, LSig, Classification, HtSig, Data, Ampdu, Fcs, Mac };

enum class Reason
{
    None, IqDiscontinuity, QueueDrop, ReceiverTimeout, ReceiverError,
    LltfRejected, LltfInsufficient, LsigRate, LsigReserved, LsigParity, LsigInsufficient, LsigOther,
    UnknownFormat, FormatInsufficient, HtCrc, HtConstellation, HtReserved, HtInvalidMcs,
    HtUnsupportedMcs, HtBandwidth, HtStreams, HtCoding, HtStbc, HtInsufficient, HtOther,
    DataInsufficient, DataChannel, DataPilots, DataDescramble, DataParameters, DataDuration, DataTraining,
    AmpduDelimiter, AmpduTruncated, AmpduEmpty, FcsInvalid, MacTruncated, MacInvalid,
    SettingsChanged, LltfDuplicate, MpduVerified, Count
};

struct ReasonInfo { Stage stage; const char* name; };
inline constexpr ReasonInfo reasons[] = {
    {Stage::Rx, "none"}, {Stage::Rx, "iq_discontinuity"}, {Stage::Rx, "queue_drop"},
    {Stage::Rx, "receiver_timeout"}, {Stage::Rx, "receiver_error"},
    {Stage::Lltf, "lltf_rejected"}, {Stage::Lltf, "lltf_insufficient"},
    {Stage::LSig, "lsig_rate"}, {Stage::LSig, "lsig_reserved"}, {Stage::LSig, "lsig_parity"},
    {Stage::LSig, "lsig_insufficient"}, {Stage::LSig, "lsig_other"},
    {Stage::Classification, "unknown_format"}, {Stage::Classification, "format_insufficient"},
    {Stage::HtSig, "ht_crc"}, {Stage::HtSig, "ht_constellation"}, {Stage::HtSig, "ht_reserved"},
    {Stage::HtSig, "ht_invalid_mcs"}, {Stage::HtSig, "ht_unsupported_mcs"}, {Stage::HtSig, "ht_bandwidth"},
    {Stage::HtSig, "ht_streams"}, {Stage::HtSig, "ht_coding"}, {Stage::HtSig, "ht_stbc"},
    {Stage::HtSig, "ht_insufficient"}, {Stage::HtSig, "ht_other"},
    {Stage::Data, "data_insufficient"}, {Stage::Data, "data_channel"}, {Stage::Data, "data_pilots"},
    {Stage::Data, "data_descramble"}, {Stage::Data, "data_parameters"}, {Stage::Data, "data_duration"},
    {Stage::Data, "data_training"},
    {Stage::Ampdu, "ampdu_delimiter"}, {Stage::Ampdu, "ampdu_truncated"}, {Stage::Ampdu, "ampdu_empty"},
    {Stage::Fcs, "fcs_invalid"}, {Stage::Mac, "mac_truncated"}, {Stage::Mac, "mac_invalid"},
    {Stage::Rx, "settings_changed"}, {Stage::Lltf, "lltf_duplicate"}, {Stage::Mac, "mpdu_verified"}
};
static_assert(std::size(reasons) == static_cast<size_t>(Reason::Count));

inline const char* stageName(Stage stage)
{
    switch (stage)
    {
    case Stage::Rx: return "RX";
    case Stage::Lltf: return "L-LTF";
    case Stage::LSig: return "L-SIG";
    case Stage::Classification: return "Classification";
    case Stage::HtSig: return "HT-SIG";
    case Stage::Data: return "DATA";
    case Stage::Ampdu: return "A-MPDU";
    case Stage::Fcs: return "MAC FCS";
    case Stage::Mac: return "MAC";
    }
    return "";
}

inline constexpr std::array cfo_edges_hz{-200000, -100000, -25000, 0, 25000, 100000, 200000};

struct Distribution
{
    uint64_t count = 0;
    double sum = 0, minimum = 0, maximum = 0;
    void add(double value)
    {
        minimum = count ? (std::min)(minimum, value) : value;
        maximum = count ? (std::max)(maximum, value) : value;
        sum += value;
        ++count;
    }
    Distribution& operator+=(const Distribution& other)
    {
        if (other.count)
        {
            minimum = count ? (std::min)(minimum, other.minimum) : other.minimum;
            maximum = count ? (std::max)(maximum, other.maximum) : other.maximum;
            count += other.count;
            sum += other.sum;
        }
        return *this;
    }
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
    uint64_t data_attempts = 0;
    uint64_t psdus = 0;
    uint64_t fcs_passed = 0;
    uint64_t fcs_failed = 0;
    uint64_t interrupted_ppdus = 0;
    Distribution cfo, snr;
    std::array<uint64_t, cfo_edges_hz.size() + 1> cfo_bins{};
    std::array<uint64_t, static_cast<size_t>(Reason::Count)> outcomes{};

    uint64_t classified() const { return legacy_ppdus + ht_ppdus; }
    uint64_t unclassified() const { return lltf_confirmed - classified(); }
    uint64_t verifiedMpdus() const { return legacy_mpdus + ht_mpdus; }
    uint64_t count(Reason reason) const { return outcomes[static_cast<size_t>(reason)]; }
    void add(Reason reason) { ++outcomes[static_cast<size_t>(reason)]; }
    uint64_t failures(Stage stage) const
    {
        uint64_t result = 0;
        for (size_t i = 1; i < std::size(reasons); ++i)
        {
            const auto code = static_cast<Reason>(i);
            if (reasons[i].stage == stage && (code < Reason::HtUnsupportedMcs || code > Reason::HtStbc) &&
                code != Reason::MpduVerified && code != Reason::LltfDuplicate)
                result += outcomes[i];
        }
        return result;
    }

    void addCfo(double hz)
    {
        if (std::isfinite(hz))
        {
            cfo.add(hz);
            ++cfo_bins[std::upper_bound(cfo_edges_hz.begin(), cfo_edges_hz.end(), hz) - cfo_edges_hz.begin()];
        }
    }
    PhyStatistics& operator+=(const PhyStatistics& rhs);
};

struct PacketDiagnostic
{
    uint64_t segment = 0;
    uint64_t sample_index = 0;
    std::string message;
    Reason reason = Reason::None;
    unsigned channel = 0;
    double frequency_hz = 0;
    rx::ObservationTime timestamp{};
    std::optional<WifiPhyFormat> phy;
    std::optional<double> lstf_correlation, lltf_correlation, cfo_hz, power, snr_db;
    bool discontinuity = false;
};

inline constexpr size_t diagnostic_history_limit = 64;

inline void remember(std::vector<PacketDiagnostic>& events, PacketDiagnostic event)
{
    if (events.size() == diagnostic_history_limit)
        events.erase(events.begin());
    events.push_back(std::move(event));
}

inline PacketDiagnostic diagnostic(uint64_t segment, uint64_t sample, const rx::SegmentContext& context,
                                   Reason reason, std::string_view message, bool discontinuity = false)
{
    PacketDiagnostic event{};
    event.segment = segment;
    event.sample_index = sample;
    event.message = message;
    event.reason = reason;
    event.channel = context.channel;
    event.frequency_hz = context.settings.frequency_hz;
    event.timestamp = context.start;
    if (context.settings.rate_hz > 0)
        event.timestamp += std::chrono::duration_cast<rx::ObservationTime::duration>(
            std::chrono::duration<double>(sample / context.settings.rate_hz));
    event.discontinuity = discontinuity;
    return event;
}

}
