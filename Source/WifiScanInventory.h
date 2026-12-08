#pragma once

#include "WifiScanTypes.h"

#include <filesystem>
#include <istream>
#include <map>
#include <ostream>
#include <tuple>

namespace wifi {

std::string_view bandName(Band band);
std::optional<Channel> wifiChannel(Band band, unsigned number);
std::vector<Channel> defaultScanChannels(Band band);
std::vector<Channel> readScanChannels(std::istream& settings, Band band);
std::vector<Channel> loadScanChannels(Band band);
bool isGroupAddress(const MacAddress& address);

struct NoiseEstimate
{
    std::optional<double> linear_power;
    size_t quiet_windows = 0;
    std::optional<double> dbfs() const;
};

class NoisePowerWindows
{
public:
    static constexpr size_t window_samples = 256;
    static constexpr size_t min_quiet_windows = 32;

    explicit NoisePowerWindows(size_t dwell_samples);
    void reset();
    void add(uint64_t first, std::span<const Sc16> samples, rx::SignalAccumulator* signal = nullptr,
             bool discontinuity = false);
    NoiseEstimate estimate(std::span<const SampleInterval> occupied) const;
    std::optional<double> peakPower() const { return peak_power_; }
    std::span<const double> linearWindowPowers() const { return powers_; }

private:
    std::vector<double> powers_;
    uint64_t next_sample_ = 0;
    uint64_t window_start_ = 0;
    uint64_t energy_ = 0;
    std::optional<double> peak_power_;
};

std::optional<double> powerDbfs(double power);
std::optional<double> packetSnr(double total_power, double noise_power);

struct SnrPeak
{
    double db;
    double rx_gain_db;
    uint64_t segment;
    ObservationTime timestamp;
};

struct SnrStatistics
{
    uint64_t measurements = 0;
    std::optional<SnrPeak> maximum;
    void add(double db, const DwellContext& dwell, ObservationTime timestamp);
};

struct ScanMacEntry
{
    Channel channel;
    MacAddress address;
    double frequency_mhz = 0;
    uint64_t ta_count = 0;
    uint64_t ra_count = 0;
    uint64_t frames = 0;
    ObservationTime last_seen{};
    MacFrameType last_type{};
    uint8_t last_subtype = 0;
    uint64_t legacy_count = 0;
    uint64_t ht_count = 0;
    SnrStatistics snr;

    std::string_view role() const;
};

using ReceptionStatistics = rx::Integrity;

struct MeasurementInterval
{
    uint64_t segment = 0;
    RxSettings settings;
    double duration_s = 0;
    ReceptionStatistics reception;
    rx::SignalQuality signal;
    NoiseEstimate noise;
    std::optional<double> peak_window_power;
    rx::Validity validity;
};

// Measured digital activity in a 256-sample window, using the L-STF power
// gate as a reference. This is not a calibrated RF energy detector.
inline constexpr double activity_threshold = 1e-6;

struct ScanChannelEntry
{
    Channel channel;
    RxSettings rx;
    uint64_t segment = 0;
    NoiseEstimate noise;
    PhyStatistics phy;
    ReceptionStatistics reception;
    MeasurementInterval latest;
    PhyStatistics latest_phy;
    rx::IntervalCounts intervals;
    std::vector<PacketDiagnostic> diagnostics;
    size_t unicast_macs = 0;
    size_t group_macs = 0;
    SnrStatistics unattributed_snr;
    std::string issue;
};

struct DwellResult
{
    DwellContext context;
    NoiseEstimate noise;
    DwellDecode decode;
    ReceptionStatistics reception;
    std::string issue;
    MeasurementInterval measurement;
};

struct InventorySnapshot
{
    std::vector<ScanMacEntry> macs;
    std::vector<ScanChannelEntry> channels;
    size_t unique_unicast = 0;
    bool capacity_reached = false;
};

class ScanInventory
{
public:
    static constexpr size_t max_entries = 8192;

    // The receive owner commits one report for each monotonically numbered dwell.
    uint64_t add(DwellResult dwell);
    InventorySnapshot snapshot() const;

private:
    std::map<std::tuple<Band, unsigned, MacAddress>, ScanMacEntry> macs_;
    std::map<std::pair<Band, unsigned>, ScanChannelEntry> channels_;
    bool capacity_reached_ = false;
};

std::string formatObservationTime(ObservationTime time);
void writeInventoryCsv(std::ostream& out, const InventorySnapshot& snapshot);
void writeChannelsCsv(std::ostream& out, const InventorySnapshot& snapshot);
std::pair<std::filesystem::path, std::filesystem::path> exportScanCsv(
    const std::filesystem::path& directory, const InventorySnapshot& snapshot);

}
