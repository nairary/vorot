#pragma once

#include "WifiScanInventory.h"

#include <memory>

namespace protection {

inline constexpr char software_version[] = "Vorot Protection Test 1.0";

// Half-dB steps from -115 to +3.5 cover the smallest nonzero sc16
// window and the maximum I+Q power, with separate buckets at the ends.
inline constexpr int min_threshold_step = -230;
inline constexpr int max_threshold_step = 7;
inline constexpr size_t activity_bins = max_threshold_step - min_threshold_step + 2;

enum class Mode { ChannelScan, FixedChannel };
enum class Condition { Baseline, Active };
enum class Outcome { Completed, Cancelled, Failed };

struct Plan
{
    Mode mode = Mode::ChannelScan;
    std::vector<wifi::Channel> channels;
    unsigned duration_ms = wifi::scan_dwell_ms;
    double gain_db = 0;
    rx::QualitySettings quality;
    double iq_scale = rx::sc16_scale;
    bool operator==(const Plan&) const = default;
};

void validate(const Plan& plan);
int thresholdStep(double dbfs);

struct Power
{
    uint64_t windows = 0;
    std::optional<double> p10, p50, p90, mean, maximum;
};
using ActivityBins = std::array<uint64_t, activity_bins>;

Power summarizePower(std::span<const double> windows, ActivityBins* activity = nullptr);
uint64_t windowsAbove(const ActivityBins& counts, int threshold_step);
std::optional<double> rate(uint64_t count, double seconds);

struct TimeBin
{
    double end_s = 0;
    uint64_t received = 0;
    Power power;
    wifi::PhyStatistics phy;
};

struct Dwell
{
    wifi::Channel channel{};
    rx::ObservationTime start;
    wifi::RxPath path;
    size_t requested_samples = 0;
    wifi::MeasurementInterval rx;
    Power power;
    ActivityBins activity{};
    wifi::PhyStatistics phy;
    size_t unique_ta = 0, unique_ra = 0;
    bool inventory_limited = false;
    std::string issue;
    std::vector<TimeBin> series;

    double validSeconds() const
    {
        return rx.settings.rate_hz > 0 ? rx.reception.received / rx.settings.rate_hz : 0;
    }
};

struct Capture
{
    Plan plan;
    std::string software = software_version;
    rx::ObservationTime start, end;
    Outcome outcome = Outcome::Failed;
    std::string issue;
    std::vector<Dwell> attempts;
};

uint64_t recordDwell(Capture& capture, wifi::DwellResult result, wifi::RxPath path, size_t target,
                     std::span<const double> powers, std::span<const uint64_t> series);
const Dwell* primaryDwell(const Capture& capture, const wifi::Channel& channel);
size_t attemptCount(const Capture& capture, const wifi::Channel& channel);
std::string flags(rx::Validity validity);
std::string incompatibility(const Capture& baseline, const Capture& active);
std::string incompatibility(const Dwell& baseline, const Dwell& active);

enum class Observation { Unknown, No, Yes };
struct Observations
{
    Observation appeared{}, associated{}, communicated{};
    std::string notes;
};

struct Experiment
{
    std::string name, ssid, bssid, antenna, placement;
    Observations baseline_observations, active_observations;
    int threshold_step = -120;
    std::shared_ptr<const Capture> baseline, active;
};

std::vector<wifi::Channel> plannedChannels(const Experiment& experiment);

enum class Metric
{
    P10, P50, P90, Noise, MeanIQ, PeakWindow, Activity, VerifiedRate, LltfRate, FcsPass, NearFullScale,
    Saturated, LostSamples, Received, Expected, UnknownLoss, Overruns, SequenceErrors, QueueDrops, Timeouts,
    Gain, ValidSeconds, Timeline, Windows, AboveThreshold, Lstf, Lltf, Lsig, Legacy, Ht, Unsupported,
    Unclassified, DataAttempts, Psdus, FcsPassed, FcsFailed, Verified, UniqueTa, UniqueRa, Snr, MeanWindow, Count
};

struct MetricLabel { const char* name; const char* unit; bool relative = false; };
inline constexpr MetricLabel metrics[] = {
    {"All-window Power P10", "dBFS-like"}, {"All-window Power P50", "dBFS-like"},
    {"All-window Power P90", "dBFS-like"}, {"Quiet-window Noise P10", "dBFS-like"},
    {"Mean IQ power", "dBFS-like"}, {"Maximum window-average power", "dBFS-like"},
    {"Energy activity", "%"}, {"Verified MPDUs", "/s", true}, {"Confirmed L-LTF", "/s", true},
    {"FCS pass", "%"}, {"Near full scale", "%"}, {"Saturated IQ samples", "samples"},
    {"Known lost IQ", "samples"}, {"Received IQ", "samples"}, {"Expected IQ", "samples"},
    {"Unknown loss events", "events"}, {"UHD overruns", "events"}, {"UHD sequence errors", "events"},
    {"Decoder queue drops", "samples"}, {"UHD timeouts", "events"}, {"RX gain", "dB"},
    {"Valid acquisition duration", "s"}, {"Acquisition timeline", "s"}, {"Valid windows", "windows"},
    {"Windows above threshold", "windows"}, {"L-STF candidates", "events"}, {"Confirmed L-LTF", "events"},
    {"Valid L-SIG", "events"}, {"Legacy OFDM PPDUs", "PPDUs"}, {"HT-mixed PPDUs", "PPDUs"},
    {"Unsupported HT PPDUs", "PPDUs"}, {"Unclassified PPDUs", "PPDUs"}, {"DATA decode attempts", "events"},
    {"Recovered PSDUs", "PSDUs"}, {"FCS-valid MPDUs", "MPDUs"}, {"FCS-invalid MPDUs", "MPDUs"},
    {"Verified MPDUs", "MPDUs"}, {"Unique TA", "addresses"}, {"Unique RA", "addresses"},
    {"Mean eligible packet SNR", "dB"}, {"Mean window power", "linear"}
};
static_assert(std::size(metrics) == static_cast<size_t>(Metric::Count));

inline std::string_view differenceUnit(std::string_view unit)
{
    if (unit == "%") return "percentage points";
    if (unit == "dBFS-like") return "dB";
    return unit;
}

struct ComparisonRow
{
    std::optional<double> baseline, active, difference, relative_percent;
};
std::optional<double> value(const Dwell* dwell, Metric metric, int threshold_step);
ComparisonRow compare(const Dwell* baseline, const Dwell* active, Metric metric, int threshold_step, bool compatible);
inline const MetricLabel& label(Metric metric) { return metrics[static_cast<size_t>(metric)]; }

void writeComparisonCsv(std::ostream& out, const Experiment& experiment);
void writeMeasurementsCsv(std::ostream& out, const Experiment& experiment);
std::filesystem::path saveExperiment(const std::filesystem::path& root, const Experiment& experiment);
Experiment loadExperiment(const std::filesystem::path& file);
std::filesystem::path exportCsv(const std::filesystem::path& root, const Experiment& experiment);

}
