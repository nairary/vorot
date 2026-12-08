#include "ProtectionTest.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace protection {
namespace {

const auto threshold_powers = [] {
    std::array<double, activity_bins - 1> result{};
    for (size_t i = 0; i < result.size(); ++i)
        result[i] = std::pow(10.0, (min_threshold_step + static_cast<int>(i)) / 20.0);
    return result;
}();

std::optional<double> db(std::optional<double> linear)
{
    return linear ? wifi::powerDbfs(*linear) : std::nullopt;
}

}

void validate(const Plan& plan)
{
    if (plan.channels.empty())
        throw std::invalid_argument("Select at least one channel");
    if (plan.mode == Mode::FixedChannel)
    {
        if (plan.channels.size() != 1 ||
            (plan.duration_ms != 5000 && plan.duration_ms != 10000 && plan.duration_ms != 30000))
            throw std::invalid_argument("Fixed channel requires one channel and a 5, 10 or 30 second duration");
    }
    else if (plan.mode != Mode::ChannelScan || plan.duration_ms != wifi::scan_dwell_ms)
        throw std::invalid_argument("Channel scan requires 500 ms per channel");
    std::vector<wifi::Channel> seen;
    for (const auto& channel : plan.channels)
    {
        if ((channel.band != wifi::Band::GHz24 && channel.band != wifi::Band::GHz5) ||
            channel.band != plan.channels.front().band ||
            wifi::wifiChannel(channel.band, channel.number) != channel ||
            std::ranges::find(seen, channel) != seen.end())
            throw std::invalid_argument("Invalid, mixed-band or duplicate channel");
        seen.push_back(channel);
    }
    if (!std::isfinite(plan.gain_db) || !(plan.quality.near_full_scale >= 0.01 && plan.quality.near_full_scale <= 1) ||
        !(plan.quality.warning_percent >= 0 && plan.quality.warning_percent <= 100) || plan.iq_scale != rx::sc16_scale)
        throw std::invalid_argument("Invalid gain, signal-quality thresholds or sc16 normalization");
}

int thresholdStep(double dbfs)
{
    if (!std::isfinite(dbfs))
        throw std::invalid_argument("Energy threshold must be finite");
    return static_cast<int>(std::lround(std::clamp(2 * dbfs, double(min_threshold_step), double(max_threshold_step))));
}

Power summarizePower(std::span<const double> windows, ActivityBins* activity)
{
    std::vector<double> powers;
    powers.reserve(windows.size());
    if (activity)
        activity->fill(0);
    double sum = 0, peak = 0;
    for (const auto power : windows)
    {
        if (!std::isfinite(power) || power < 0)
            continue;
        powers.push_back(power);
        sum += power;
        peak = (std::max)(peak, power);
        if (activity)
            ++(*activity)[std::ranges::lower_bound(threshold_powers, power) - threshold_powers.begin()];
    }
    if (powers.empty())
        return {};
    auto first = powers.begin();
    const auto percentile = [&](double p) {
        const double position = p * (powers.size() - 1);
        const auto lower = static_cast<size_t>(position);
        const auto nth = powers.begin() + lower;
        std::nth_element(first, nth, powers.end());
        first = nth;
        const auto next = nth + 1;
        return next == powers.end() ? *nth :
            std::lerp(*nth, *std::min_element(next, powers.end()), position - lower);
    };
    const double p10 = percentile(0.1);
    const double p50 = percentile(0.5);
    const double p90 = percentile(0.9);
    return {powers.size(), p10, p50, p90, sum / powers.size(), peak};
}

uint64_t windowsAbove(const ActivityBins& counts, int threshold_step)
{
    const int index = std::clamp(threshold_step, min_threshold_step, max_threshold_step) - min_threshold_step;
    return std::accumulate(counts.begin() + index + 1, counts.end(), uint64_t{0});
}

std::optional<double> rate(uint64_t count, double seconds)
{
    if (seconds <= 0)
        return {};
    return count / seconds;
}

uint64_t recordDwell(Capture& capture, wifi::DwellResult result, wifi::RxPath path, size_t target,
                     std::span<const double> powers, std::span<const uint64_t> series)
{
    Dwell dwell;
    dwell.channel = result.context.channel;
    dwell.start = result.context.acquisition_start;
    dwell.path = std::move(path);
    dwell.requested_samples = target;
    dwell.power = summarizePower(powers, &dwell.activity);
    const auto width = result.context.series_bin_samples;
    constexpr size_t window = wifi::NoisePowerWindows::window_samples;
    for (size_t i = 0; i < series.size(); ++i)
    {
        const auto start = i * width / window;
        const auto end = (std::min)((i + 1) * width / window, powers.size());
        dwell.series.push_back({(std::min)((i + 1) * width, target) / result.context.rx.rate_hz, series[i],
            summarizePower(powers.subspan(start, end - start)),
            i < result.decode.series.size() ? result.decode.series[i] : wifi::PhyStatistics{}});
    }
    // Reuse the normal dwell deduplication and count TA and RA independently.
    wifi::ScanInventory inventory;
    const auto verified = inventory.add(std::move(result));
    auto snapshot = inventory.snapshot();
    for (const auto& mac : snapshot.macs)
    {
        dwell.unique_ta += mac.ta_count > 0;
        dwell.unique_ra += mac.ra_count > 0;
    }
    auto& channel = snapshot.channels.front();
    dwell.rx = std::move(channel.latest);
    dwell.phy = std::move(channel.latest_phy);
    dwell.inventory_limited = snapshot.capacity_reached;
    dwell.issue = std::move(channel.issue);
    capture.attempts.push_back(std::move(dwell));
    return verified;
}

const Dwell* primaryDwell(const Capture& capture, const wifi::Channel& channel)
{
    const Dwell* result = nullptr;
    for (const auto& dwell : capture.attempts)
        if (dwell.channel == channel && (!result || dwell.rx.reception.received >= result->rx.reception.received))
            result = &dwell;
    return result;
}

size_t attemptCount(const Capture& capture, const wifi::Channel& channel)
{
    return std::ranges::count(capture.attempts, channel, &Dwell::channel);
}

std::string flags(rx::Validity validity)
{
    std::string result;
    for (size_t i = 0; i < rx::flag_names.size(); ++i)
        if (validity.has(static_cast<rx::Flag>(i)))
        {
            if (!result.empty()) result += ", ";
            result += rx::flag_names[i];
        }
    return result;
}

std::string incompatibility(const Capture& baseline, const Capture& active)
{
    if (baseline.plan.channels != active.plan.channels || baseline.plan.mode != active.plan.mode ||
        baseline.plan.duration_ms != active.plan.duration_ms)
        return "Channel order, acquisition mode or duration differs";
    if (baseline.plan.gain_db != active.plan.gain_db || baseline.plan.quality != active.plan.quality ||
        baseline.plan.iq_scale != active.plan.iq_scale)
        return "Requested gain, quality thresholds or IQ normalization differs";
    if (baseline.software != active.software)
        return "Measurement software versions differ";
    return {};
}

std::string incompatibility(const Dwell& baseline, const Dwell& active)
{
    if (baseline.channel != active.channel || baseline.requested_samples != active.requested_samples ||
        baseline.requested_samples == 0 ||
        baseline.rx.settings.rate_hz <= 0 || active.rx.settings.rate_hz <= 0 ||
        baseline.rx.settings.rate_hz != active.rx.settings.rate_hz ||
        baseline.rx.settings.frequency_hz != active.rx.settings.frequency_hz ||
        baseline.rx.settings.rx_gain_db != active.rx.settings.rx_gain_db)
        return "Actual UHD frequency, rate, gain or requested sample count differs";
    if (baseline.path != active.path || baseline.path.antenna.empty())
        return "Actual UHD RX path differs or is unavailable";
    return {};
}

std::vector<wifi::Channel> plannedChannels(const Experiment& experiment)
{
    auto result = experiment.baseline ? experiment.baseline->plan.channels : std::vector<wifi::Channel>{};
    if (experiment.active)
        for (const auto& channel : experiment.active->plan.channels)
            if (std::ranges::find(result, channel) == result.end()) result.push_back(channel);
    return result;
}

std::optional<double> value(const Dwell* dwell, Metric metric, int threshold_step)
{
    if (!dwell)
        return {};
    const auto& iq = dwell->rx.reception;
    const auto& signal = dwell->rx.signal;
    const auto& phy = dwell->phy;
    const auto& power = dwell->power;
    const auto above = windowsAbove(dwell->activity, threshold_step);
    switch (metric)
    {
    case Metric::P10: return db(power.p10);
    case Metric::P50: return db(power.p50);
    case Metric::P90: return db(power.p90);
    case Metric::Noise: return dwell->rx.noise.dbfs();
    case Metric::MeanIQ: return signal.samples ? wifi::powerDbfs(signal.mean_power) : std::nullopt;
    case Metric::PeakWindow: return db(power.maximum);
    case Metric::Activity: return power.windows ? std::optional(100.0 * above / power.windows) : std::nullopt;
    case Metric::VerifiedRate: return rate(phy.verifiedMpdus(), dwell->validSeconds());
    case Metric::LltfRate: return rate(phy.lltf_confirmed, dwell->validSeconds());
    case Metric::FcsPass:
    {
        const double total = double(phy.fcs_passed) + phy.fcs_failed;
        return total > 0 ? std::optional(100.0 * phy.fcs_passed / total) : std::nullopt;
    }
    case Metric::NearFullScale: return signal.samples ? std::optional(signal.nearPercent()) : std::nullopt;
    case Metric::Saturated: return signal.saturated;
    case Metric::LostSamples: return iq.lost_samples;
    case Metric::Received: return iq.received;
    case Metric::Expected: return iq.expected;
    case Metric::UnknownLoss: return iq.unknown_loss_events;
    case Metric::Overruns: return iq.overruns;
    case Metric::SequenceErrors: return iq.sequence_errors;
    case Metric::QueueDrops: return iq.queue_drops;
    case Metric::Timeouts: return iq.timeouts;
    case Metric::Gain: return dwell->rx.settings.rate_hz > 0 ? std::optional(dwell->rx.settings.rx_gain_db) : std::nullopt;
    case Metric::ValidSeconds: return dwell->validSeconds();
    case Metric::Timeline: return dwell->rx.duration_s;
    case Metric::Windows: return power.windows;
    case Metric::AboveThreshold: return above;
    case Metric::Lstf: return phy.lstf_candidates;
    case Metric::Lltf: return phy.lltf_confirmed;
    case Metric::Lsig: return phy.valid_lsig;
    case Metric::Legacy: return phy.legacy_ppdus;
    case Metric::Ht: return phy.ht_ppdus;
    case Metric::Unsupported: return phy.unsupported_ht;
    case Metric::Unclassified: return phy.classified() <= phy.lltf_confirmed ? phy.unclassified() : 0;
    case Metric::DataAttempts: return phy.data_attempts;
    case Metric::Psdus: return phy.psdus;
    case Metric::FcsPassed: return phy.fcs_passed;
    case Metric::FcsFailed: return phy.fcs_failed;
    case Metric::Verified: return phy.verifiedMpdus();
    case Metric::UniqueTa: return dwell->unique_ta;
    case Metric::UniqueRa: return dwell->unique_ra;
    case Metric::Snr: return phy.snr.count ? std::optional(phy.snr.sum / phy.snr.count) : std::nullopt;
    case Metric::MeanWindow: return power.mean;
    case Metric::Count: return {};
    }
    return {};
}

ComparisonRow compare(const Dwell* baseline, const Dwell* active, Metric metric, int threshold_step, bool compatible)
{
    ComparisonRow result{value(baseline, metric, threshold_step), value(active, metric, threshold_step), {}, {}};
    if (compatible && result.baseline && result.active)
    {
        result.difference = *result.active - *result.baseline;
        if (label(metric).relative && *result.baseline > 0)
            result.relative_percent = 100 * *result.difference / *result.baseline;
    }
    return result;
}

}
