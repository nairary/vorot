#include "WifiScanner.h"
#include "WiFiDemodulator.h"
#include "RxTransport.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wifi {
namespace {
using namespace std::chrono_literals;

struct Acquisition
{
    bool complete = false;
    bool early_end = false;
    bool stalled = false;
    bool pending_loss = false;
    bool queue_gap = false;
    uint64_t next = 0;
    ReceptionStatistics stats;
};
}

bool WifiScanner::begin(Band band, size_t channels)
{
    std::lock_guard lock(mutex_);
    if (progress_.active || channels == 0)
        return false;
    progress_ = {};
    progress_.active = true;
    progress_.phase = ScanPhase::Tuning;
    progress_.band = band;
    progress_.total_channels = channels;
    return true;
}

bool WifiScanner::active() const
{
    std::lock_guard lock(mutex_);
    return progress_.active;
}

ScanSnapshot WifiScanner::snapshot() const
{
    std::lock_guard lock(mutex_);
    return {progress_, snapshot_};
}

bool WifiScanner::clear()
{
    std::lock_guard lock(mutex_);
    if (progress_.active)
        return false;
    inventory_ = {};
    snapshot_ = std::make_shared<InventorySnapshot>();
    progress_ = {};
    return true;
}

void WifiScanner::publish(const ScanProgress& progress)
{
    std::lock_guard lock(mutex_);
    progress_ = progress;
}

void WifiScanner::publishDwell(ScanProgress& progress, DwellResult dwell, const Measurement* measurement,
                               RxPath path, size_t target, std::span<const double> powers,
                               std::span<const uint64_t> series)
{
    if (!dwell.issue.empty())
        progress.issue = "Channel " + std::to_string(dwell.context.channel.number) + ": " + dwell.issue;
    progress.reception += dwell.reception;
    if (measurement)
    {
        progress.verified_mpdus += measurement->record(std::move(dwell), std::move(path), target, powers, series);
        publish(progress);
        return;
    }
    progress.verified_mpdus += inventory_.add(std::move(dwell));
    auto results = std::make_shared<InventorySnapshot>(inventory_.snapshot());
    std::lock_guard lock(mutex_);
    snapshot_ = std::move(results);
    progress_ = progress;
}

void WifiScanner::run(ScanReceiver& receiver, WiFiDemodulator& decoder, std::span<const Channel> channels,
                      uint64_t& segment, std::stop_token stop, rx::QualitySettings quality, Recover recover,
                      const Measurement* measurement)
{
    auto progress = snapshot().progress;
    const unsigned duration_ms = measurement ? measurement->duration_ms : dwell_ms;
    std::vector<Sc16> buffer(32768);
    for (size_t index = 0; index < channels.size();)
    {
        if (stop.stop_requested())
            break;
        const auto& channel = channels[index];
        progress.phase = ScanPhase::Tuning;
        progress.channel = channel;
        progress.center_mhz = channel.frequency_mhz;
        progress.dwell_ms = 0;
        publish(progress);

        DwellResult dwell{};
        dwell.context.channel = channel;
        dwell.context.segment = ++segment;
        Acquisition acquisition;
        size_t target = 0;
        bool burst_issued = false;
        bool decoder_started = false;
        bool cleanup_failed = false;
        bool fatal_metadata = false;
        std::optional<NoisePowerWindows> noise;
        RxPath path;
        std::vector<uint64_t> series;
        rx::SignalAccumulator signal(quality);
        rx::SegmentContext context{{}, {}, channel.number, {}};
        std::vector<PacketDiagnostic> receiver_events;
        const auto report = [&](Reason reason, std::string_view message, bool discontinuity = false) {
            remember(receiver_events, diagnostic(dwell.context.segment, acquisition.next, context,
                                                 reason, message, discontinuity));
        };
        const auto startGap = [&](std::string_view message) {
            if (!acquisition.pending_loss)
            {
                ++acquisition.stats.discontinuities;
                report(Reason::IqDiscontinuity, message, true);
                acquisition.pending_loss = true;
            }
        };

        try
        {
            const auto settings = receiver.tune(channel, stop);
            if (stop.stop_requested())
                break;
            if (measurement && std::isfinite(settings.frequency_hz) &&
                std::isfinite(settings.rate_hz) && std::isfinite(settings.rx_gain_db))
                dwell.context.rx = context.settings = settings;
            if (measurement)
                path = receiver.rxPath();
            if (!std::isfinite(settings.rate_hz) || std::abs(settings.rate_hz - sample_rate_hz) > 20)
                throw std::runtime_error("Actual scan rate must be 20 MS/s");
            if (!std::isfinite(settings.rx_gain_db) || !std::isfinite(settings.frequency_hz) ||
                std::abs(settings.frequency_hz - channel.frequencyHz()) > 1e6)
                throw std::runtime_error("Invalid RX gain or tuned center frequency");

            dwell.context.rx = context.settings = settings;
            progress.center_mhz = settings.frequency_hz / 1e6;
            target = static_cast<size_t>(std::llround(settings.rate_hz * duration_ms / 1000.0));
            noise.emplace(target);
            if (measurement && measurement->time_series)
            {
                // Split at power-window edges near each half-second.
                constexpr size_t window = NoisePowerWindows::window_samples;
                dwell.context.series_bin_samples = static_cast<size_t>(std::llround(settings.rate_hz * 0.5 / window)) * window;
                dwell.context.series_bins = (target - 1) / dwell.context.series_bin_samples + 1;
                series.resize(dwell.context.series_bins);
            }
            burst_issued = true;
            dwell.context.acquisition_start = context.start = receiver.startBurst(target, settings.rate_hz);
            decoder.beginDwell(dwell.context);
            decoder_started = true;
            progress.phase = ScanPhase::Receiving;
            publish(progress);

            auto next_update = std::chrono::steady_clock::now() + 30ms;
            auto stalled_until = std::chrono::steady_clock::now() + 1500ms;
            bool previous_timeout = false;
            while (!stop.stop_requested() && !acquisition.complete)
            {
                const size_t request = std::min(buffer.size(), target - static_cast<size_t>(acquisition.next));
                const auto read = receiver.receive(std::span(buffer).first(request));
                const auto previous_next = acquisition.next;
                if (read.count > request)
                    throw std::runtime_error("Invalid receive sample count");
                acquisition.stats.observe(read.count, request, read.overrun, read.out_of_sequence,
                                          read.timeout, read.first_sample.has_value());
                if (read.out_of_sequence)
                    startGap("UHD reported out-of-sequence IQ");
                else if (read.overrun)
                    startGap("UHD reported an RX overflow");
                else if (read.count && !read.first_sample)
                    startGap("IQ without a hardware timestamp cannot be placed in the timed burst");

                if (read.timeout && !previous_timeout)
                    report(Reason::ReceiverTimeout, "Timed UHD receive returned a timeout");
                previous_timeout = read.timeout;

                if (read.count && read.first_sample && !read.overrun && !read.out_of_sequence)
                {
                    const int64_t block_first = *read.first_sample;
                    if (block_first < static_cast<int64_t>(target) && block_first >= -static_cast<int64_t>(read.count))
                    {
                        const auto begin = std::max(block_first, static_cast<int64_t>(acquisition.next));
                        const auto end = std::min(block_first + static_cast<int64_t>(read.count), static_cast<int64_t>(target));
                        if (end > begin)
                        {
                            const auto missing = static_cast<uint64_t>(begin) - acquisition.next;
                            if (missing)
                                startGap("Hardware timestamp jumped forward in the timed burst");
                            else if (acquisition.pending_loss)
                                ++acquisition.stats.unknown_loss_events;
                            acquisition.stats.lost_samples += missing;
                            const bool gap = acquisition.pending_loss;
                            auto samples = std::span<const Sc16>(buffer).subspan(begin - block_first, end - begin);
                            noise->add(begin, samples, &signal, gap);
                            const auto submit = [&](std::span<const Sc16> slice, uint64_t first, bool reset) {
                                const auto submitted = decoder.submitMeasured(slice, first, dwell.context.segment, reset);
                                if (submitted == WiFiDemodulator::Submission::Full)
                                {
                                    ++acquisition.stats.queue_overflows;
                                    acquisition.stats.queue_drops += slice.size();
                                    if (!acquisition.queue_gap)
                                        report(Reason::QueueDrop, "Decoder queue full; received IQ dropped", true);
                                }
                                acquisition.queue_gap = submitted == WiFiDemodulator::Submission::Full;
                            };
                            if (series.empty())
                                submit(samples, begin, gap || !acquisition.next);
                            else
                            {
                                const auto width = dwell.context.series_bin_samples;
                                for (auto first = static_cast<uint64_t>(begin); first < static_cast<uint64_t>(end);)
                                {
                                    const auto bin = first / width;
                                    const auto count = (std::min<uint64_t>)(end - first, width - first % width);
                                    series[bin] += count;
                                    submit(samples.subspan(first - begin, count), first,
                                           first == static_cast<uint64_t>(begin) && (gap || !acquisition.next));
                                    first += count;
                                }
                            }
                            acquisition.stats.received += samples.size();
                            acquisition.next = end;
                            acquisition.pending_loss = false;
                        }
                    }
                }
                acquisition.complete = acquisition.next == target;
                const auto now = std::chrono::steady_clock::now();
                if (previous_next != acquisition.next)
                    stalled_until = now + 1500ms;
                if (read.end_of_burst && !acquisition.complete)
                {
                    dwell.issue = "UHD burst ended before the expected sample index";
                    acquisition.early_end = true;
                    startGap(dwell.issue);
                    break;
                }
                if (now >= next_update)
                {
                    auto live = progress;
                    live.dwell_ms = static_cast<unsigned>(1000.0 * acquisition.next / settings.rate_hz);
                    live.reception += acquisition.stats;
                    live.reception.expected += acquisition.next;
                    publish(live);
                    next_update = now + 30ms;
                }
                if (!acquisition.complete && now >= stalled_until)
                {
                    acquisition.stalled = true;
                    dwell.issue = "Timed out receiving the " + std::to_string(duration_ms) + " ms IQ burst";
                    break;
                }
            }
        }
        catch (const rx::TransportError& error)
        {
            acquisition.stalled = true;
            dwell.issue = error.what();
            report(Reason::ReceiverError, dwell.issue);
        }
        catch (const rx::FatalMetadata& error)
        {
            fatal_metadata = true;
            dwell.issue = error.what();
            report(Reason::ReceiverError, dwell.issue);
        }
        catch (const std::exception& error)
        {
            if (!stop.stop_requested())
            {
                dwell.issue = error.what();
                report(Reason::ReceiverError, dwell.issue);
            }
        }

        if (burst_issued)
        {
            try
            {
                receiver.stopBurst();
            }
            catch (const std::exception& error)
            {
                cleanup_failed = true;
                if (!dwell.issue.empty()) dwell.issue += ". ";
                dwell.issue += error.what();
                report(Reason::ReceiverError, dwell.issue);
            }
        }

        if (decoder_started)
        {
            progress.phase = ScanPhase::Decoding;
            progress.dwell_ms = acquisition.complete ? duration_ms :
                static_cast<unsigned>(1000.0 * acquisition.next / dwell.context.rx.rate_hz);
            acquisition.stats.expected = acquisition.complete || acquisition.early_end || acquisition.stalled
                ? target : acquisition.next;
            if (acquisition.early_end)
                acquisition.stats.lost_samples += target - acquisition.next;
            else if (acquisition.pending_loss)
                ++acquisition.stats.unknown_loss_events;
            auto live = progress;
            live.reception += acquisition.stats;
            publish(live);
            dwell.decode = decoder.finishDwell(acquisition.pending_loss);
            dwell.noise = noise->estimate(dwell.decode.occupied);
            if (dwell.noise.linear_power)
                decoder.setDwellNoise(dwell.context.segment, *dwell.noise.linear_power);
            dwell.measurement.duration_s = acquisition.next / dwell.context.rx.rate_hz;
            dwell.measurement.peak_window_power = noise->peakPower();
            for (const auto power : dwell.decode.packet_powers)
                if (const auto snr = packetSnr(power, dwell.noise.linear_power.value_or(0)))
                    dwell.decode.phy.snr.add(*snr);
            for (auto& event : dwell.decode.diagnostics)
                if (event.power && reasons[static_cast<size_t>(event.reason)].stage != Stage::Lltf)
                    event.snr_db = packetSnr(*event.power, dwell.noise.linear_power.value_or(0));
            if (!dwell.decode.error.empty())
                dwell.issue = dwell.decode.error;
        }
        receiver_events.insert(receiver_events.end(), std::make_move_iterator(dwell.decode.diagnostics.begin()),
                               std::make_move_iterator(dwell.decode.diagnostics.end()));
        std::stable_sort(receiver_events.begin(), receiver_events.end(), [](const auto& a, const auto& b) {
            return a.sample_index < b.sample_index;
        });
        if (receiver_events.size() > diagnostic_history_limit)
            receiver_events.erase(receiver_events.begin(), receiver_events.end() - diagnostic_history_limit);
        dwell.decode.diagnostics = std::move(receiver_events);
        dwell.reception = acquisition.stats;
        dwell.measurement.signal = signal.snapshot();
        dwell.measurement.validity = rx::validity(acquisition.complete && acquisition.stats.received == target
                && dwell.issue.empty(), acquisition.stats, dwell.measurement.signal,
            dwell.noise.linear_power.has_value(), dwell.decode.phy.unsupported_ht != 0);
        const bool retry = recover && !stop.stop_requested() && !fatal_metadata &&
            (acquisition.stalled || (acquisition.early_end && !acquisition.stats.received) || cleanup_failed);
        const auto issue = dwell.issue;
        if (acquisition.complete && issue.empty())
            ++progress.completed_channels;
        else if (!issue.empty() && !retry)
            ++progress.failed_channels;

        publishDwell(progress, std::move(dwell), measurement, std::move(path), target,
                     noise ? noise->linearWindowPowers() : std::span<const double>{}, series);
        if (retry)
        {
            // The partial dwell and any decoded frames are already committed.
            // Retry only this channel, with a new segment and timed burst.
            try { recover(stop, issue); }
            catch (...)
            {
                ++progress.failed_channels;
                publish(progress);
                throw;
            }
        }
        else
        {
            if (fatal_metadata)
                throw rx::FatalMetadata(issue);
            if (cleanup_failed)
                throw std::runtime_error("Unable to stop the previous Wi-Fi burst: " + issue);
            ++index;
        }
    }
    progress.phase = ScanPhase::Restoring;
    publish(progress);
}

void WifiScanner::finish(bool stopped, std::string error)
{
    std::lock_guard lock(mutex_);
    progress_.active = false;
    if (!error.empty())
    {
        progress_.phase = ScanPhase::Failed;
        progress_.issue = std::move(error);
    }
    else
        progress_.phase = stopped ? ScanPhase::Stopped : ScanPhase::Completed;
}

}
