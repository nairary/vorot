#include "WifiScanner.h"
#include "WiFiDemodulator.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wifi {
namespace {
using namespace std::chrono_literals;

struct Acquisition
{
    bool complete = false;
    bool lost_tail = false;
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

void WifiScanner::publishDwell(ScanProgress& progress, DwellResult dwell)
{
    if (!dwell.issue.empty())
        progress.issue = "Channel " + std::to_string(dwell.context.channel.number) + ": " + dwell.issue;
    progress.reception += dwell.reception;
    progress.verified_mpdus += inventory_.add(std::move(dwell));
    auto results = std::make_shared<InventorySnapshot>(inventory_.snapshot());
    std::lock_guard lock(mutex_);
    snapshot_ = std::move(results);
    progress_ = progress;
}

void WifiScanner::run(ScanReceiver& receiver, WiFiDemodulator& decoder, std::span<const Channel> channels,
                      uint64_t& segment, std::stop_token stop)
{
    auto progress = snapshot().progress;
    std::vector<Sc16> buffer(32768);
    for (const auto& channel : channels)
    {
        if (stop.stop_requested())
            break;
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
        std::optional<NoisePowerWindows> noise;

        try
        {
            const auto rx = receiver.tune(channel, stop);
            if (stop.stop_requested())
                break;
            if (!std::isfinite(rx.rate_hz) || std::abs(rx.rate_hz - sample_rate_hz) > 20)
                throw std::runtime_error("Actual scan rate must be 20 MS/s");
            if (!std::isfinite(rx.rx_gain_db) || !std::isfinite(rx.frequency_hz) ||
                std::abs(rx.frequency_hz - channel.frequencyHz()) > 1e6)
                throw std::runtime_error("Invalid RX gain or tuned center frequency");

            dwell.context.rx = rx;
            progress.center_mhz = rx.frequency_hz / 1e6;
            target = static_cast<size_t>(std::llround(rx.rate_hz * dwell_ms / 1000.0));
            noise.emplace(target);
            burst_issued = true;
            dwell.context.acquisition_start = receiver.startBurst(target, rx.rate_hz);
            decoder.beginDwell(dwell.context);
            decoder_started = true;
            progress.phase = ScanPhase::Receiving;
            publish(progress);

            auto next_update = std::chrono::steady_clock::now() + 30ms;
            auto stalled_until = std::chrono::steady_clock::now() + 1500ms;
            unsigned consecutive_timeouts = 0;
            bool gap = true;
            while (!stop.stop_requested() && !acquisition.complete)
            {
                const size_t request = std::min(buffer.size(), target - static_cast<size_t>(acquisition.next));
                const auto read = receiver.receive(std::span(buffer).first(request));
                const auto previous_next = acquisition.next;
                if (read.count > request)
                    throw std::runtime_error("Invalid receive sample count");
                if (read.overrun)
                {
                    ++acquisition.stats.overruns;
                    gap = true;
                }
                if (read.timeout)
                {
                    ++acquisition.stats.timeouts;
                    ++consecutive_timeouts;
                }
                else
                    consecutive_timeouts = 0;

                if (read.count && read.first_sample)
                {
                    const int64_t block_first = *read.first_sample;
                    if (block_first < static_cast<int64_t>(target) && block_first >= -static_cast<int64_t>(read.count))
                    {
                        const auto begin = std::max(block_first, static_cast<int64_t>(acquisition.next));
                        const auto end = std::min(block_first + static_cast<int64_t>(read.count), static_cast<int64_t>(target));
                        if (end > begin)
                        {
                            auto samples = std::span<const Sc16>(buffer).subspan(begin - block_first, end - begin);
                            noise->add(begin, samples);
                            gap |= static_cast<uint64_t>(begin) != acquisition.next;
                            if (!decoder.submit(samples, begin, dwell.context.segment, gap))
                            {
                                ++acquisition.stats.queue_overflows;
                                acquisition.stats.queue_drops += samples.size();
                            }
                            acquisition.stats.received += samples.size();
                            acquisition.next = end;
                            gap = false;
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
                    acquisition.lost_tail = true; // Account for the missing tail.
                    break;
                }
                if (now >= next_update)
                {
                    auto live = progress;
                    live.dwell_ms = static_cast<unsigned>(1000.0 * acquisition.next / rx.rate_hz);
                    live.reception += acquisition.stats;
                    live.reception.lost_samples += acquisition.next - acquisition.stats.received;
                    publish(live);
                    next_update = now + 30ms;
                }
                if (!acquisition.complete && (now >= stalled_until || consecutive_timeouts >= 14))
                {
                    acquisition.lost_tail = true;
                    dwell.issue = "Timed out receiving the 500 ms IQ burst";
                    break;
                }
            }
        }
        catch (const std::exception& error)
        {
            if (!stop.stop_requested())
                dwell.issue = error.what();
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
                dwell.issue = error.what();
            }
        }

        if (decoder_started)
        {
            progress.phase = ScanPhase::Decoding;
            progress.dwell_ms = acquisition.complete ? dwell_ms :
                static_cast<unsigned>(1000.0 * acquisition.next / dwell.context.rx.rate_hz);
            auto live = progress;
            live.reception += acquisition.stats;
            const auto extent = acquisition.complete || acquisition.lost_tail ? target : acquisition.next;
            acquisition.stats.lost_samples = extent - acquisition.stats.received;
            live.reception.lost_samples += acquisition.stats.lost_samples;
            publish(live);
            dwell.decode = decoder.finishDwell();
            dwell.noise = noise->estimate(dwell.decode.occupied);
            if (!dwell.decode.error.empty())
                dwell.issue = dwell.decode.error;
        }
        dwell.reception = acquisition.stats;
        if (acquisition.complete && dwell.issue.empty())
            ++progress.completed_channels;
        else if (!dwell.issue.empty())
            ++progress.failed_channels;

        publishDwell(progress, std::move(dwell));
        if (cleanup_failed)
            throw std::runtime_error("Unable to stop the previous Wi-Fi burst");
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
