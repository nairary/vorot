#include "WifiRxMonitor.h"
#include "WiFiDemodulator.h"

#include <cmath>
#include <stdexcept>

namespace wifi {
namespace {

unsigned tunedChannel(double frequency_hz)
{
    if (!(frequency_hz >= 2.4e9 && frequency_hz <= 6e9))
        return 0;
    const bool ghz24 = frequency_hz < 3e9;
    const double base_mhz = ghz24 ? 2407 : 5000;
    const auto number = std::lround((frequency_hz / 1e6 - base_mhz) / 5);
    if (number <= 0)
        return 0;
    const auto channel = wifiChannel(ghz24 ? Band::GHz24 : Band::GHz5, static_cast<unsigned>(number));
    return channel && std::abs(frequency_hz - channel->frequencyHz()) <= 1e6 ? channel->number : 0;
}

}

WifiRxMonitor::WifiRxMonitor(WiFiDemodulator& decoder, uint64_t& next_segment, rx::QualitySettings quality,
                             Clock::time_point now)
    : decoder_(decoder), next_segment_(next_segment), quality_(quality), interval_start_(now),
      signal_(quality), noise_(0)
{
    decoder_.beginReception();
}

void WifiRxMonitor::beginSegment(const RxSettings& settings)
{
    if (!segment_ || context_.settings.rate_hz != settings.rate_hz)
    {
        // Include headroom for the last recv() past the host interval boundary.
        const double rate = std::isfinite(settings.rate_hz) ? std::clamp(settings.rate_hz, 0.0, 200e6) : 0;
        noise_ = NoisePowerWindows(static_cast<size_t>(rate * 0.55));
    }
    segment_ = ++next_segment_;
    segment_samples_ = 0;
    context_ = {settings, std::chrono::system_clock::now(), tunedChannel(settings.frequency_hz), {}};
    segment_start_ = true;
    queue_gap_ = false;
}

void WifiRxMonitor::report(Reason reason, std::string_view message, bool discontinuity)
{
    remember(snapshot_.diagnostics, diagnostic(segment_, segment_samples_, context_, reason, message, discontinuity));
}

bool WifiRxMonitor::ingest(const rx::Read& read, std::span<const Sc16> buffer, Clock::time_point now)
{
    if (read.count > buffer.size())
        throw std::runtime_error("Invalid continuous receive sample count");
    bool updated = false;
    if (!segment_)
        beginSegment(read.settings);
    else if (read.settings_changed)
    {
        decoder_.breakReceptionSegment(segment_);
        continuity_.finish(reception_);
        // Keep the measurements from the two configurations in separate intervals.
        updated = publish(now, false);
        beginSegment(read.settings);
        report(Reason::SettingsChanged, "RX configuration changed");
    }

    const auto previous_breaks = reception_.discontinuities;
    const auto interrupted = continuity_.observe(read, buffer.size(), reception_);
    const bool had_new_break = reception_.discontinuities != previous_breaks;
    if (read.error == rx::Error::Timeout && !idle_)
        report(Reason::ReceiverTimeout, read.detail.empty() ? "UHD receive returned a timeout" : read.detail);
    idle_ = !read.count;

    if (interrupted)
    {
        context_.noise_power.reset();
        if (had_new_break)
        {
            std::string_view message = "Hardware timestamp jumped or moved backwards";
            if (read.out_of_sequence)
                message = "UHD reported out-of-sequence IQ";
            else if (!read.detail.empty())
                message = read.detail;
            else if (read.error == rx::Error::Overflow)
                message = "UHD reported an RX overflow";
            else if (read.end_of_burst && !read.count)
                message = "Unexpected end of continuous UHD reception";
            report(read.error == rx::Error::Fatal ? Reason::ReceiverError : Reason::IqDiscontinuity, message, true);
            if (!read.payloadUsable() || !read.count)
                decoder_.breakReceptionSegment(segment_);
        }
        if (read.payloadUsable() && read.count && !read.settings_changed)
            beginSegment(read.settings);
    }

    if (read.payloadUsable() && read.count)
    {
        if (segment_start_ && context_.settings.rate_hz > 0)
            context_.start -= std::chrono::duration_cast<ObservationTime::duration>(
                std::chrono::duration<double>(read.count / context_.settings.rate_hz));
        const auto samples = buffer.first(read.count);
        noise_.add(reception_.received - read.count, samples, &signal_, interrupted);
        const auto submission = decoder_.submitMeasured(samples, segment_samples_, segment_, segment_start_, context_);
        const bool full = submission == WiFiDemodulator::Submission::Full;
        if (full)
        {
            ++reception_.queue_overflows;
            reception_.queue_drops += read.count;
            if (!queue_gap_)
                report(Reason::QueueDrop, "Decoder queue full; received IQ dropped", true);
        }
        queue_gap_ = full;
        segment_samples_ += read.count;
        segment_start_ = false;

        if (read.end_of_burst)
        {
            report(Reason::IqDiscontinuity, "Unexpected end of continuous UHD reception", true);
            decoder_.breakReceptionSegment(segment_);
            context_.noise_power.reset();
        }
    }

    if (now - interval_start_ >= interval)
        updated = publish(now, true) || updated;
    return updated;
}

void WifiRxMonitor::transportRestart()
{
    if (segment_)
    {
        decoder_.breakReceptionSegment(segment_);
        report(Reason::IqDiscontinuity, "Restarting UHD RX transport", true);
        ++reception_.discontinuities;
        ++reception_.unknown_loss_events;
        finish(Clock::now());
    }
    continuity_ = {};
    segment_ = 0; // Re-anchor timing, synchronization and noise on the next read.
    idle_ = false;
}

bool WifiRxMonitor::finish(Clock::time_point now)
{
    continuity_.finish(reception_);
    return publish(now, false);
}

void WifiRxMonitor::setQualitySettings(rx::QualitySettings quality)
{
    quality_ = quality;
    if (!reception_.received)
        signal_ = rx::SignalAccumulator(quality_);
}

bool WifiRxMonitor::publish(Clock::time_point now, bool complete)
{
    if (!complete && !reception_.blocks && !reception_.timeouts && !reception_.discontinuities &&
        !reception_.unknown_loss_events && !reception_.settings_changes)
    {
        interval_start_ = now;
        signal_ = rx::SignalAccumulator(quality_);
        return false;
    }
    const auto quality = signal_.snapshot();
    const auto floor = noise_.estimate({});
    const bool contiguous = !reception_.discontinuities && !reception_.lost_samples &&
                            !reception_.unknown_loss_events;
    complete = complete && contiguous && quality.samples && !idle_;
    const auto validity = rx::validity(complete, reception_, quality, floor.linear_power.has_value(), false);
    snapshot_.latest = MeasurementInterval{segment_, context_.settings,
        std::chrono::duration<double>(now - interval_start_).count(),
        reception_, quality, floor, noise_.peakPower(), validity};
    snapshot_.reception += reception_;
    snapshot_.intervals.add(validity);
    // An interval can still show its observed P10 after a gap. Only reuse
    // positive estimates from a continuous window for subsequent packet SNR.
    context_.noise_power = complete && !reception_.untimestamped_samples ? floor.linear_power : std::nullopt;
    interval_start_ = now;
    reception_ = {};
    signal_ = rx::SignalAccumulator(quality_);
    noise_.reset();
    return true;
}

}
