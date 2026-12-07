#pragma once

#include "IqAccumulator.h"
#include "RxDiagnostics.h"

#include <chrono>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <stop_token>
#include <string>

namespace rx {

enum class Error { None, Timeout, Overflow, Fatal };

struct Read
{
    size_t count = 0;
    Error error = Error::None;
    bool out_of_sequence = false;
    bool end_of_burst = false;
    bool settings_changed = false;
    std::string detail;
    std::optional<int64_t> first_sample{};
    Settings settings{};

    bool payloadUsable() const { return error != Error::Overflow && error != Error::Fatal && !out_of_sequence; }
    bool discontinuous() const { return !payloadUsable() || end_of_burst; }
};

// A UHD error marker and the subsequent timestamp jump describe the same
// gap. Count pending losses as unknown if a reliable pair never arrives.
class Continuity
{
public:
    bool observe(const Read& read, size_t requested, Integrity& integrity)
    {
        integrity.observe(read.count, requested, read.error == Error::Overflow, read.out_of_sequence,
                          read.error == Error::Timeout, read.first_sample.has_value());
        bool gap = read.settings_changed;
        if (read.settings_changed)
        {
            finish(integrity);
            timestamp_anchor_ = false;
            ++integrity.settings_changes;
        }
        if (!read.payloadUsable() || (!read.count && read.end_of_burst))
        {
            // UHD's overflow timestamp is the expected start of the missing
            // samples. It can supply an anchor even without a prior timed read.
            if (!timestamp_anchor_ && read.first_sample && !read.settings_changed &&
                (read.error == Error::Overflow || read.out_of_sequence))
            {
                next_ = *read.first_sample;
                timestamp_anchor_ = true;
            }
            markGap(integrity);
            return true;
        }
        if (!read.count)
            return gap;

        const auto first = read.first_sample.value_or(0);
        const bool comparable = read.first_sample && timestamp_anchor_;
        const bool rewound = comparable && first < next_;
        if (comparable && first > next_)
        {
            const auto missing = uint64_t(first) - uint64_t(next_);
            integrity.lost_samples += missing;
            integrity.expected += missing;
            if (!pending_)
                ++integrity.discontinuities;
            gap = true;
        }
        else if (pending_)
        {
            ++integrity.unknown_loss_events;
            gap = true;
        }
        else if (rewound)
        {
            ++integrity.discontinuities;
            ++integrity.unknown_loss_events;
            gap = true;
        }

        pending_ = false;
        // A rewind might be a duplicate or a clock reset. Do not infer a
        // second gap from the next jump until a fresh timestamp anchors it.
        timestamp_anchor_ = read.first_sample && !rewound &&
            first <= (std::numeric_limits<int64_t>::max)() - static_cast<int64_t>(read.count);
        if (timestamp_anchor_)
            next_ = first + static_cast<int64_t>(read.count);
        integrity.received += read.count;
        integrity.expected += read.count;
        if (read.end_of_burst)
            markGap(integrity);
        return gap;
    }

    void finish(Integrity& integrity)
    {
        integrity.unknown_loss_events += pending_;
        pending_ = false;
    }

private:
    void markGap(Integrity& integrity)
    {
        if (!pending_)
            ++integrity.discontinuities;
        pending_ = true;
    }

    int64_t next_ = 0;
    bool timestamp_anchor_ = false;
    bool pending_ = false;
};

struct Statistics
{
    uint64_t samples = 0;
    uint64_t timeouts = 0;
    uint64_t overflows = 0;
    uint64_t sequence_errors = 0;
    uint64_t fft_blocks = 0;
    std::string last_error = "none";
    Integrity integrity;

    void observe(const Read& read)
    {
        samples += read.count;
        timeouts += read.error == Error::Timeout;
        overflows += read.error == Error::Overflow && !read.out_of_sequence;
        sequence_errors += read.out_of_sequence;
        if (!read.detail.empty())
            last_error = read.detail;
    }

    void summary(std::ostream& out) const
    {
        out << "samples " << samples << " | FFT blocks " << fft_blocks << " | timeouts " << timeouts
            << " | overruns " << overflows << " | sequence errors " << sequence_errors
            << " | expected IQ " << integrity.expected << " | known missing IQ " << integrity.lost_samples
            << " | unknown loss events " << integrity.unknown_loss_events
            << " | queue dropped IQ " << integrity.queue_drops
            << " | last metadata error " << last_error;
    }
};

// Run by the receive owner after STOP. recv consumes both buffered payload
// and deferred UHD errors. EOB alone can leave more metadata behind.
template<class Receive>
void drain(Receive&& receive, std::chrono::milliseconds budget = std::chrono::milliseconds(750))
{
    const auto until = std::chrono::steady_clock::now() + budget;
    unsigned quiet_reads = 0;
    do
    {
        const auto read = receive();
        if (read.count == 0 && read.error == Error::Timeout && !read.discontinuous())
        {
            if (++quiet_reads == 2)
                return;
        }
        else
            quiet_reads = 0;
    } while (std::chrono::steady_clock::now() < until);
    throw std::runtime_error("UHD RX did not become quiet after STOP_CONTINUOUS");
}

// Continuous receive error policy. A short successful read is ordinary IQ.
// Stop the session on a fatal metadata error or a sustained loss of samples.
inline void checkContinuous(const Read& read, unsigned& idle_reads)
{
    if (read.error == Error::Fatal)
        throw std::runtime_error(read.detail);
    idle_reads = read.count ? 0 : idle_reads + 1;
    if (idle_reads >= 10)
        throw std::runtime_error("Continuous RX stopped delivering IQ. Last metadata: " + read.detail);
}

// Spectrum-only. The FFT callback always receives a complete contiguous block
// from the current session. Wi-Fi uses its own packet/segment processing.
template<class Receive, class Process>
void acquireSpectrum(std::stop_token stop, std::span<std::complex<int16_t>> buffer,
                     Receive&& receive, Process&& process, Statistics& stats)
{
    IqAccumulator pending(buffer.size());
    Continuity continuity;
    unsigned idle_reads = 0;
    while (!stop.stop_requested())
    {
        const auto read = receive(buffer);
        stats.observe(read);
        const bool gap = continuity.observe(read, buffer.size(), stats.integrity);
        if (stop.stop_requested())
            break;
        checkContinuous(read, idle_reads);
        if (gap)
            pending.reset();
        if (read.payloadUsable() && read.count)
        {
            pending.process(buffer.first(read.count), [&](std::span<const std::complex<int16_t>> block) {
                process(block);
                ++stats.fft_blocks;
            });
        }
        if (read.end_of_burst)
            pending.reset();
    }
    continuity.finish(stats.integrity);
}

}
