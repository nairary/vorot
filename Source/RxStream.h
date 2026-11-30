#pragma once

#include "IqAccumulator.h"

#include <chrono>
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

    bool discontinuous() const { return error == Error::Overflow || out_of_sequence || end_of_burst; }
};

struct Statistics
{
    uint64_t samples = 0;
    uint64_t timeouts = 0;
    uint64_t overflows = 0;
    uint64_t sequence_errors = 0;
    uint64_t fft_blocks = 0;
    std::string last_error = "none";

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
    unsigned idle_reads = 0;
    while (!stop.stop_requested())
    {
        const auto read = receive(buffer);
        stats.observe(read);
        if (stop.stop_requested())
            break;
        checkContinuous(read, idle_reads);
        if (read.settings_changed || read.discontinuous())
            pending.reset();
        if (!read.discontinuous() && read.count)
        {
            pending.process(buffer.first(read.count), [&](std::span<const std::complex<int16_t>> block) {
                process(block);
                ++stats.fft_blocks;
            });
        }
    }
}

}
