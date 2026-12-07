#pragma once

#include "RxStream.h"
#include "WifiScanInventory.h"

class WiFiDemodulator;

namespace wifi {

struct ContinuousRxSnapshot
{
    std::optional<MeasurementInterval> latest;
    ReceptionStatistics reception;
    rx::IntervalCounts intervals;
    std::vector<PacketDiagnostic> diagnostics;
};

// Only the continuous Wi-Fi receive owner mutates the monitor. Publish a
// snapshot at interval boundaries or when the stream stops.
class WifiRxMonitor
{
public:
    using Clock = std::chrono::steady_clock;
    static constexpr auto interval = std::chrono::milliseconds(500);

    WifiRxMonitor(WiFiDemodulator& decoder, uint64_t& next_segment, rx::QualitySettings quality,
                  Clock::time_point now = Clock::now());
    bool ingest(const rx::Read& read, std::span<const Sc16> buffer, Clock::time_point now);
    bool finish(Clock::time_point now);
    void transportRestart();
    void setQualitySettings(rx::QualitySettings quality);
    const ContinuousRxSnapshot& snapshot() const { return snapshot_; }

private:
    bool publish(Clock::time_point now, bool complete);
    void beginSegment(const RxSettings& settings);
    void report(Reason reason, std::string_view message, bool discontinuity = false);

    WiFiDemodulator& decoder_;
    uint64_t& next_segment_;
    rx::QualitySettings quality_;
    uint64_t segment_ = 0, segment_samples_ = 0;
    rx::SegmentContext context_{};
    bool segment_start_ = true, queue_gap_ = false, idle_ = false;
    Clock::time_point interval_start_;
    rx::Continuity continuity_;
    ReceptionStatistics reception_;
    rx::SignalAccumulator signal_;
    NoisePowerWindows noise_;
    ContinuousRxSnapshot snapshot_;
};

}
