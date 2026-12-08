#pragma once

#include "WifiScanInventory.h"

#include <memory>
#include <functional>
#include <mutex>
#include <stop_token>

class WiFiDemodulator;

namespace wifi {

struct ScanRead
{
    size_t count = 0;
    std::optional<int64_t> first_sample; // Hardware timestamp relative to the timed burst.
    bool end_of_burst = false;
    bool overrun = false;
    bool timeout = false;
    bool out_of_sequence = false;
};

class ScanReceiver
{
public:
    virtual ~ScanReceiver() = default;
    // Return after tuning, settling, and discarding transition samples.
    virtual RxSettings tune(const Channel& channel, std::stop_token stop) = 0;
    virtual RxPath rxPath() const { return {}; }
    virtual ObservationTime startBurst(size_t samples, double rate_hz) = 0;
    virtual ScanRead receive(std::span<Sc16> buffer) = 0;
    virtual void stopBurst() = 0;
};

enum class ScanPhase { Idle, Tuning, Receiving, Decoding, Restoring, Completed, Stopped, Failed };

struct ScanProgress
{
    bool active = false;
    Band band = Band::GHz24;
    ScanPhase phase = ScanPhase::Idle;
    std::optional<Channel> channel;
    double center_mhz = 0;
    size_t total_channels = 0;
    size_t completed_channels = 0;
    size_t failed_channels = 0;
    unsigned dwell_ms = 0;
    uint64_t verified_mpdus = 0;
    ReceptionStatistics reception;
    std::string issue;
};

struct ScanSnapshot
{
    ScanProgress progress;
    std::shared_ptr<const InventorySnapshot> inventory;
};

class WifiScanner
{
public:
    static constexpr unsigned dwell_ms = scan_dwell_ms;

    bool begin(Band band, size_t channels);
    using Recover = std::function<void(std::stop_token, const std::string&)>;
    // The callback runs on the RX owner before publishing progress. Its
    // spans are valid only during the call. Return the verified MPDU count.
    struct Measurement
    {
        unsigned duration_ms = dwell_ms;
        bool time_series = false;
        std::function<uint64_t(DwellResult, RxPath, size_t, std::span<const double>,
                               std::span<const uint64_t>)> record;
    };
    void run(ScanReceiver& receiver, WiFiDemodulator& decoder, std::span<const Channel> channels,
             uint64_t& segment, std::stop_token stop, rx::QualitySettings quality = {}, Recover recover = {}, const Measurement* measurement = nullptr);
    // The device owner calls finish after restoring the pre-scan tuning.
    void finish(bool stopped, std::string error = {});
    bool active() const;
    ScanSnapshot snapshot() const;
    bool clear();

private:
    void publish(const ScanProgress& progress);
    void publishDwell(ScanProgress& progress, DwellResult dwell, const Measurement* measurement,
                      RxPath path, size_t target, std::span<const double> powers, std::span<const uint64_t> series);

    mutable std::mutex mutex_;
    ScanProgress progress_;
    ScanInventory inventory_;
    std::shared_ptr<const InventorySnapshot> snapshot_ = std::make_shared<InventorySnapshot>();
};

}
