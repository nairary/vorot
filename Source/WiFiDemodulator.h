#pragma once

#include "HTSIGDecoder.h"
#include "IqQueue.h"
#include "LLTFSynchronizer.h"
#include "MacFrameParser.h"
#include "WifiDataDecoder.h"
#include "WifiScanTypes.h"

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

const int FFT_SIZE = 64;
const int CP_SIZE = 16;
const int OFDM_SYMBOL_SIZE = 80;
const int STS_LENGTH = 16;

std::vector<uint8_t> demodulate_bpsk(const std::vector<std::complex<float>>& subcarriers);
void process_phy_demodulation(const std::vector<std::complex<int16_t>>& iq_buffer);

struct DecodedWifiFrame
{
    uint64_t segment;
    uint64_t sample_index;
    WifiPhyFormat format;
    unsigned rate_or_mcs;
    MacFrame mac;
    std::optional<wifi::Channel> channel{};
    wifi::PacketDiagnostic diagnostic;
};

class WiFiDemodulator
{
public:
    static constexpr size_t frame_history_limit = 64;

    struct Snapshot
    {
        bool enabled = false;
        uint64_t candidates = 0;
        uint64_t resets = 0;
        uint64_t processed_samples = 0;
        uint64_t synchronized_packets = 0;
        uint64_t rejected_candidates = 0;
        uint64_t decoded_ht_sig = 0;
        uint64_t verified_frames = 0;

        IqQueue::Stats queue;
        std::vector<LStfEvent> recent;
        std::vector<LLTFSyncEvent> recent_sync;
        std::vector<HtSigEvent> recent_ht;
        std::vector<DecodedWifiFrame> recent_frames;
        wifi::PhyStatistics phy; // Continuous Wi-Fi session only. Scans publish per-dwell PHY reports.
        std::vector<wifi::PacketDiagnostic> recent_diagnostics;
        std::string error;
    };

    explicit WiFiDemodulator(size_t queue_capacity = 32);
    ~WiFiDemodulator();
    void enable(bool enabled, double actual_rate_hz);
    enum class Submission { Accepted, Ignored, Full };
    Submission submitMeasured(std::span<const wifi::Sc16> samples, uint64_t first, uint64_t segment, bool gap,
                              const rx::SegmentContext& context = {});
    bool submit(std::span<const wifi::Sc16> samples, uint64_t first, uint64_t segment, bool gap)
    {
        return submitMeasured(samples, first, segment, gap) == Submission::Accepted;
    }

    // Called by the single Wi-Fi receive owner. finishDwell drains the FIFO,
    // including frames which complete in the last acquired samples.
    void beginDwell(const wifi::DwellContext& context);
    wifi::DwellDecode finishDwell(bool discontinuity = false);
    void setDwellNoise(uint64_t segment, double noise_power);
    void beginReception();
    void breakReceptionSegment(uint64_t segment);
    Snapshot snapshot() const;
    void discardPendingIq();

private:
    enum class PacketStage { IdentifyFormat, HtSignal, Data };

    struct PendingPacket
    {
        uint64_t segment;
        uint64_t sample_index;
        uint64_t ltf_first_index;
        double cfo;
        unsigned lsig_length;
        WifiDataParameters data;
        PacketStage stage;
        bool aggregated = false;
        double lltf_power = 0;
        double lstf_correlation = 0, lltf_correlation = 0;
        rx::SegmentContext context;
        std::optional<WifiPhyFormat> format;
    };

    struct ScanDwell
    {
        wifi::DwellContext context;
        wifi::DwellDecode decode;
        bool finished = false;
    };

    void run();
    void processPart(std::span<const wifi::Sc16> samples, uint64_t segment, Snapshot& batch,
                     const rx::SegmentContext& context, ScanDwell* scan, bool final = false,
                     bool discontinuity = false);
    void finishSegment(uint64_t segment, const rx::SegmentContext& context, Snapshot& batch,
                       ScanDwell* scan, bool discontinuity);
    bool advancePacket(PendingPacket& packet, Snapshot& batch, ScanDwell* scan);
    void parseMpdu(const PendingPacket& packet, std::span<const uint8_t> mpdu, size_t subframe,
                   Snapshot& batch, ScanDwell* scan);
    void publish(Snapshot& batch, bool scanning);
    static wifi::PacketDiagnostic packetDiagnostic(const PendingPacket& packet, wifi::Reason reason,
        std::string_view message, bool discontinuity = false);
    static void diagnose(const PendingPacket& packet, wifi::Reason reason, std::string_view message,
                         Snapshot& batch, bool discontinuity = false);

    IqQueue queue_;
    mutable std::mutex mutex_;
    Snapshot state_;
    uint64_t generation_ = 0;
    std::shared_ptr<ScanDwell> scan_;
    std::condition_variable dwell_finished_;

    LStfDetector detector_;
    LLTFSynchronizer synchronizer_;
    HtSigDecoder htsig_decoder_;
    WifiDataDecoder data_decoder_;
    std::deque<PendingPacket> packets_;
    std::jthread worker_;
};
