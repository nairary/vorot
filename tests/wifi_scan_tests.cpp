#include "WiFiDemodulator.h"
#include "WifiRxMonitor.h"
#include "WifiScanner.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>

namespace {
using namespace wifi;
using namespace std::chrono_literals;

void check(bool condition, const char* expression, int line)
{
    if (!condition)
        throw std::runtime_error("Line " + std::to_string(line) + ": " + expression);
}
#define CHECK(...) check(static_cast<bool>((__VA_ARGS__)), #__VA_ARGS__, __LINE__)

void closeTo(double actual, double expected)
{
    if (std::abs(actual - expected) > 1e-10)
        throw std::runtime_error("Expected " + std::to_string(expected) + ", got " + std::to_string(actual));
}

const ObservationTime start{std::chrono::seconds{1'700'000'000}};
const MacAddress a{0x02, 0, 0, 0, 0, 1};
const MacAddress b{0x02, 0, 0, 0, 0, 2};
const MacAddress broadcast{0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

void testChannels()
{
    const auto channels24 = defaultScanChannels(Band::GHz24);
    CHECK(channels24.size() == 13);
    for (unsigned i = 0; i < channels24.size(); ++i)
        CHECK(channels24[i].number == i + 1 && channels24[i].frequency_mhz == 2412 + 5 * i);
    CHECK(!wifiChannel(Band::GHz24, 14));
    const auto channels5 = defaultScanChannels(Band::GHz5);
    constexpr unsigned access_channels[]{36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116,
                                          120, 124, 128, 132, 136, 140, 144, 149, 153, 157, 161, 165};
    CHECK(channels5.size() == std::size(access_channels));
    for (size_t i = 0; i < channels5.size(); ++i)
        CHECK(channels5[i].number == access_channels[i] &&
              channels5[i].frequency_mhz == 5000 + 5 * access_channels[i]);
    CHECK(wifiChannel(Band::GHz5, 149)->frequency_mhz == 5745);
    CHECK(wifiChannel(Band::GHz5, 165)->frequency_mhz == 5825);

    std::istringstream config(" # site plans\n2.4 11 6 1  # preferred order\n5 165 36 169\n");
    CHECK(readScanChannels(config, Band::GHz24) ==
          std::vector{*wifiChannel(Band::GHz24, 11), *wifiChannel(Band::GHz24, 6), *wifiChannel(Band::GHz24, 1)});
    config.clear();
    config.seekg(0);
    CHECK(readScanChannels(config, Band::GHz5)[2].frequency_mhz == 5845);
    for (auto malformed : {"2.4 14", "2.4 1 1", "2.4 6 invalid", "2.4", "6 12", "2.4 1\n2.4 2"})
    {
        std::istringstream input(malformed);
        bool rejected = false;
        try { readScanChannels(input, Band::GHz24); }
        catch (const std::runtime_error&) { rejected = true; }
        CHECK(rejected);
    }
}

void testPower()
{
    constexpr size_t window = NoisePowerWindows::window_samples;
    constexpr size_t windows = 43;
    std::vector<Sc16> signal(windows * window);
    for (size_t i = 0; i < windows; ++i)
    {
        const auto level = static_cast<int16_t>(10 * (i + 1));
        std::ranges::fill(std::span(signal).subspan(i * window, window), Sc16{level, level});
    }
    NoisePowerWindows power(signal.size());
    // A block split is continuous. A single lost sample invalidates its window.
    power.add(0, std::span(signal).first(450));
    power.add(450, std::span(signal).subspan(450, 62));
    power.add(513, std::span(signal).subspan(513, 150));
    power.add(663, std::span(signal).subspan(663));

    const SampleInterval busy[]{{4, 17}, {511, 512}, {signal.size(), signal.size() + window}};
    const auto noise = power.estimate(busy);
    CHECK(noise.quiet_windows == 40 && noise.linear_power && noise.dbfs());
    // Windows 0 and 1 overlap a transmission. Window 2 has a gap. The
    // remaining sorted powers start at level 40, and rank 3.9 spans 70 and 80.
    const double expected = 2 * (0.1 * 70 * 70 + 0.9 * 80 * 80) / (sc16_scale * sc16_scale);
    closeTo(*noise.linear_power, expected);
    closeTo(*noise.dbfs(), 10 * std::log10(expected));

    NoisePowerWindows incomplete(10 * window);
    incomplete.add(0, std::span(signal).first(9 * window));
    CHECK(!incomplete.estimate({}).dbfs());
    NoisePowerWindows zero(signal.size());
    const std::vector<Sc16> silence(signal.size());
    zero.add(0, silence);
    CHECK(!zero.estimate({}).dbfs());
    closeTo(*packetSnr(0.101, 0.001), 20.0);
    closeTo(*packetSnr(0.0015, 0.001), 10 * std::log10(0.5));
    CHECK(!packetSnr(0.001, 0.001) && !packetSnr(0, 0.001) && !packetSnr(0.001, 0));
    CHECK(!packetSnr(std::numeric_limits<double>::infinity(), 0.001));

    rx::SignalAccumulator accumulator({0.95, 50.0});
    const Sc16 clean[]{{100, -200}, {-300, 400}};
    accumulator.add(clean);
    auto quality = accumulator.snapshot();
    CHECK(quality.samples == 2 && !quality.clippingWarning() && !quality.near_full_scale && !quality.saturated);
    closeTo(quality.dc_i, -100 / sc16_scale);
    closeTo(quality.dc_q, 100 / sc16_scale);
    closeTo(quality.mean_power, 150'000 / (sc16_scale * sc16_scale));
    closeTo(quality.peak_i, 300 / sc16_scale);
    closeTo(quality.peak_q, 400 / sc16_scale);
    closeTo(quality.peak_complex, 500 / sc16_scale);
    closeTo(quality.rms_i, std::sqrt(50'000.0) / sc16_scale);
    closeTo(quality.rms_q, std::sqrt(100'000.0) / sc16_scale);
    const Sc16 near[]{{31'128, -31'128}, {31'129, 31'129}};
    accumulator.add(near);
    quality = accumulator.snapshot();
    CHECK(quality.near_full_scale == 1 && quality.saturated == 0 && !quality.clippingWarning());
    closeTo(quality.nearPercent(), 25);
    const Sc16 rails[]{{-32'768, -32'768}, {32'767, 0}};
    accumulator.add(rails);
    quality = accumulator.snapshot();
    CHECK(quality.saturated == 2 && quality.near_full_scale == 3 && quality.clippingWarning());
    closeTo(quality.peak_complex, std::sqrt(2.0));

    NoisePowerWindows gapped(window * 3);
    rx::SignalAccumulator all;
    gapped.add(0, std::span(signal).first(window / 2), &all);
    // An explicit gap invalidates the split window even with adjacent host offsets.
    gapped.add(window / 2, std::span(signal).subspan(window / 2, 3 * window), &all, true);
    CHECK(gapped.estimate({}).quiet_windows == 2 && all.snapshot().samples == 3 * window + window / 2);
}

const ScanMacEntry& macEntry(const InventorySnapshot& snapshot, unsigned channel, const MacAddress& mac)
{
    const auto found = std::ranges::find_if(snapshot.macs, [&](const auto& entry) {
        return entry.channel.number == channel && entry.address == mac;
    });
    CHECK(found != snapshot.macs.end());
    return *found;
}

void testInventory()
{
    const auto ch6 = *wifiChannel(Band::GHz24, 6);
    const auto ch36 = *wifiChannel(Band::GHz5, 36);
    DwellResult first{};
    first.context = {ch6, 11, {ch6.frequencyHz(), 20e6, 31}, start};
    first.noise = {0.001, 200};
    first.reception.received = 100'000;
    first.decode.phy.lstf_candidates = 8;
    first.decode.phy.lltf_confirmed = 6;
    first.decode.phy.valid_lsig = 5;
    first.decode.phy.legacy_ppdus = 4;
    first.decode.phy.ht_ppdus = 1;
    const auto legacy = WifiPhyFormat::LegacyOfdm;
    const auto ht = WifiPhyFormat::HtMixed;
    first.decode.mpdus = {
        {1000, 0, legacy, MacFrameType::Management, 8, a, broadcast, 0.101},
        {2000, 0, ht, MacFrameType::Data, 8, a, b, 0.011},
        {2000, 1, ht, MacFrameType::Data, 8, a, b, 0.011},
        {2000, 1, ht, MacFrameType::Data, 8, a, b, 0.011},
        {3000, 0, legacy, MacFrameType::Control, 13, {}, a, 0.006},
        {3500, 0, legacy, MacFrameType::Control, 12, {}, b, 0.003},
        {4000, 0, legacy, MacFrameType::Data, 0, a, a, 0.0005},
    };

    ScanInventory inventory;
    CHECK(inventory.add(first) == 6);
    CHECK(inventory.add(first) == 0);
    auto snapshot = inventory.snapshot();
    CHECK(snapshot.unique_unicast == 2 && snapshot.macs.size() == 3);
    const auto& ta = macEntry(snapshot, 6, a);
    CHECK(ta.role() == "TA/RA" && ta.frames == 5 && ta.ta_count == 4 && ta.ra_count == 2);
    CHECK(ta.legacy_count == 2 && ta.ht_count == 1);
    CHECK(ta.last_seen == start + 200us && ta.last_type == MacFrameType::Data && ta.last_subtype == 0);
    CHECK(ta.snr.measurements == 2 && ta.snr.maximum->rx_gain_db == 31);
    closeTo(ta.snr.maximum->db, 20.0);
    const auto& ra = macEntry(snapshot, 6, b);
    CHECK(ra.role() == "RA" && ra.frames == 3 && ra.ra_count == 3 && ra.ta_count == 0);
    CHECK(!ra.snr.maximum && ra.snr.measurements == 0 && ra.ht_count == 0);
    CHECK(isGroupAddress(macEntry(snapshot, 6, broadcast).address));
    CHECK(snapshot.channels[0].unicast_macs == 2 && snapshot.channels[0].group_macs == 1);
    CHECK(snapshot.channels[0].phy.legacy_mpdus == 4 && snapshot.channels[0].phy.ht_mpdus == 2);
    CHECK(snapshot.channels[0].phy.unclassified() == 1);
    CHECK(snapshot.channels[0].unattributed_snr.measurements == 2); // ACK and CTS without TA
    closeTo(snapshot.channels[0].unattributed_snr.maximum->db, 10 * std::log10(5));

    DwellResult later{};
    later.context = {ch6, 12, {ch6.frequencyHz(), 20e6, 27}, start + 5s};
    later.noise = {0.002, 400};
    later.reception.received = 200'000;
    later.decode.phy.lstf_candidates = 2;
    later.decode.phy.lltf_confirmed = 2;
    later.decode.phy.valid_lsig = 2;
    later.decode.phy.legacy_ppdus = 1;
    later.decode.phy.ht_ppdus = 1;
    later.decode.mpdus = {
        {1000, 0, legacy, MacFrameType::Data, 0, a, b, 2.002},
        // Conflicting TAs in one PPDU leave its single SNR measurement unattributed.
        {1500, 0, ht, MacFrameType::Data, 8, a, b, 0.02},
        {1500, 1, ht, MacFrameType::Data, 8, b, a, 0.02},
    };
    CHECK(inventory.add(later) == 3);
    later.context = {ch36, 13, {ch36.frequencyHz(), 20e6, 10}, start + 10s};
    later.noise = {std::nullopt, 0};
    CHECK(inventory.add(later) == 3);
    snapshot = inventory.snapshot();
    CHECK(snapshot.unique_unicast == 2 && snapshot.channels.size() == 2);
    CHECK(macEntry(snapshot, 6, a).snr.measurements == 3);
    closeTo(macEntry(snapshot, 6, a).snr.maximum->db, 30.0);
    CHECK(macEntry(snapshot, 6, a).snr.maximum->rx_gain_db == 27);
    CHECK(macEntry(snapshot, 6, a).snr.maximum->segment == 12);
    CHECK(!macEntry(snapshot, 36, a).snr.maximum);
    CHECK(snapshot.channels[0].unattributed_snr.measurements == 3);
    CHECK(snapshot.channels[1].phy.verifiedMpdus() == 3);

    std::ostringstream mac_csv, channels_csv;
    writeInventoryCsv(mac_csv, snapshot);
    writeChannelsCsv(channels_csv, snapshot);
    CHECK(mac_csv.str().starts_with("mac_address,role,band,channel,frequency_mhz,ta_count,ra_count,verified_frames,"
                                    "max_snr_db,snr_measurements,last_seen,legacy_count,ht_count,unknown_count\n"));
    CHECK(mac_csv.str().find("02:00:00:00:00:01,TA/RA,2.4,6,2437.000,6,3,8,30.000,3,2023-11-14T22:13:25Z,3,1,0") !=
          std::string::npos);
    CHECK(channels_csv.str().find("5,36,5180.000,10.000,,0") != std::string::npos);
    std::istringstream csv(channels_csv.str());
    std::string header, row;
    CHECK(std::getline(csv, header));
    CHECK(header.find("dwell_near_full_scale_percent") != std::string::npos);
    CHECK(header.find("count_ht_crc") != std::string::npos);
    const auto columns = std::ranges::count(header, ',');
    while (std::getline(csv, row))
        CHECK(std::ranges::count(row, ',') == columns);
}

class MockRadio final : public ScanReceiver
{
public:
    enum class Mode { Full, Impaired, Timeout, LockFailure, Aborted, BadCleanup };
    struct Plan { Channel channel; Mode mode; };
    std::vector<Plan> plan;
    std::vector<Channel> tuned;
    std::vector<size_t> bursts;
    std::vector<std::string> operations;
    ObservationTime simulated_time = start;
    std::stop_source* interrupt = nullptr;
    std::vector<Sc16> signal;
    unsigned stopped = 0;

    RxSettings tune(const Channel& channel, std::stop_token) override
    {
        CHECK(!running_ && tuned.size() < plan.size() && channel == plan[tuned.size()].channel);
        current_ = plan[tuned.size()].mode;
        tuned.push_back(channel);
        operations.push_back("tune " + std::to_string(channel.number));
        simulated_time += 3s;
        if (current_ == Mode::LockFailure)
            throw std::runtime_error("RX LO did not lock");
        return {channel.frequencyHz(), 20e6, current_ == Mode::Impaired ? 31.0 : 28.0};
    }

    ObservationTime startBurst(size_t samples, double rate_hz) override
    {
        CHECK(!running_ && samples == 10'000'000 && rate_hz == 20e6);
        running_ = true;
        reads_ = 0;
        sent_ = 0;
        bursts.push_back(samples);
        operations.push_back("start " + std::to_string(tuned.back().number));
        return simulated_time;
    }

    ScanRead receive(std::span<Sc16> buffer) override
    {
        CHECK(running_ && !buffer.empty() && sent_ + buffer.size() <= bursts.back());
        ++reads_;
        if (current_ == Mode::Timeout)
            return {0, std::nullopt, false, false, true};
        if (current_ == Mode::Impaired)
        {
            std::mt19937 signs(reads_);
            for (auto& sample : buffer)
                sample = Sc16{static_cast<int16_t>(signs() & 1 ? 32767 : -32768),
                              static_cast<int16_t>(signs() & 1 ? 32767 : -32768)};
            switch (reads_)
            {
            case 1: return {128, -128};                        // Transitional data
            case 2: return {512, 0};
            case 3: return {512, 0};                           // Duplicate samples
            case 4: return {0, std::nullopt, false, true};      // UHD overrun
            case 5: return {0, std::nullopt, false, true, false, true}; // Sequence metadata uses OVERFLOW too.
            default: return {256, 9'999'744, true};            // A gap before the end of the burst
            }
        }
        if (current_ == Mode::Aborted)
        {
            CHECK(interrupt && signal.size() <= buffer.size());
            std::ranges::copy(signal, buffer.begin());
            interrupt->request_stop();
            return {signal.size(), 0};
        }
        if (current_ == Mode::BadCleanup)
            return {0, std::nullopt, true};

        const auto first = sent_;
        sent_ += buffer.size();
        std::ranges::fill(buffer, Sc16{8, 8});
        if (sent_ == bursts.back())
            simulated_time += 500ms;
        return {buffer.size(), static_cast<int64_t>(first), sent_ == bursts.back()};
    }

    void stopBurst() override
    {
        CHECK(running_);
        running_ = false;
        ++stopped;
        operations.push_back("stop " + std::to_string(tuned.back().number));
        if (current_ == Mode::BadCleanup)
            throw std::runtime_error("UHD receive buffer did not drain");
    }

private:
    Mode current_{};
    bool running_ = false;
    size_t sent_ = 0;
    unsigned reads_ = 0;
};

std::vector<Sc16> fixture(const std::filesystem::path& dir, std::string_view name)
{
    std::ifstream manifest(dir / "packets.txt");
    for (std::string line; std::getline(manifest, line);)
    {
        std::istringstream row(line);
        std::string label, format;
        unsigned rate, gi;
        size_t offset, count;
        CHECK(row >> label >> format >> rate >> gi >> offset >> count);
        if (label != name)
            continue;
        std::ifstream iq(dir / "wifi20.sc16", std::ios::binary);
        iq.seekg(static_cast<std::streamoff>(offset * 4));
        std::vector<Sc16> result;
        for (size_t i = 0; i < count; ++i)
        {
            unsigned char bytes[4];
            CHECK(iq.read(reinterpret_cast<char*>(bytes), sizeof bytes));
            const auto read = [&](size_t j) { return static_cast<int16_t>(bytes[j] | unsigned(bytes[j + 1]) << 8); };
            result.emplace_back(read(0), read(2));
        }
        return result;
    }
    throw std::runtime_error("Missing IQ reference packet");
}

void testAcquisition(const std::filesystem::path& dir)
{
    WifiScanner scanner;
    WiFiDemodulator decoder(64);
    uint64_t segment = 0;
    const std::vector<Channel> plan{*wifiChannel(Band::GHz5, 48), *wifiChannel(Band::GHz5, 36),
                                    *wifiChannel(Band::GHz5, 52), *wifiChannel(Band::GHz5, 40)};
    MockRadio radio;
    using Mode = MockRadio::Mode;
    radio.plan = {{plan[0], Mode::Full}, {plan[1], Mode::LockFailure}, {plan[2], Mode::Impaired}, {plan[3], Mode::Timeout}};
    CHECK(scanner.begin(Band::GHz5, plan.size()) && !scanner.clear());
    scanner.run(radio, decoder, plan, segment, {});
    scanner.finish(false);
    const auto result = scanner.snapshot();
    CHECK(radio.tuned == plan);
    CHECK(radio.bursts == std::vector<size_t>{10'000'000, 10'000'000, 10'000'000});
    CHECK(radio.simulated_time == start + 12s + 500ms);
    CHECK(radio.operations == std::vector<std::string>{"tune 48", "start 48", "stop 48", "tune 36",
                                                       "tune 52", "start 52", "stop 52", "tune 40", "start 40", "stop 40"});
    CHECK(result.progress.completed_channels == 2 && result.progress.failed_channels == 2);
    CHECK(result.progress.reception.received == 10'000'768 && result.progress.reception.overruns == 1);
    CHECK(result.progress.reception.lost_samples == 9'999'232 && result.progress.reception.timeouts == 14);
    CHECK(result.progress.reception.expected == 30'000'000 && result.progress.reception.sequence_errors == 1);
    CHECK(result.inventory->channels.size() == plan.size());
    CHECK(result.inventory->channels[0].issue == "RX LO did not lock");
    CHECK(result.inventory->channels[2].noise.linear_power);
    CHECK(result.inventory->channels[3].noise.quiet_windows == 2);
    const auto& quiet = result.inventory->channels[2];
    const auto& impaired = result.inventory->channels[3];
    CHECK(quiet.latest.signal.samples == 10'000'000 && !quiet.latest.signal.clippingWarning());
    CHECK(!quiet.latest.validity.has(rx::Flag::Partial) && quiet.latest.settings.rx_gain_db == 28);
    closeTo(quiet.latest.duration_s, 0.5);
    CHECK(impaired.latest.signal.samples == 768 && impaired.latest.signal.saturated == 768);
    CHECK(impaired.latest.validity.has(rx::Flag::Partial) && impaired.latest.validity.has(rx::Flag::PossibleClipping));
    CHECK(impaired.latest.validity.has(rx::Flag::Discontinuity) && impaired.latest.settings.rx_gain_db == 31);
    CHECK(impaired.latest.reception.discontinuities == 1 && impaired.latest.reception.unknown_loss_events == 0);
    CHECK(std::ranges::any_of(impaired.diagnostics, [](const auto& event) {
        return event.reason == Reason::IqDiscontinuity && event.channel == 52 && event.frequency_hz == 5260e6;
    }));
    CHECK(result.inventory->channels[1].latest.validity.has(rx::Flag::Timeout));
    CHECK(result.inventory->channels[1].latest.reception.lost_samples == 0);

    std::stop_source cancel;
    MockRadio interrupted;
    interrupted.plan = {{plan[0], Mode::Aborted}, {plan[1], Mode::Timeout}};
    interrupted.interrupt = &cancel;
    interrupted.signal = fixture(dir, "legacy9");
    interrupted.signal.resize(interrupted.signal.size() + 10'000, Sc16{8, 8});
    CHECK(scanner.begin(Band::GHz5, 2));
    scanner.run(interrupted, decoder, std::span(plan).first(2), segment, cancel.get_token());
    scanner.finish(true);
    const auto partial = scanner.snapshot();
    CHECK(!partial.progress.active && partial.progress.phase == ScanPhase::Stopped && partial.progress.completed_channels == 0);
    CHECK(interrupted.tuned.size() == 1 && interrupted.stopped == 1 && partial.progress.reception.lost_samples == 0);
    CHECK(partial.progress.verified_mpdus == 1 && partial.inventory->unique_unicast == 1);
    CHECK(partial.inventory->channels[2].unattributed_snr.measurements == 1);
    CHECK(partial.inventory->channels[2].latest_phy.snr.count == 1);
    CHECK(partial.inventory->channels[2].intervals.complete == 1 && partial.inventory->channels[2].intervals.partial == 1);
    CHECK(scanner.clear() && scanner.snapshot().inventory->channels.empty());

    MockRadio unsafe;
    unsafe.plan = {{plan[0], Mode::BadCleanup}, {plan[1], Mode::Timeout}};
    CHECK(scanner.begin(Band::GHz5, 2));
    std::string issue;
    try { scanner.run(unsafe, decoder, std::span(plan).first(2), segment, {}); }
    catch (const std::runtime_error& e) { issue = e.what(); }
    scanner.finish(false, issue);
    CHECK(unsafe.tuned.size() == 1 && scanner.snapshot().progress.phase == ScanPhase::Failed);
}

void testDecoder(const std::filesystem::path& dir)
{
    const auto ch6 = *wifiChannel(Band::GHz24, 6);
    const auto ch44 = *wifiChannel(Band::GHz5, 44);
    IqQueue small_queue(1);
    const Sc16 sample{8, 8};
    CHECK(small_queue.push(std::span(&sample, 1), 0, 61));
    CHECK(!small_queue.push(std::span(&sample, 1), 1, 61));
    small_queue.endDwell(61, 1);
    CHECK(small_queue.stats().dropped_samples == 1 && small_queue.stats().overflows == 1);
    IqBlock block;
    CHECK(small_queue.pop(block) && !block.end_of_dwell && block.segment == 61);
    CHECK(small_queue.pop(block) && block.end_of_dwell && block.segment == 61 && block.discontinuity);
    CHECK(small_queue.push(std::span(&sample, 1), 0, 62));
    CHECK(!small_queue.push(std::span(&sample, 1), 1, 62));
    small_queue.discardPending();
    CHECK(small_queue.stats().queued == 0);
    CHECK(small_queue.push(std::span(&sample, 1), 0, 63));
    CHECK(small_queue.pop(block) && block.segment == 63 && !block.discontinuity);


    WiFiDemodulator decoder(512);
    const DwellContext context{ch6, 71, {ch6.frequencyHz(), 20e6, 30}, start};
    decoder.beginDwell(context);
    CHECK(!decoder.submit(fixture(dir, "legacy9"), 0, context.segment + 1, false));

    std::vector<Sc16> stream(93);
    const auto append = [&](std::span<const Sc16> iq) {
        stream.insert(stream.end(), iq.begin(), iq.end());
        stream.resize(stream.size() + 550);
    };
    const auto legacy_start = stream.size();
    const auto legacy6 = fixture(dir, "legacy6");
    append(legacy6);
    append(fixture(dir, "bad_fcs"));  // Classified legacy by its valid 54 Mb/s L-SIG.
    append(fixture(dir, "mimo"));     // Confirmed HT even with unsupported DATA.
    const auto ampdu_start = stream.size();
    append(fixture(dir, "ampdu"));    // Three valid MPDUs, one HT PPDU.
    append(fixture(dir, "ht_crc"));   // Common preamble and invalid HT-SIG.
    auto vht_like = fixture(dir, "ht2_long");
    std::copy_n(vht_like.begin() + 320, 80, vht_like.begin() + 400); // Real first symbol, quadrature second.
    append(vht_like);
    auto repeated_signal = fixture(dir, "ht2_long");
    std::copy_n(repeated_signal.begin() + 320, 80, repeated_signal.begin() + 400);
    std::copy_n(repeated_signal.begin() + 320, 80, repeated_signal.begin() + 480);
    append(repeated_signal);         // Common preamble with repeated L-SIG remains unknown.

    for (size_t offset = 0; offset < stream.size();)
    {
        const auto count = std::min(stream.size() - offset, 37 + offset % 509);
        CHECK(decoder.submit(std::span(stream).subspan(offset, count), offset, context.segment, offset == 0));
        offset += count;
    }
    auto observed = decoder.finishDwell();
    CHECK(observed.error.empty());
    CHECK(observed.phy.lltf_confirmed == 7 && observed.phy.valid_lsig == 7 && observed.phy.lstf_candidates >= 7);
    CHECK(observed.phy.legacy_ppdus == 2 && observed.phy.ht_ppdus == 2);
    CHECK(observed.phy.unsupported_ht == 1 && observed.phy.unclassified() == 3);
    CHECK(observed.phy.data_attempts == 5 && observed.phy.psdus == 3); // Includes a PSDU with bad FCS.
    CHECK(observed.phy.verifiedMpdus() == 4 && observed.phy.fcs_passed == 4 && observed.phy.fcs_failed == 1);
    CHECK(observed.phy.count(Reason::HtCrc) == 1 && observed.phy.count(Reason::HtUnsupportedMcs) == 1);
    CHECK(observed.phy.count(Reason::HtStreams) == 1 && observed.phy.cfo.count == observed.phy.lltf_confirmed);
    CHECK(observed.packet_powers.size() == observed.phy.lltf_confirmed);
    CHECK(std::ranges::any_of(observed.diagnostics, [&](const auto& event) {
        return event.reason == Reason::FcsInvalid && event.segment == context.segment && event.channel == 6 &&
               event.frequency_hz == context.rx.frequency_hz && event.timestamp > context.acquisition_start &&
               event.lstf_correlation && event.lltf_correlation && event.cfo_hz && event.power &&
               event.phy == WifiPhyFormat::LegacyOfdm && !event.discontinuity;
    }));
    CHECK(observed.mpdus.size() == 4 && observed.mpdus[0].ppdu_start == legacy_start);
    CHECK(observed.mpdus[1].ppdu_start == ampdu_start && observed.mpdus[3].ppdu_start == ampdu_start);
    double expected_power = 0;
    for (const auto x : std::span(legacy6).subspan(192, 128))
        expected_power += std::norm(std::complex<double>{x.real() / sc16_scale, x.imag() / sc16_scale});
    closeTo(observed.mpdus[0].lltf_power, expected_power / 128);
    CHECK(std::ranges::any_of(observed.occupied, [&](auto interval) {
        return interval.first == legacy_start && interval.end == legacy_start + legacy6.size();
    }));

    decoder.beginDwell({ch44, 72, {ch44.frequencyHz(), 20e6, 30}, start + 1s});
    const auto last_ack = fixture(dir, "legacy54_ack");
    CHECK(last_ack.size() == 480); // Ends before the normal L-LTF search lookahead.
    CHECK(decoder.submit(last_ack, 0, 72, true));
    const auto other = decoder.finishDwell();
    CHECK(other.mpdus.size() == 1 && !other.mpdus[0].ta && other.mpdus[0].ppdu_start == 0);
    const auto live = decoder.snapshot();
    CHECK(live.recent_frames.size() == 5 && live.recent_frames[3].channel == ch6);
    CHECK(live.recent_frames.back().segment == 72 && live.recent_frames.back().channel == ch44);

    decoder.beginDwell({ch44, 73, {ch44.frequencyHz(), 20e6, 30}, start + 2s});
    CHECK(decoder.submit(std::span(last_ack).first(320), 0, 73, true));
    const auto truncated = decoder.finishDwell(true);
    CHECK(truncated.phy.lltf_confirmed == 1 && truncated.phy.count(Reason::LsigInsufficient) == 1);
    CHECK(truncated.phy.interrupted_ppdus == 1 && truncated.mpdus.empty());
    CHECK(truncated.diagnostics.back().discontinuity);
}

void testContinuous(const std::filesystem::path& dir)
{
    WiFiDemodulator decoder(64);
    decoder.enable(true, 20e6);
    uint64_t segment = 90;
    const WifiRxMonitor::Clock::time_point now{};
    WifiRxMonitor monitor(decoder, segment, {}, now);
    rx::Read read{};
    read.settings = {2437e6, 20e6, 28};
    read.first_sample = 0;
    const std::vector<Sc16> quiet(9'216, Sc16{8, -8});
    read.count = quiet.size();
    CHECK(monitor.ingest(read, quiet, now + 500ms));
    const auto& quiet_report = *monitor.snapshot().latest;
    CHECK(quiet_report.noise.quiet_windows == 36 && quiet_report.noise.linear_power);
    CHECK((!quiet_report.validity.has(rx::Flag::Partial) && quiet_report.signal.samples == quiet.size()));

    const auto packet = fixture(dir, "legacy9");
    read.first_sample = quiet.size();
    read.count = packet.size();
    CHECK(!monitor.ingest(read, packet, now + 501ms));
    const auto await = [&](auto predicate) {
        const auto limit = std::chrono::steady_clock::now() + 5s;
        auto snapshot = decoder.snapshot();
        while (!predicate(snapshot))
        {
            CHECK(std::chrono::steady_clock::now() < limit);
            std::this_thread::sleep_for(1ms);
            snapshot = decoder.snapshot();
        }
        return snapshot;
    };
    const auto decoded = await([](const auto& snapshot) { return snapshot.phy.verifiedMpdus() == 1; });
    CHECK(decoded.phy.snr.count == 1 && decoded.phy.fcs_passed == 1);
    CHECK(decoded.recent_frames.back().diagnostic.channel == 6 && decoded.recent_frames.back().diagnostic.snr_db);
    CHECK(decoded.recent_frames.back().diagnostic.phy == WifiPhyFormat::LegacyOfdm);

    const auto long_packet = fixture(dir, "legacy6");
    read.first_sample = *read.first_sample + read.count;
    read.count = 760;
    CHECK(!monitor.ingest(read, long_packet, now + 502ms));
    rx::Read overflow{};
    overflow.settings = read.settings;
    overflow.error = rx::Error::Overflow;
    CHECK(!monitor.ingest(overflow, quiet, now + 503ms));
    const auto interrupted = await([](const auto& snapshot) { return snapshot.phy.interrupted_ppdus == 1; });
    CHECK(interrupted.phy.verifiedMpdus() == 1 && interrupted.phy.count(Reason::DataInsufficient) == 1);
    CHECK(interrupted.recent_diagnostics.back().discontinuity &&
          interrupted.recent_diagnostics.back().segment == 91);

    read.first_sample = *read.first_sample + read.count + 1024;
    read.count = quiet.size();
    CHECK(monitor.ingest(read, quiet, now + 1000ms));
    const auto& latest = *monitor.snapshot().latest;
    CHECK(latest.validity.has(rx::Flag::Discontinuity) && latest.segment == 92);
    CHECK(latest.reception.lost_samples == 1024 && latest.reception.unknown_loss_events == 0 &&
          latest.reception.discontinuities == 1 && latest.reception.overruns == 1);
    CHECK(latest.reception.partial_blocks == 1 && latest.reception.expected == latest.reception.received + 1024);
    CHECK(monitor.snapshot().intervals.complete == 1 && monitor.snapshot().intervals.partial == 1);

    const std::vector<Sc16> clipped(256, Sc16{-32768, 0});
    read.settings = {5260e6, 20e6, 40};
    read.first_sample = 10;
    read.count = clipped.size();
    read.settings_changed = true;
    CHECK(!monitor.ingest(read, clipped, now + 1010ms));
    CHECK(monitor.finish(now + 1011ms));
    const auto& retuned = *monitor.snapshot().latest;
    CHECK(retuned.segment == 93 && retuned.settings.frequency_hz == 5260e6 && retuned.settings.rx_gain_db == 40);
    CHECK(retuned.reception.lost_samples == 0 && retuned.signal.samples == 256 && retuned.signal.saturated == 256);
    CHECK(retuned.validity.has(rx::Flag::SettingsChanged) && retuned.validity.has(rx::Flag::PossibleClipping));
    CHECK(monitor.snapshot().diagnostics.back().reason == Reason::SettingsChanged);
    CHECK(monitor.snapshot().diagnostics.back().channel == 52);
}

void benchmarkPower()
{
    constexpr size_t count = 10'000'000, block = 32768, trials = 11;
    std::vector<Sc16> iq(count);
    std::mt19937 random(470);
    std::uniform_int_distribution<int> value(-1000, 1000);
    for (auto& sample : iq)
        sample = {static_cast<int16_t>(value(random)), static_cast<int16_t>(value(random))};

    const auto measure = [&](bool with_signal) {
        std::array<double, trials> times;
        NoisePowerWindows windows(count);
        for (auto& ms : times)
        {
            rx::SignalAccumulator accumulator;
            windows.reset();
            const auto begin = std::chrono::steady_clock::now();
            for (size_t first = 0; first < iq.size(); first += block)
                windows.add(first, std::span(iq).subspan(first, std::min(block, count - first)),
                            with_signal ? &accumulator : nullptr);
            const auto floor = windows.estimate({});
            const auto quality = accumulator.snapshot();
            ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
            CHECK(floor.linear_power);
            if (with_signal)
                CHECK(quality.samples == count && quality.mean_power > 0);
        }
        std::ranges::sort(times);
        return times[trials / 2];
    };
    const auto baseline = measure(false);
    const auto diagnostics = measure(true);
    std::cout << "Median ms per 10M sc16 (500 ms at 20 MS/s): P10 " << baseline
              << ", P10 + IQ quality " << diagnostics << ", delta " << diagnostics - baseline << '\n';
}
}

int main(int argc, char** argv)
{
    try
    {
        CHECK(argc == 3);
        const std::string_view suite = argv[1];
        if (suite == "channels") testChannels();
        else if (suite == "power") testPower();
        else if (suite == "inventory") testInventory();
        else if (suite == "acquisition") testAcquisition(argv[2]);
        else if (suite == "decoder") testDecoder(argv[2]);
        else if (suite == "continuous") testContinuous(argv[2]);
        else if (suite == "benchmark") benchmarkPower();
        else CHECK(false);
        std::cout << suite << " passed\n";
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
