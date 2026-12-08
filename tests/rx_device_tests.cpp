#include "USRPDevice.h"
#include "SpectrumDisplay.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <numbers>
#include <numeric>
#include <stdexcept>

using namespace std::chrono_literals;
using Band = wifi::Band;
using Phase = rx::SpectrumState;
using State = rx::State;
using Sample = std::complex<int16_t>;

namespace {
void check(bool ok, const char* expr, int line)
{
    if (!ok)
        throw std::runtime_error("line " + std::to_string(line) + " failed: " + expr);
}
#define CHECK(...) check(static_cast<bool>((__VA_ARGS__)), #__VA_ARGS__, __LINE__)

template<class Predicate>
void waitFor(Predicate done)
{
    const auto end = std::chrono::steady_clock::now() + 8s;
    while (!done())
    {
        CHECK(std::chrono::steady_clock::now() < end);
        std::this_thread::sleep_for(1ms);
    }
}

// Only the mock owner touches streamer-local state. Atomics below are the
// script and observations shared between the radio worker and simulated UI.
struct Radio
{
    std::atomic_int devices{0}, streams{0}, opens{0}, creates{0}, live_starts{0}, bursts{0};
    std::atomic_int serial_reopens{0}, finite_aborts{0}, redundant_stops{0}, residue_drained{0};
    std::atomic_int starve_live_starts{0}, starve_bursts{0}, fail_stream_create{0};
    std::atomic_bool fail_device_open{false}, fatal_live{false}, fatal_burst{false};
    std::atomic_bool hold_finite{false}, hold_live{false}, hold_stop{false};
    std::atomic_bool finite_read_waiting{false}, stop_waiting{false};
    std::atomic_bool interrupt_live{false}, overlap{false};
    bool experiment = false;
    std::atomic_bool quiet{false};
    std::atomic_size_t requested_samples{0};
    std::atomic_int waiting_live_start{0}, expected_bin{0}, stale_reads{0}, early_overflows{0}, early_timeouts{0};
    std::atomic_int clock{1};
    std::atomic<double> hz{0}, rate{0}, gain{0};
    std::vector<Sample> fixture;
} radio;

bool consume(std::atomic_int& count)
{
    // The script sets these counts before starting the request. Only the owner consumes them.
    if (count.load() <= 0) return false;
    --count;
    return true;
}

void fillTone(Sample* dst, size_t n, int bin)
{
    for (size_t i = 0; i < n; ++i)
    {
        const auto value = std::polar(5000.0, 2 * std::numbers::pi * bin * i / n);
        dst[i] = {static_cast<int16_t>(value.real()), static_cast<int16_t>(value.imag())};
    }
}
}

namespace uhd {
std::string rx_metadata_t::strerror() const
{
    switch (error_code)
    {
    case ERROR_CODE_NONE: return "NONE";
    case ERROR_CODE_TIMEOUT: return "TIMEOUT";
    case ERROR_CODE_OVERFLOW: return "OVERFLOW";
    default: return "BROKEN_CHAIN";
    }
}

usrp::multi_usrp::sptr usrp::multi_usrp::make(const device_addr_t& address)
{
    CHECK(address.get("args", "") == "type=x300");
    if (radio.opens++)
    {
        CHECK(address.get("serial", "") == "X310-test");
        ++radio.serial_reopens;
    }
    if (radio.fail_device_open)
        throw std::runtime_error("mock X310 open failed");
    if (radio.devices++ != 0 || radio.streams != 0)
        radio.overlap = true;
    radio.hz = radio.rate = radio.gain = 0;
    return std::make_shared<multi_usrp>();
}

usrp::multi_usrp::~multi_usrp()
{
    if (--radio.devices != 0 || radio.streams != 0) radio.overlap = true;
}

device_addr_t usrp::multi_usrp::get_usrp_rx_info() const
{
    device_addr_t info;
    info["mboard_serial"] = "X310-test";
    info["rx_antenna"] = "RX2";
    info["rx_subdev_spec"] = "A:0";
    info["rx_subdev_name"] = "UBX-160";
    info["rx_serial"] = "UBX-test";
    return info;
}

void usrp::multi_usrp::set_rx_freq(double hz) { radio.hz = hz; }
void usrp::multi_usrp::set_rx_rate(double hz) { radio.rate = hz; }
void usrp::multi_usrp::set_rx_gain(double db) { radio.gain = db; }
double usrp::multi_usrp::get_rx_freq() const { return radio.hz; }
double usrp::multi_usrp::get_rx_rate() const { return radio.rate; }
double usrp::multi_usrp::get_rx_gain() const { return radio.gain; }
time_spec_t usrp::multi_usrp::get_time_now() const { return time_spec_t(radio.clock++); }

rx_streamer::sptr usrp::multi_usrp::get_rx_stream(const stream_args_t&)
{
    ++radio.creates;
    if (consume(radio.fail_stream_create))
        throw std::runtime_error("mock get_rx_stream failed");
    return std::make_shared<rx_streamer>();
}

rx_streamer::rx_streamer()
{
    if (radio.streams++ != 0 || radio.devices != 1) radio.overlap = true;
}

rx_streamer::~rx_streamer()
{
    if (owner_ != std::this_thread::get_id() || --radio.streams != 0) radio.overlap = true;
}

void rx_streamer::issue_stream_cmd(const stream_cmd_t& cmd)
{
    CHECK(owner_ == std::this_thread::get_id());
    if (cmd.stream_mode == stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS)
    {
        CHECK(cmd.stream_now);
        if (cmd_.stream_mode == stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE) ++radio.finite_aborts;
        if (cmd_.stream_mode == stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS) ++radio.redundant_stops;
        if (radio.hold_stop)
        {
            radio.stop_waiting = true;
            waitFor([] { return !radio.hold_stop; });
        }
        residual_ = 2;
    }
    else
    {
        CHECK(!cmd.stream_now && cmd.time_spec.get_real_secs() > 0);
        CHECK(cmd_.stream_mode == stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS && !residual_);
        offset_ = 0;
        sequence_ = 0;
        if (cmd.stream_mode == stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE)
        {
            ++radio.bursts;
            CHECK(radio.rate == 20e6);
            if (!radio.experiment)
            {
                CHECK(cmd.num_samps == 10'000'000);
                CHECK(radio.hz == 2412e6 || radio.hz == 5180e6);
            }
            radio.requested_samples = cmd.num_samps;
            starved_ = consume(radio.starve_bursts);
        }
        else
        {
            tone_bin_ = 3 + ++radio.live_starts % 32;
            radio.expected_bin = tone_bin_;
            starved_ = consume(radio.starve_live_starts);
        }
    }
    cmd_ = cmd;
}

size_t rx_streamer::recv(Sample* dst, size_t size, rx_metadata_t& md, double)
{
    CHECK(owner_ == std::this_thread::get_id());
    const auto timeout = [&]() -> size_t { md.error_code = rx_metadata_t::ERROR_CODE_TIMEOUT; return 0; };
    if (cmd_.stream_mode == stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS)
    {
        if (residual_ == 2)
        {
            --residual_;
            md.error_code = rx_metadata_t::ERROR_CODE_OVERFLOW;
            ++radio.residue_drained;
            return 0;
        }
        if (residual_ == 1)
        {
            --residual_;
            dst[0] = {66, -66};
            ++radio.residue_drained;
            return 1;
        }
        return timeout(); // A dead handle also drains to two perfectly quiet reads.
    }

    const bool finite = cmd_.stream_mode == stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE;
    if (finite ? radio.fatal_burst.exchange(false) : radio.fatal_live.exchange(false))
    {
        md.error_code = rx_metadata_t::ERROR_CODE_BROKEN_CHAIN;
        return 0;
    }
    if (!finite && radio.interrupt_live.exchange(false)) starved_ = true;
    if (starved_)
    {
        std::this_thread::sleep_for(10ms);
        if (++sequence_ % 10 < 7) return timeout();
        md.error_code = rx_metadata_t::ERROR_CODE_OVERFLOW;
        return 0;
    }

    md.has_time_spec = true;
    md.time_spec = cmd_.time_spec + time_spec_t::from_ticks(offset_, radio.rate);
    if (finite)
    {
        if (!offset_)
        {
            const auto n = (std::min)(size, radio.fixture.size());
            if (radio.quiet) std::fill_n(dst, n, Sample{1, 0});
            else std::copy_n(radio.fixture.begin(), n, dst);
            offset_ += n;
            return n;
        }
        if (radio.hold_finite)
        {
            radio.finite_read_waiting = true;
            std::this_thread::sleep_for(2ms);
            return timeout();
        }
        if (radio.experiment && cmd_.num_samps > 10'000'000 && !sequence_++)
        {
            const auto n = (std::min<size_t>)(size, 8192);
            md.time_spec = cmd_.time_spec + time_spec_t::from_ticks(cmd_.num_samps / 2, radio.rate);
            std::fill_n(dst, n, radio.quiet ? Sample{1, 0} : Sample{32767, -32768});
            return n;
        }
        // Skip the quiet middle of the 500 ms dwell. The real scan records
        // that timestamp gap, keeps the decoded fixture and sees the real EOB.
        const auto n = (std::min<size_t>)(size, 16);
        md.time_spec = cmd_.time_spec + time_spec_t::from_ticks(cmd_.num_samps - n, radio.rate);
        std::fill_n(dst, n, Sample{});
        md.end_of_burst = true;
        cmd_.stream_mode = stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS;
        residual_ = 2;
        return n;
    }

    // Deliver the observed 7 timeouts + 3 overruns quickly, then two entire
    // stale FFTs, one timestamped before START and one without a timestamp.
    const auto seq = sequence_++;
    if (seq < 7) { ++radio.early_timeouts; return timeout(); }
    if (seq < 10) { ++radio.early_overflows; md.error_code = rx_metadata_t::ERROR_CODE_OVERFLOW; return 0; }
    if (seq < 12)
    {
        ++radio.stale_reads;
        md.time_spec = cmd_.time_spec - time_spec_t(0.04);
        md.has_time_spec = seq == 10;
        fillTone(dst, size, 97);
        return size;
    }
    if (radio.hold_live)
    {
        radio.waiting_live_start = radio.live_starts.load();
        std::this_thread::sleep_for(2ms);
        return timeout();
    }
    fillTone(dst, size, tone_bin_);
    offset_ += size;
    std::this_thread::sleep_for(1ms);
    return size;
}
}

namespace {
bool refresh(USRPDevice& device, SpectrumDisplay& view)
{
    return view.refresh([&](auto& bins, auto& rf) { return device.TakeSpectrumFrame(bins, rf); });
}

void expectNewFrame(USRPDevice& device, SpectrumDisplay& view)
{
    waitFor([&] { return refresh(device, view); });
    CHECK(device.GetSpectrumState() == Phase::Live);
    CHECK(view.bins.size() == device.GetFFTSize());
    const auto peak = std::max_element(view.bins.begin(), view.bins.end()) - view.bins.begin();
    CHECK(peak == static_cast<ptrdiff_t>(view.bins.size() / 2) + radio.expected_bin);
    CHECK(view.settings.frequency_hz == radio.hz && view.settings.rate_hz == radio.rate &&
          view.settings.rx_gain_db == radio.gain);
}

void testHandoffs(USRPDevice& device)
{
    CHECK(device.SetFrequency(925) == 925 && device.SetSamplingRate(10) == 10 && device.SetRXGain(17) == 17);
    device.SetFFTSize(2048);
    SpectrumDisplay view;
    view.average.enabled = true;
    CHECK(device.StartStream(false));
    expectNewFrame(device, view);
    CHECK(device.SetFrequency(930) == 930 && device.SetSamplingRate(5) == 5 && device.SetRXGain(18) == 18);
    device.SetFFTSize(4096);
    expectNewFrame(device, view);
    for (int cycle = 0; cycle < 40; ++cycle)
    {
        const auto frozen = view.average.display(view.bins);
        const auto raw = view.bins;
        const int previous = radio.live_starts;
        radio.hold_finite = true;
        radio.finite_read_waiting = false;
        radio.hold_live = true;
        CHECK(device.StartWiFiScan(cycle % 2 == 0 ? Band::GHz24 : Band::GHz5));
        waitFor([] { return radio.finite_read_waiting.load(); });
        CHECK(device.GetSpectrumState() == Phase::PausedForScan && device.GetRxState() == State::WiFiScanning);
        CHECK(!device.StartWiFiScan(Band::GHz5) && !device.StartStream(true));
        CHECK(radio.rate == 20e6 && radio.hz != view.settings.frequency_hz);
        CHECK(device.SetFrequency(4400) == 930 && device.SetRXGain(29) == 18);
        CHECK(!refresh(device, view) && view.bins == raw && view.average.display(view.bins) == frozen);
        radio.hold_finite = false;
        waitFor([&] { return radio.waiting_live_start == previous + 1; });
        CHECK(device.GetSpectrumState() == Phase::WaitingForFrame && !refresh(device, view));
        CHECK(view.average.display(view.bins) == frozen);
        CHECK(radio.hz == 930e6 && radio.rate == 5e6 && radio.gain == 18);
        radio.hold_live = false;
        expectNewFrame(device, view);
        CHECK(previous + 1 == radio.live_starts && view.bins != raw);
        const auto result = device.GetWiFiScanStatus();
        CHECK(!result.progress.active && result.progress.phase == wifi::ScanPhase::Completed);
        CHECK(result.progress.completed_channels == 1 && result.progress.verified_mpdus > 0);
        CHECK(!result.inventory->macs.empty() && result.inventory->channels.size() == (cycle == 0 ? 1u : 2u));
    }
    CHECK(radio.bursts == 40 && radio.creates == radio.live_starts + radio.bursts);
    CHECK(radio.redundant_stops == 0 && radio.finite_aborts == 0 && radio.residue_drained >= 160);
    CHECK(radio.stale_reads == 2 * radio.live_starts && radio.early_timeouts == 7 * radio.live_starts &&
          radio.early_overflows == 3 * radio.live_starts);
    device.StopStream();
}

void testTransport(USRPDevice& device)
{
    SpectrumDisplay view;
    device.SetFFTSize(2048);
    radio.starve_live_starts = 1;
    CHECK(device.StartStream(false));
    expectNewFrame(device, view);
    CHECK(radio.creates == 2 && radio.opens == 1); // Quiet but permanently starved original handle.

    radio.interrupt_live = true;
    waitFor([&] { return radio.opens == 2; }); // One positive read must not refill the session budget.
    expectNewFrame(device, view);
    CHECK(radio.creates == 3 && radio.serial_reopens == 1);
    const auto frozen = view.bins;
    radio.interrupt_live = true;
    waitFor([&] { return device.GetRxState() == State::Faulted; });
    CHECK(device.GetSpectrumState() == Phase::Failed && !refresh(device, view) && view.bins == frozen);
    CHECK(device.GetRxError().find("exhausted after 2 attempts") != std::string::npos);

    // Explicit retry from Faulted targets the original serial and restores RF.
    CHECK(device.StartStream(false));
    expectNewFrame(device, view);
    device.StopStream();
    const int opens = radio.opens;
    radio.fail_stream_create = 2; // Initial create and same-device recreation both fail.
    CHECK(device.StartStream(false));
    expectNewFrame(device, view);
    CHECK(radio.opens == opens + 1 && radio.hz == 2437e6 && radio.rate == 20e6 && radio.gain == 30);
    device.StopStream();

    radio.fail_stream_create = 2;
    radio.fail_device_open = true;
    CHECK(device.StartStream(false));
    waitFor([&] { return device.GetRxState() == State::Faulted; });
    CHECK(device.GetRxError().find("mock X310 open failed") != std::string::npos);
    CHECK(device.GetSpectrumState() == Phase::Failed && !refresh(device, view));
    radio.fail_device_open = false;
    CHECK(device.StartStream(false));
    expectNewFrame(device, view);

    const int bursts = radio.bursts;
    radio.starve_bursts = 1;
    CHECK(device.StartWiFiScan(Band::GHz24));
    waitFor([&] { return !device.ScanRequested(); });
    expectNewFrame(device, view);
    CHECK(radio.bursts == bursts + 2 && device.GetWiFiScanStatus().progress.completed_channels == 1);
    CHECK(device.GetWiFiScanStatus().progress.verified_mpdus > 0);

    radio.fatal_burst = true;
    CHECK(device.StartWiFiScan(Band::GHz5));
    waitFor([&] { return !device.ScanRequested(); });
    expectNewFrame(device, view);
    CHECK(device.GetWiFiScanStatus().progress.phase == wifi::ScanPhase::Failed);
    CHECK(device.GetWiFiScanStatus().progress.issue.find("BROKEN_CHAIN") != std::string::npos);

    const int creates = radio.creates;
    radio.fatal_live = true;
    waitFor([&] { return device.GetSpectrumState() == Phase::Failed; });
    CHECK(device.GetRxError().find("BROKEN_CHAIN") != std::string::npos && radio.creates == creates);
    CHECK(!refresh(device, view));
    device.DisableSpectrum();
}

void testCancellation(USRPDevice& device)
{
    device.SetFFTSize(2048);
    SpectrumDisplay view;
    CHECK(device.StartWiFiScan(Band::GHz24)); // First mode since application startup.
    waitFor([&] { return !device.ScanRequested(); });
    CHECK(device.GetSpectrumState() == Phase::Off && radio.live_starts == 0 && !refresh(device, view));
    CHECK(device.StartStream(false));
    expectNewFrame(device, view);

    radio.hold_stop = true;
    CHECK(device.StartWiFiScan(Band::GHz5));
    waitFor([] { return radio.stop_waiting.load(); });
    // These calls must return while the owner is blocked in UHD STOP. Only
    // this UI thread can release the gate. No second scan or START can enter.
    for (int i = 0; i < 20; ++i)
        CHECK(!device.StartWiFiScan(Band::GHz24) && !device.StartStream(false));
    device.StopWiFiScan();
    CHECK(!device.ScanRequested() && radio.bursts == 1);
    radio.hold_stop = false;
    expectNewFrame(device, view);

    for (const bool disable : {false, true})
    {
        radio.finite_read_waiting = false;
        radio.hold_finite = true;
        CHECK(device.StartWiFiScan(Band::GHz5));
        waitFor([] { return radio.finite_read_waiting.load(); });
        if (disable) device.DisableSpectrum();
        device.StopWiFiScan();
        device.StopWiFiScan();
        waitFor([&] { return !device.ScanRequested(); });
        radio.hold_finite = false;
        const auto result = device.GetWiFiScanStatus();
        CHECK(result.progress.phase == wifi::ScanPhase::Stopped && !result.inventory->macs.empty());
        if (!disable) expectNewFrame(device, view);
        else CHECK(device.GetRxState() == State::Idle && device.GetSpectrumState() == Phase::Off && !refresh(device, view));
    }
    CHECK(radio.finite_aborts == 2 && radio.redundant_stops == 0);
}

void testProtection(USRPDevice& device)
{
    using namespace protection;
    radio.experiment = true;
    device.SetFFTSize(2048);
    CHECK(device.SetFrequency(925) == 925 && device.SetSamplingRate(5) == 5 && device.SetRXGain(17) == 17);
    SpectrumDisplay spectrum;
    CHECK(device.StartStream(false));
    expectNewFrame(device, spectrum);
    CHECK(device.StartWiFiScan(Band::GHz24));
    waitFor([&] { return !device.ScanRequested(); });
    expectNewFrame(device, spectrum);
    const auto scan_inventory = device.GetWiFiScanStatus().inventory;
    CHECK(!scan_inventory->macs.empty());
    const auto frozen = spectrum.bins;

    const auto channel = *wifi::wifiChannel(Band::GHz24, 1);
    Plan fixed{Mode::FixedChannel, {channel}, 5000, 21, {0.93, 0.05}};
    radio.hold_finite = true;
    auto baseline = device.StartProtectionCapture(fixed);
    CHECK(baseline.valid());
    waitFor([] { return radio.finite_read_waiting.load(); });
    CHECK(device.GetSpectrumState() == Phase::PausedForScan && !refresh(device, spectrum) && spectrum.bins == frozen);
    CHECK(radio.rate == 20e6 && radio.gain == 21 && radio.requested_samples == 100'000'000);
    CHECK(!device.StartProtectionCapture(fixed).valid());
    radio.hold_finite = false;
    CHECK(baseline.wait_for(8s) == std::future_status::ready);
    Experiment experiment;
    experiment.baseline = std::make_shared<const Capture>(baseline.get());
    expectNewFrame(device, spectrum);
    CHECK(spectrum.settings.rate_hz == 5e6 && spectrum.settings.frequency_hz == 925e6 &&
          spectrum.settings.rx_gain_db == 17);
    const auto* b = primaryDwell(*experiment.baseline, channel);
    CHECK(b && b->series.size() == 10 && std::abs(b->series.back().end_s - 5) < 1e-9);
    CHECK(b->rx.reception.received == radio.fixture.size() + 8192 + 16);
    CHECK(b->rx.reception.expected == 100'000'000 && b->rx.reception.lost_samples > 0);
    CHECK(b->rx.validity.has(rx::Flag::Partial) && b->rx.validity.has(rx::Flag::PossibleClipping));
    CHECK(b->path.antenna == "RX2" && b->path.frontend == "UBX-160" && b->phy.verifiedMpdus() > 0);
    CHECK(b->series.front().phy.lltf_confirmed > 0 && b->series.front().phy.verifiedMpdus() > 0);
    const auto valid = std::accumulate(b->series.begin(), b->series.end(), uint64_t{0},
        [](auto count, const auto& bin) { return count + bin.received; });
    CHECK(valid == b->rx.reception.received);

    radio.quiet = true;
    CHECK(device.SetRXGain(15) == 15);
    auto active = device.StartProtectionCapture(fixed);
    CHECK(active.valid() && active.wait_for(8s) == std::future_status::ready);
    experiment.active = std::make_shared<const Capture>(active.get());
    expectNewFrame(device, spectrum);
    const auto* a = primaryDwell(*experiment.active, channel);
    CHECK(a && incompatibility(*experiment.baseline, *experiment.active).empty() && incompatibility(*b, *a).empty());
    CHECK(a->phy.verifiedMpdus() == 0 && !value(a, Metric::Snr, -120) && value(a, Metric::VerifiedRate, -120) == 0);
    CHECK(value(a, Metric::Activity, -120) == 0 && value(b, Metric::Activity, -120).value_or(0) > 0);
    CHECK(device.GetRXGain() == 15 && device.GetWiFiScanStatus().inventory == scan_inventory);

    // Each requested channel is present even when no MAC frames were decoded.
    Plan sweep{Mode::ChannelScan, {channel, *wifi::wifiChannel(Band::GHz24, 6)}, 500, 19, {}};
    auto scan = device.StartProtectionCapture(sweep);
    CHECK(scan.valid() && scan.wait_for(8s) == std::future_status::ready);
    const auto result = scan.get();
    CHECK(result.attempts.size() == 2 && result.attempts[0].channel == sweep.channels[0] &&
          result.attempts[1].channel == sweep.channels[1]);
    for (const auto& dwell : result.attempts)
        CHECK(dwell.requested_samples == 10'000'000 && dwell.power.windows > 0 && dwell.phy.verifiedMpdus() == 0);
    expectNewFrame(device, spectrum);

    // Repeated replacement releases prior measurements, including the largest
    // fixed capture. Only summaries survive the receive worker.
    for (int i = 0; i < 7; ++i)
    {
        std::weak_ptr<const Capture> previous = experiment.active;
        fixed.duration_ms = i == 0 ? 30000 : i == 1 ? 10000 : 5000;
        auto next = device.StartProtectionCapture(fixed);
        CHECK(next.valid() && next.wait_for(8s) == std::future_status::ready);
        experiment.active = std::make_shared<const Capture>(next.get());
        CHECK(previous.expired() && experiment.active->attempts.size() == 1);
        CHECK(experiment.active->attempts[0].requested_samples == uint64_t(fixed.duration_ms) * 20000);
        CHECK(experiment.active->attempts[0].series.size() <= 61);
        expectNewFrame(device, spectrum);
    }

    radio.hold_finite = true;
    radio.finite_read_waiting = false;
    auto cancelled = device.StartProtectionCapture(fixed);
    CHECK(cancelled.valid());
    waitFor([] { return radio.finite_read_waiting.load(); });
    device.StopWiFiScan();
    CHECK(cancelled.wait_for(8s) == std::future_status::ready);
    const auto partial = cancelled.get();
    CHECK(partial.outcome == Outcome::Cancelled && partial.attempts.size() == 1 &&
          partial.attempts[0].rx.validity.has(rx::Flag::Partial));
    radio.hold_finite = false;
    expectNewFrame(device, spectrum);
    CHECK(!radio.overlap && radio.finite_aborts == 1);
}

}

int main(int argc, char** argv)
{
    try
    {
        CHECK(argc == 3);
        std::ifstream file(std::filesystem::path(argv[2]) / "wifi20.sc16", std::ios::binary);
        radio.fixture.resize(16384);
        CHECK(file.read(reinterpret_cast<char*>(radio.fixture.data()), radio.fixture.size() * sizeof(Sample)));
        {
            bool ok = false;
            USRPDevice device(ok);
            CHECK(ok);
            const std::string suite = argv[1];
            if (suite == "handoffs") testHandoffs(device);
            else if (suite == "transport") testTransport(device);
            else if (suite == "cancellation") testCancellation(device);
            else if (suite == "protection") testProtection(device);
            else throw std::runtime_error("Unknown suite " + suite);
        }
        CHECK(!radio.overlap && radio.streams == 0 && radio.devices == 0);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
