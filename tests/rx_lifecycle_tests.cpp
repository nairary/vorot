#include "ReaTimeFFT.h"
#include "RxLifecycle.h"
#include "RxStream.h"
#include "WiFiDemodulator.h"
#include "WifiRxMonitor.h"
#include "WifiScanner.h"

#include <array>
#include <deque>
#include <numbers>
#include <stdexcept>
#include <string_view>

namespace {
using namespace std::chrono_literals;
using rx::Error;
using rx::Read;
using rx::State;
using wifi::Sc16;

void check(bool condition, const char* expression, int line)
{
    if (!condition)
        throw std::runtime_error("Line " + std::to_string(line) + ": " + expression);
}
#define CHECK(...) check(static_cast<bool>((__VA_ARGS__)), #__VA_ARGS__, __LINE__)

template<class Predicate>
void waitFor(Predicate done)
{
    const auto until = std::chrono::steady_clock::now() + 10s;
    while (!done())
    {
        CHECK(std::chrono::steady_clock::now() < until);
        std::this_thread::sleep_for(1ms);
    }
}

constexpr size_t fft_size = 16;
std::array<Sc16, fft_size> testTone()
{
    std::array<Sc16, fft_size> tone;
    for (size_t i = 0; i < tone.size(); ++i)
    {
        const auto x = std::polar(1000.0, 2 * std::numbers::pi * 2 * double(i) / tone.size());
        tone[i] = {static_cast<int16_t>(std::lround(x.real())), static_cast<int16_t>(std::lround(x.imag()))};
    }
    return tone;
}

Read timeout()
{
    return {0, Error::Timeout, false, false, false, "Timeout"};
}

// Model the UHD 4.10 behavior where an old EOB/short read, a quiet period
// and deferred metadata can still be consumed after STOP.
class MockStreamer
{
public:
    void start()
    {
        CHECK(!running_ && residual_.empty());
        owner_ = std::this_thread::get_id();
        running_ = true;
        offset_ = 0;
        ++starts;
    }

    void checkOwner() const
    {
        CHECK(running_ && owner_ == std::this_thread::get_id());
    }

    void stop()
    {
        if (!running_)
            return;
        checkOwner();
        running_ = false;
        ++stops;
        residual_ = {{4, Error::None, false, true, false, {}}, timeout(),
                     {0, Error::Overflow, true, false, false, "Old sequence error"}, timeout(),
                     {2, Error::None, false, false, false, {}}, timeout(), timeout()};
    }

    void quiesce()
    {
        stop();
        rx::drain([&] {
            CHECK(!running_);
            if (residual_.empty())
                return timeout();
            const auto read = residual_.front();
            residual_.pop_front();
            discarded += read.count;
            deferred_errors += read.out_of_sequence;
            return read;
        });
    }

    Read spectrum(std::span<Sc16> output)
    {
        checkOwner();
        // Deliberately deliver a normal FFT frame in short reads.
        const auto tone = testTone();
        const auto count = std::min({size_t{5}, output.size(), tone.size() - offset_});
        std::copy_n(tone.begin() + offset_, count, output.begin());
        offset_ = (offset_ + count) % tone.size();
        return {count, Error::None, false, false, false, {}};
    }

    unsigned starts = 0;
    unsigned stops = 0;
    uint64_t discarded = 0;
    uint64_t deferred_errors = 0;

private:
    bool running_ = false;
    std::thread::id owner_;
    std::deque<Read> residual_;
    size_t offset_ = 0;
};

class ScanRadio final : public wifi::ScanReceiver
{
public:
    enum class Outcome { Complete, Interrupted, Overflow, Timeout };
    ScanRadio(MockStreamer& stream, Outcome outcome, std::atomic_bool& entered)
        : stream_(stream), outcome_(outcome), entered_(entered) {}

    wifi::RxSettings tune(const wifi::Channel& channel, std::stop_token stop) override
    {
        stop_ = stop;
        return {channel.frequencyHz(), 20e6, 30};
    }

    wifi::ObservationTime startBurst(size_t samples, double rate) override
    {
        CHECK(samples == 10'000'000 && rate == 20e6);
        stream_.start();
        target_ = samples;
        return {};
    }

    wifi::ScanRead receive(std::span<Sc16> output) override
    {
        stream_.checkOwner();
        entered_.store(true);
        if (outcome_ == Outcome::Interrupted)
        {
            waitFor([&] { return stop_.stop_requested(); });
            return {0, {}, false, false, true};
        }
        if (outcome_ == Outcome::Overflow && !overflow_reported_)
        {
            overflow_reported_ = true;
            return {0, {}, false, true, false};
        }
        if (outcome_ == Outcome::Overflow || outcome_ == Outcome::Timeout)
            return {0, {}, false, false, true};

        std::ranges::fill(output, Sc16{8, 8});
        const auto first = received_;
        received_ += output.size();
        return {output.size(), static_cast<int64_t>(first), received_ == target_};
    }

    void stopBurst() override { stream_.quiesce(); }

private:
    MockStreamer& stream_;
    Outcome outcome_;
    std::atomic_bool& entered_;
    std::stop_token stop_;
    bool overflow_reported_ = false;
    size_t target_ = 0;
    size_t received_ = 0;
};

void runSpectrum(rx::Lifecycle& lifecycle, MockStreamer& stream, RealTimeFFT& fft)
{
    std::atomic_uint frames = 0;
    rx::Statistics stats;
    CHECK(lifecycle.start(State::SpectrumReceiving, [&](std::stop_token stop) {
        stream.start();
        std::array<Sc16, fft_size> buffer;
        rx::acquireSpectrum(stop, buffer, [&](auto out) { return stream.spectrum(out); },
            [&](auto block) {
                CHECK(std::ranges::equal(block, testTone()));
                fft.processBlock(block.data(), block.size());
                const auto mag = fft.getLatestMagnitudes();
                CHECK(std::ranges::max_element(mag) - mag.begin() == fft_size / 2 + 2);
                ++frames;
            }, stats);
    }, [&] { stream.quiesce(); }));

    waitFor([&] { return frames.load() >= 2 || lifecycle.state() == State::Idle; });
    lifecycle.stopAndJoin();
    CHECK(lifecycle.state() == State::Idle && lifecycle.error().empty());
    CHECK(frames >= 2 && stats.fft_blocks == frames && stats.samples >= fft_size * frames);
}

void runWiFi(rx::Lifecycle& lifecycle, MockStreamer& stream, WiFiDemodulator& decoder, uint64_t& segment)
{
    std::atomic_bool entered = false;
    wifi::ContinuousRxSnapshot diagnostics;
    CHECK(lifecycle.start(State::WiFiReceiving, [&](std::stop_token stop) {
        stream.start();
        const wifi::WifiRxMonitor::Clock::time_point now{};
        wifi::WifiRxMonitor monitor(decoder, segment, {}, now);
        std::array<Sc16, fft_size> iq;
        auto read = stream.spectrum(iq);
        CHECK(read.count > 0);
        read.settings = {2437e6, 20e6, 30};
        read.first_sample = 0;
        CHECK(monitor.ingest(read, iq, now + 500ms));
        diagnostics = monitor.snapshot();
        entered.store(true);
        waitFor([&] { return stop.stop_requested(); });
    }, [&] {
        decoder.discardPendingIq();
        stream.quiesce();
    }));

    waitFor([&] { return entered.load(); });
    CHECK(!lifecycle.start(State::SpectrumReceiving, [](std::stop_token) {}, [] {}));
    lifecycle.stopAndJoin();
    CHECK(lifecycle.error().empty() && lifecycle.state() == State::Idle);
    CHECK(diagnostics.latest->segment == segment && diagnostics.intervals.complete == 1);
    CHECK(diagnostics.reception.received == 5 && diagnostics.reception.partial_blocks == 1);
    CHECK(diagnostics.reception.overruns == 0 && diagnostics.reception.sequence_errors == 0);
}

void runScan(rx::Lifecycle& lifecycle, MockStreamer& stream, ScanRadio::Outcome outcome)
{
    const auto channel = *wifi::wifiChannel(wifi::Band::GHz5, 36);
    wifi::WifiScanner scanner;
    WiFiDemodulator decoder;
    uint64_t segment = 0;
    std::atomic_bool entered = false;
    ScanRadio radio(stream, outcome, entered);
    CHECK(scanner.begin(channel.band, 1));
    CHECK(lifecycle.start(State::WiFiScanning, [&](std::stop_token stop) {
        scanner.run(radio, decoder, std::span(&channel, 1), segment, stop);
    }, [&] { stream.quiesce(); },
        [&](bool stopped, const std::string& issue) { scanner.finish(stopped, issue); }));

    using Outcome = ScanRadio::Outcome;
    if (outcome == Outcome::Interrupted)
    {
        waitFor([&] { return entered.load(); });
        CHECK(!lifecycle.start(State::SpectrumReceiving, [](std::stop_token) {}, [] {}));
        lifecycle.requestStop(State::WiFiScanning);
    }
    waitFor([&] { return lifecycle.state() == State::Idle; });
    // Leave the completed worker joinable, as in the UI after a scan. The
    // subsequent spectrum start must join it before launching another worker.
    const auto progress = scanner.snapshot().progress;
    CHECK(lifecycle.error().empty() && !progress.active);
    CHECK(progress.completed_channels == (outcome == Outcome::Complete ? 1 : 0));
    CHECK(progress.phase == (outcome == Outcome::Interrupted ? wifi::ScanPhase::Stopped : wifi::ScanPhase::Completed));
    if (outcome == Outcome::Overflow)
        CHECK(progress.reception.overruns == 1 && progress.failed_channels == 1);
    if (outcome == Outcome::Timeout)
        CHECK(progress.reception.timeouts > 0 && progress.failed_channels == 1);
}

void testSwitches()
{
    {
        MockStreamer stream;
        RealTimeFFT fft(fft_size);
        rx::Lifecycle lifecycle;
        WiFiDemodulator decoder;
        uint64_t segment = 0;
        decoder.enable(true, 20e6);
        runSpectrum(lifecycle, stream, fft);  // Startup -> Spectrum
        runWiFi(lifecycle, stream, decoder, segment);
        runSpectrum(lifecycle, stream, fft);  // Wi-Fi -> Stop -> Spectrum
        runWiFi(lifecycle, stream, decoder, segment);
        CHECK(segment == 2 && stream.starts == 4 && stream.stops == 4 &&
              stream.discarded == 24 && stream.deferred_errors == 4);
    }
    {
        MockStreamer stream;
        RealTimeFFT fft(fft_size);
        rx::Lifecycle lifecycle;
        WiFiDemodulator decoder;
        uint64_t segment = 0;
        runWiFi(lifecycle, stream, decoder, segment); // Startup -> Wi-Fi
        runSpectrum(lifecycle, stream, fft);
    }
    MockStreamer stream;
    RealTimeFFT fft(fft_size);
    rx::Lifecycle lifecycle;
    runSpectrum(lifecycle, stream, fft);
    for (const auto outcome : {ScanRadio::Outcome::Complete, ScanRadio::Outcome::Interrupted,
                              ScanRadio::Outcome::Overflow, ScanRadio::Outcome::Timeout})
    {
        runScan(lifecycle, stream, outcome);
        runSpectrum(lifecycle, stream, fft);
    }
    CHECK(stream.starts == 9 && stream.stops == 9 && stream.deferred_errors == 9);
}

void testSpectrum()
{
    const auto tone = testTone();
    const Read script[]{
        {4, Error::None, false, false, false, {}},
        {0, Error::Overflow, false, false, false, "Overflow"},
        {4, Error::None, false, false, false, {}},
        {4, Error::None, true, false, false, "Out of sequence"},
        {4, Error::None, false, true, false, {}},
        {5, Error::None, false, false, false, {}},
        timeout(),
        {4, Error::Timeout, false, false, false, "Short timeout"},
        {7, Error::None, false, false, false, {}}
    };
    std::stop_source stop;
    size_t which = 0, first = 0;
    std::array<Sc16, fft_size> buffer;
    rx::Statistics stats;
    rx::acquireSpectrum(stop.get_token(), buffer, [&](auto out) {
        CHECK(which < std::size(script));
        const auto read = script[which++];
        if (which <= 5)
            std::ranges::fill(out, Sc16{30000, 30000});
        else
        {
            std::copy_n(tone.begin() + first, read.count, out.begin());
            first += read.count;
        }
        return read;
    }, [&](auto block) {
        CHECK(std::ranges::equal(block, tone));
        stop.request_stop();
    }, stats);
    CHECK(which == std::size(script) && stats.fft_blocks == 1);
    CHECK(stats.timeouts == 2 && stats.overflows == 1 && stats.sequence_errors == 1);
}

void testContinuity()
{
    rx::Integrity iq;
    rx::Continuity timeline;
    constexpr size_t request = 64;
    const auto accept = [&](size_t count, std::optional<int64_t> tick) {
        Read read{};
        read.count = count;
        read.first_sample = tick;
        return timeline.observe(read, request, iq);
    };
    CHECK(!accept(64, 800));
    CHECK(!accept(16, 864));
    CHECK(!timeline.observe(timeout(), request, iq));
    CHECK(!accept(64, 880));
    CHECK(iq.received == 144 && iq.expected == 144 && iq.partial_blocks == 1 && iq.timeouts == 1);

    Read overflow{};
    overflow.error = Error::Overflow;
    CHECK(timeline.observe(overflow, request, iq));
    CHECK(accept(8, 960));
    CHECK(iq.overruns == 1 && iq.sequence_errors == 0 && iq.lost_samples == 16 && iq.expected == 168);
    CHECK(iq.discontinuities == 1 && iq.unknown_loss_events == 0);

    overflow.out_of_sequence = true;
    CHECK(timeline.observe(overflow, request, iq));
    CHECK(accept(16, std::nullopt));
    CHECK(!accept(64, 1100));
    CHECK(iq.overruns == 1 && iq.sequence_errors == 1 && iq.discontinuities == 2);
    CHECK(iq.unknown_loss_events == 1 && iq.untimestamped_samples == 16 && iq.lost_samples == 16);
    CHECK(accept(16, 1200));
    CHECK(accept(16, 1190));
    CHECK(iq.lost_samples == 52 && iq.unknown_loss_events == 2 && iq.discontinuities == 4);
    CHECK(!accept(16, 1216) && iq.lost_samples == 52);

    CHECK(timeline.observe(overflow, request, iq));
    timeline.finish(iq);
    CHECK(iq.unknown_loss_events == 3 && iq.expected == iq.received + iq.lost_samples);
    rx::Continuity new_stream;
    rx::Integrity anchored;
    overflow.first_sample = 300;
    CHECK(new_stream.observe(overflow, request, anchored));
    Read resumed{};
    resumed.count = request;
    resumed.first_sample = 400;
    CHECK(new_stream.observe(resumed, request, anchored));
    CHECK(anchored.lost_samples == 100 && anchored.discontinuities == 1 && anchored.unknown_loss_events == 0);
}

void testRecovery()
{
    rx::Lifecycle lifecycle;
    std::atomic_bool stopping = false, resume = false;
    CHECK(lifecycle.start(State::WiFiScanning, [](std::stop_token stop) {
        waitFor([&] { return stop.stop_requested(); });
    }, [&] {
        stopping.store(true);
        waitFor([&] { return resume.load(); });
    }));
    lifecycle.requestStop(State::WiFiScanning);
    waitFor([&] { return stopping.load(); });
    CHECK(lifecycle.state() == State::Stopping);
    CHECK(!lifecycle.start(State::SpectrumReceiving, [](std::stop_token) {}, [] {}));
    resume.store(true);
    lifecycle.stopAndJoin();
    CHECK(lifecycle.state() == State::Idle && lifecycle.error().empty());

    // A throwing start or read still runs STOP and drains.
    unsigned cleanups = 0;
    CHECK(lifecycle.start(State::WiFiReceiving, [](std::stop_token) {
        throw std::runtime_error("UHD start failed");
    }, [&] { ++cleanups; }));
    lifecycle.stopAndJoin();
    CHECK(lifecycle.state() == State::Idle && cleanups == 1 && lifecycle.error() == "UHD start failed");

    auto stuck = [&] {
        ++cleanups;
        rx::drain([] { return Read{}; }, 0ms);
    };
    CHECK(lifecycle.start(State::WiFiScanning, [](std::stop_token) {}, stuck));
    lifecycle.stopAndJoin();
    CHECK(lifecycle.state() == State::Faulted && cleanups == 2);
    bool started = false;
    CHECK(lifecycle.start(State::SpectrumReceiving, [&](std::stop_token) { started = true; }, stuck));
    lifecycle.stopAndJoin();
    CHECK(lifecycle.state() == State::Faulted && cleanups == 3 && !started);
    CHECK(lifecycle.start(State::SpectrumReceiving, [&](std::stop_token) {
        CHECK(cleanups == 4);
        started = true;
    }, [&] { ++cleanups; }));
    lifecycle.stopAndJoin();
    CHECK(lifecycle.state() == State::Idle && cleanups == 5 && started);

    for (int i = 0; i < 20; ++i)
    {
        CHECK(lifecycle.start(State::SpectrumReceiving, [](std::stop_token stop) {
            waitFor([&] { return stop.stop_requested(); });
        }, [] {}));
        lifecycle.stopAndJoin();
        CHECK(lifecycle.state() == State::Idle && lifecycle.error().empty());
    }

    const rx::ReceiveProgress::Clock::time_point start{};
    rx::ReceiveProgress startup("Spectrum", 42, start);
    for (unsigned i = 0; i < 20; ++i)
        startup.observe(timeout(), start + i * 1ms);
    std::string issue;
    try { startup.observe(timeout(), start + 750ms); }
    catch (const rx::NoProgress& e) { issue = e.what(); }
    CHECK(issue.find("gen 42 received no IQ") != std::string::npos);

    rx::ReceiveProgress active("Spectrum", 43, start);
    Read good{};
    good.count = 128;
    active.observe(good, start + 100ms);
    active.observe(timeout(), start + 599ms);
    issue.clear();
    try { active.observe(timeout(), start + 600ms); }
    catch (const rx::NoProgress& e) { issue = e.what(); }
    CHECK(issue.find("stopped delivering IQ") != std::string::npos &&
          issue.find("accepted samples 128") != std::string::npos);
}
}

int main(int argc, char** argv)
{
    try
    {
        CHECK(argc == 2);
        const std::string_view suite = argv[1];
        if (suite == "switches") testSwitches();
        else if (suite == "spectrum") testSpectrum();
        else if (suite == "recovery") testRecovery();
        else if (suite == "continuity") testContinuity();
        else CHECK(false);
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
