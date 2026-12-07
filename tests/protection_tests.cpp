#include "ProtectionTest.h"

#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace {
using namespace protection;

void check(bool ok, const char* expression, int line)
{
    if (!ok) throw std::runtime_error("line " + std::to_string(line) + " failed: " + expression);
}
#define CHECK(...) check(static_cast<bool>((__VA_ARGS__)), #__VA_ARGS__, __LINE__)

void near(double a, double b)
{
    CHECK(std::abs(a - b) < 1e-12);
}

void testPower()
{
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    const double values[] = {1, 0, 0.25, nan, 0.5, 2};
    ActivityBins bins{};
    const auto power = summarizePower(values, &bins);
    CHECK(power.windows == 5);
    near(power.p10.value(), 0.1);
    near(power.p50.value(), 0.5);
    near(power.p90.value(), 1.6);
    near(power.maximum.value(), 2);
    near(power.mean.value(), 0.75);
    CHECK(windowsAbove(bins, 0) == 1);    // Strictly above 0 dBFS-like.
    CHECK(windowsAbove(bins, -120) == 4);
    CHECK(windowsAbove(bins, 7) == 0);
    CHECK(thresholdStep(-20.26) == -41);
    CHECK(thresholdStep(-1000) == min_threshold_step);

    rx::SignalAccumulator signal;
    wifi::NoisePowerWindows windows(8192 + 256);
    const std::vector<wifi::Sc16> all(8192, wifi::Sc16{16384, 0});
    windows.add(0, std::span(all).first(974), &signal);
    windows.add(974, std::span(all).subspan(974), &signal);
    const std::array clipped{wifi::Sc16{32767, -32768}};
    windows.add(8193, clipped, &signal, true); // Gap and no complete tail window.
    const auto normalized = summarizePower(windows.linearWindowPowers());
    CHECK(normalized.windows == 32 && signal.snapshot().samples == 8193);
    CHECK(signal.snapshot().saturated == 1 && signal.snapshot().clippingWarning());
    near(normalized.p50.value(), 0.25);
    near(wifi::powerDbfs(normalized.p50.value()).value(), 10 * std::log10(0.25));
    const wifi::SampleInterval occupied[] = {{100, 300}};
    CHECK(!windows.estimate(occupied).linear_power); // Masking keeps fewer than 32 quiet windows.
    near(windows.estimate({}).linear_power.value(), 0.25);
    CHECK(!summarizePower(std::span(values).subspan(3, 1)).p10);

    // At 20 MS/s a 30 s burst would occupy 2.4 GB in sc16. Only results
    // with fixed-size activity buckets are kept after summarization.
    auto summary = summarizePower(std::vector<double>(600'000'000 / 256, 0.0025), &bins);
    CHECK(summary.windows == 600'000'000 / 256);
    CHECK(windowsAbove(bins, -120) == summary.windows);
    near(summary.p90.value(), 0.0025);
}

std::shared_ptr<const Capture> makeCapture(bool baseline, wifi::Channel channel)
{
    auto capture = std::make_shared<Capture>();
    capture->plan = {Mode::FixedChannel, {channel}, 5000, 24, {0.95, 0.1}};
    const auto time = rx::ObservationTime{} + std::chrono::milliseconds(1'799'000'000'123);
    capture->start = time;
    capture->end = time + std::chrono::seconds(5);
    capture->outcome = Outcome::Completed;
    Dwell dwell;
    dwell.channel = channel;
    dwell.start = time + std::chrono::milliseconds(50);
    dwell.path = {0, "RX2", "A:0", "UBX-160", "board", "daughterboard"};
    dwell.requested_samples = 100'000'000;
    dwell.rx.settings = {channel.frequencyHz(), 20e6, 24};
    dwell.rx.duration_s = 5;
    dwell.rx.reception = {.received = 80'000'000, .expected = 100'000'000, .lost_samples = 20'000'000,
        .unknown_loss_events = 1, .overruns = 1, .timeouts = 3, .queue_drops = 200};
    dwell.rx.signal.samples = dwell.rx.reception.received;
    dwell.rx.signal.saturated = baseline ? 0 : 100;
    dwell.rx.signal.mean_power = baseline ? 0.001 : 0.01;
    if (baseline) dwell.rx.noise.linear_power = 0.0001;
    dwell.rx.validity = rx::validity(false, dwell.rx.reception, dwell.rx.signal, baseline, false);
    const double powers[] = {dwell.rx.signal.mean_power, dwell.rx.signal.mean_power * 2, 0.001};
    dwell.power = summarizePower(powers, &dwell.activity);
    dwell.phy.lltf_confirmed = baseline ? 40 : 10;
    dwell.phy.legacy_mpdus = baseline ? 20 : 0;
    dwell.phy.fcs_passed = baseline ? 20 : 0;
    dwell.phy.snr.count = baseline ? 20 : 0;
    dwell.phy.snr.sum = baseline ? 95 : 0;
    dwell.unique_ta = baseline ? 2 : 0;
    dwell.series.push_back({0.5, 512, dwell.power, dwell.phy});
    capture->attempts.push_back(std::move(dwell));
    return capture;
}

void testComparison()
{
    const auto ch = *wifi::wifiChannel(wifi::Band::GHz5, 36);
    const auto base = makeCapture(true, ch);
    const auto active = makeCapture(false, ch);
    const auto* b = primaryDwell(*base, ch);
    const auto* a = primaryDwell(*active, ch);
    CHECK(b && a && incompatibility(*base, *active).empty() && incompatibility(*b, *a).empty());
    const auto result = compare(b, a, Metric::VerifiedRate, -120, true);
    CHECK(result.baseline == 5 && result.active == 0 && result.difference == -5 && result.relative_percent == -100);
    CHECK(!compare(a, b, Metric::VerifiedRate, -120, true).relative_percent);
    CHECK(!compare(b, a, Metric::Noise, -120, true).difference);
    CHECK(!value(a, Metric::Snr, -120) && !value(a, Metric::FcsPass, -120));
    CHECK(value(b, Metric::FcsPass, -120) == 100 && value(a, Metric::Saturated, -120) == 100);
    CHECK(value(a, Metric::ValidSeconds, -120) == 4 && value(a, Metric::UnknownLoss, -120) == 1);
    CHECK(value(a, Metric::Activity, -60).value() > value(b, Metric::Activity, -60).value());
    CHECK(flags(a->rx.validity).find("possible_clipping") != std::string::npos);
    CHECK(flags(a->rx.validity).find("partial") != std::string::npos);
    near(compare(b, a, Metric::MeanIQ, -120, true).difference.value(), 10);
    CHECK(!compare(b, a, Metric::MeanIQ, -120, false).difference);
    const auto saved = *a;
    auto changed = saved;
    changed.path.antenna = "TX/RX";
    CHECK(!incompatibility(*b, changed).empty());
    changed = saved;
    changed.rx.settings.rx_gain_db += 0.5;
    CHECK(!incompatibility(*b, changed).empty());
    changed.rx.settings.rate_hz += 1;
    CHECK(!incompatibility(*b, changed).empty());
    changed.rx.reception.received = 0;
    CHECK(!value(&changed, Metric::VerifiedRate, -120));
    Capture different = *active;
    different.plan.duration_ms = 10000;
    CHECK(!incompatibility(*base, different).empty());
    different = *active;
    different.plan.quality.near_full_scale = 0.92;
    CHECK(!incompatibility(*base, different).empty());
    different = *active;
    different.plan.mode = Mode::ChannelScan;
    different.plan.channels.push_back(*wifi::wifiChannel(wifi::Band::GHz5, 40));
    auto permuted = different;
    std::ranges::reverse(permuted.plan.channels);
    CHECK(!incompatibility(different, permuted).empty());
    auto retry = different.attempts.front();
    retry.rx.reception.received = 10;
    different.attempts.push_back(retry);
    CHECK(primaryDwell(different, ch) == &different.attempts.front() && attemptCount(different, ch) == 2);
}

void testStorage(const std::filesystem::path& directory)
{
    const auto ch = *wifi::wifiChannel(wifi::Band::GHz5, 36);
    Experiment experiment;
    experiment.name = "Window \"comparison\"";
    experiment.bssid = "00:11:22:33:44:55";
    experiment.ssid = "Wi-Fi";
    experiment.baseline = makeCapture(true, ch);
    experiment.active = makeCapture(false, ch);
    experiment.threshold_step = -60;
    experiment.active_observations = {Observation::No, Observation::Unknown, Observation::Yes, "alpha, beta\nsecond line"};
    const auto path = saveExperiment(directory, experiment);
    const auto loaded = loadExperiment(path.parent_path());
    CHECK(loaded.name == experiment.name && loaded.bssid == experiment.bssid &&
          loaded.active_observations.notes == experiment.active_observations.notes);
    CHECK(loaded.active_observations.appeared == Observation::No && loaded.active_observations.communicated == Observation::Yes);
    CHECK(loaded.baseline && loaded.active && loaded.baseline->plan == experiment.baseline->plan &&
          loaded.active->plan == experiment.active->plan);
    CHECK(loaded.baseline->software == software_version && loaded.threshold_step == experiment.threshold_step &&
          loaded.baseline->start == experiment.baseline->start && loaded.baseline->end == experiment.baseline->end);
    const auto* b = primaryDwell(*loaded.baseline, ch);
    const auto* a = primaryDwell(*loaded.active, ch);
    CHECK(b && a && b->activity == experiment.baseline->attempts.front().activity && b->phy.fcs_passed == 20 &&
          a->phy.fcs_passed == 0 && a->series.front().phy.snr.count == 0);
    CHECK(b->unique_ta == 2 && a->unique_ta == 0 && a->rx.validity.has(rx::Flag::PossibleClipping));
    CHECK(!a->rx.noise.linear_power && value(a, Metric::Activity, -60) == value(primaryDwell(*experiment.active, ch), Metric::Activity, -60));
    CHECK(std::filesystem::exists(path.parent_path() / "comparison.csv") && std::filesystem::exists(path.parent_path() / "measurements.csv"));
    const auto csv_path = exportCsv(directory, loaded);
    CHECK(std::filesystem::exists(csv_path / "comparison.csv") && std::filesystem::exists(csv_path / "measurements.csv"));
    std::ostringstream csv;
    writeComparisonCsv(csv, loaded);
    CHECK(csv.str().find("\"Verified MPDUs\",\"/s\",5,0,-5,-100,-30") != std::string::npos);
    CHECK(csv.str().find("\"Quiet-window Noise P10\",\"dBFS-like\",-40,,,") != std::string::npos);

    // A failed load leaves the two original recordings available to the caller.
    const auto bad = path.parent_path() / "truncated.json";
    std::ofstream(bad) << "{\"schema_version\":1,";
    bool rejected = false;
    try { static_cast<void>(loadExperiment(bad)); }
    catch (const std::exception&) { rejected = true; }
    CHECK(rejected && loaded.baseline->attempts.front().phy.verifiedMpdus() == 20);
}

}

int main(int argc, char** argv)
{
    try
    {
        CHECK(argc == 3);
        const std::string suite = argv[1];
        if (suite == "power") testPower();
        else if (suite == "comparison") testComparison();
        else if (suite == "storage") testStorage(argv[2]);
        else throw std::runtime_error("Unknown Protection Test suite");
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
