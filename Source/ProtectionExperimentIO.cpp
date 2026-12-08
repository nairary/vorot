#include "ProtectionTest.h"

#define PICOJSON_USE_INT64
#include "ext/picojson/picojson.h"

#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <numeric>
#include <stdexcept>
#include <type_traits>

namespace protection {
namespace {

using Json = picojson::value;
using Object = picojson::object;
using Array = picojson::array;

constexpr int64_t schema_version = 1;
constexpr size_t max_json_bytes = 16 * 1024 * 1024;

// Each record lists its persisted fields once for both the reader and writer.
#define FIELD(member) field(#member, x.member);
#define FIELDS(Type, ...) \
    template<class T, class Field> void fields(const Type*, T& x, Field field) { __VA_ARGS__ }

FIELDS(wifi::Channel, FIELD(band) FIELD(number) FIELD(frequency_mhz))
FIELDS(rx::QualitySettings, FIELD(near_full_scale) FIELD(warning_percent))
FIELDS(Plan, FIELD(mode) FIELD(channels) FIELD(duration_ms) FIELD(gain_db) FIELD(quality) FIELD(iq_scale))
FIELDS(wifi::RxPath, FIELD(channel) FIELD(antenna) FIELD(subdevice) FIELD(frontend)
       FIELD(motherboard_serial) FIELD(daughterboard_serial))
FIELDS(rx::Settings, FIELD(frequency_hz) FIELD(rate_hz) FIELD(rx_gain_db))
FIELDS(rx::Integrity, FIELD(received) FIELD(expected) FIELD(lost_samples) FIELD(unknown_loss_events)
       FIELD(untimestamped_samples) FIELD(overruns) FIELD(sequence_errors) FIELD(timeouts)
       FIELD(queue_overflows) FIELD(queue_drops) FIELD(discontinuities) FIELD(blocks)
       FIELD(partial_blocks) FIELD(settings_changes))
FIELDS(rx::SignalQuality, FIELD(samples) FIELD(mean_power) FIELD(peak_i) FIELD(peak_q) FIELD(peak_complex)
       FIELD(rms_i) FIELD(rms_q) FIELD(dc_i) FIELD(dc_q) FIELD(near_full_scale) FIELD(saturated)
       FIELD(threshold) FIELD(warning_percent))
FIELDS(wifi::NoiseEstimate, FIELD(linear_power) FIELD(quiet_windows))
FIELDS(rx::Validity, FIELD(bits))
FIELDS(wifi::MeasurementInterval, FIELD(segment) FIELD(settings) FIELD(duration_s) FIELD(reception) FIELD(signal)
       FIELD(noise) FIELD(peak_window_power) FIELD(validity))
FIELDS(wifi::Distribution, FIELD(count) FIELD(sum) FIELD(minimum) FIELD(maximum))
FIELDS(wifi::PhyStatistics, FIELD(lstf_candidates) FIELD(lltf_confirmed) FIELD(valid_lsig)
       FIELD(legacy_ppdus) FIELD(ht_ppdus) FIELD(unsupported_ht) FIELD(legacy_mpdus) FIELD(ht_mpdus)
       FIELD(data_attempts) FIELD(psdus) FIELD(fcs_passed) FIELD(fcs_failed) FIELD(interrupted_ppdus)
       FIELD(cfo) FIELD(snr) FIELD(cfo_bins) FIELD(outcomes))
FIELDS(Power, FIELD(windows) FIELD(p10) FIELD(p50) FIELD(p90) FIELD(mean) FIELD(maximum))
FIELDS(TimeBin, FIELD(end_s) FIELD(received) FIELD(power) FIELD(phy))
FIELDS(Dwell, FIELD(channel) FIELD(start) FIELD(path) FIELD(requested_samples) FIELD(rx) FIELD(power)
       FIELD(activity) FIELD(phy) FIELD(unique_ta) FIELD(unique_ra) FIELD(inventory_limited)
       FIELD(issue) FIELD(series))
FIELDS(Capture, FIELD(plan) FIELD(software) FIELD(start) FIELD(end) FIELD(outcome) FIELD(issue) FIELD(attempts))
FIELDS(Observations, FIELD(appeared) FIELD(associated) FIELD(communicated) FIELD(notes))
FIELDS(Experiment, FIELD(name) FIELD(ssid) FIELD(bssid) FIELD(antenna) FIELD(placement)
       FIELD(baseline_observations) FIELD(active_observations) FIELD(threshold_step) FIELD(baseline) FIELD(active))
#undef FIELDS
#undef FIELD

template<class T> Json encode(const T& value)
{
    if constexpr (std::is_same_v<T, bool> || std::is_floating_point_v<T> || std::is_same_v<T, std::string>)
        return Json(value);
    else if constexpr (std::is_integral_v<T> || std::is_enum_v<T>)
        return Json(static_cast<int64_t>(value));
    else if constexpr (std::is_same_v<T, rx::ObservationTime>)
        return encode(std::chrono::duration_cast<std::chrono::milliseconds>(value.time_since_epoch()).count());
    else if constexpr (requires { *value; static_cast<bool>(value); })
        return value ? encode(*value) : Json{};
    else if constexpr (requires { value.begin(); value.end(); })
    {
        Array result;
        result.reserve(value.size());
        for (const auto& item : value) result.push_back(encode(item));
        return Json(std::move(result));
    }
    else
    {
        Object result;
        fields(&value, value, [&](const char* key, const auto& item) { result.emplace(key, encode(item)); });
        return Json(std::move(result));
    }
}

template<class T> const T& as(const Json& json)
{
    if (!json.is<T>())
        throw std::runtime_error("Unexpected experiment JSON value type");
    return json.get<T>();
}

template<class T> void decode(const Json& json, T& value)
{
    if constexpr (std::is_same_v<T, bool> || std::is_same_v<T, std::string>)
        value = as<T>(json);
    else if constexpr (std::is_floating_point_v<T>)
    {
        value = as<double>(json);
        if (!std::isfinite(value))
            throw std::runtime_error("Non-finite experiment measurement");
    }
    else if constexpr (std::is_integral_v<T>)
    {
        const auto number = as<int64_t>(json);
        if (!std::in_range<T>(number))
            throw std::runtime_error("Experiment integer out of range");
        value = static_cast<T>(number);
    }
    else if constexpr (std::is_enum_v<T>)
    {
        std::underlying_type_t<T> number{};
        decode(json, number);
        value = static_cast<T>(number);
    }
    else if constexpr (std::is_same_v<T, rx::ObservationTime>)
    {
        const auto millis = as<int64_t>(json);
        using Duration = rx::ObservationTime::duration;
        if (millis < std::chrono::duration_cast<std::chrono::milliseconds>((Duration::min)()).count() ||
            millis > std::chrono::duration_cast<std::chrono::milliseconds>((Duration::max)()).count())
            throw std::runtime_error("Experiment timestamp out of range");
        value = rx::ObservationTime(std::chrono::duration_cast<Duration>(std::chrono::milliseconds(millis)));
    }
    else if constexpr (std::is_same_v<T, std::optional<double>> || std::is_same_v<T, std::shared_ptr<const Capture>>)
    {
        if (json.is<picojson::null>())
        {
            value.reset();
            return;
        }
        if constexpr (std::is_same_v<T, std::optional<double>>)
        {
            double number{};
            decode(json, number);
            value = number;
        }
        else
        {
            auto capture = std::make_shared<Capture>();
            decode(json, *capture);
            value = std::move(capture);
        }
    }
    else if constexpr (requires { value.begin(); value.end(); })
    {
        const auto& array = as<Array>(json);
        if constexpr (requires { value.resize(array.size()); })
            value.resize(array.size());
        else if (array.size() != value.size())
            throw std::runtime_error("Incorrect array size in experiment");
        for (size_t i = 0; i < array.size(); ++i) decode(array[i], value[i]);
    }
    else
    {
        const auto& object = as<Object>(json);
        fields(&value, value, [&](const char* key, auto& item) {
            const auto found = object.find(key);
            if (found == object.end())
                throw std::runtime_error(std::string("Missing experiment field ") + key);
            decode(found->second, item);
        });
    }
}

void validateExperiment(const Experiment& experiment)
{
    if (experiment.threshold_step < min_threshold_step || experiment.threshold_step > max_threshold_step)
        throw std::runtime_error("Invalid experiment activity threshold");
    for (const auto* capture : {experiment.baseline.get(), experiment.active.get()})
    {
        if (!capture) continue;
        validate(capture->plan);
        if (capture->outcome < Outcome::Completed || capture->outcome > Outcome::Failed ||
            capture->attempts.size() > capture->plan.channels.size() + 2)
            throw std::runtime_error("Invalid experiment capture");
        for (const auto& dwell : capture->attempts)
        {
            if (std::ranges::find(capture->plan.channels, dwell.channel) == capture->plan.channels.end() ||
                dwell.requested_samples > 601'000'000 || dwell.series.size() > 61 ||
                dwell.rx.reception.received > dwell.requested_samples ||
                dwell.power.windows > dwell.rx.reception.received / wifi::NoisePowerWindows::window_samples ||
                std::accumulate(dwell.activity.begin(), dwell.activity.end(), uint64_t{0}) != dwell.power.windows)
                throw std::runtime_error("Invalid experiment dwell");
        }
    }
    for (const auto* observation : {&experiment.baseline_observations, &experiment.active_observations})
        for (const auto state : {observation->appeared, observation->associated, observation->communicated})
            if (state < Observation::Unknown || state > Observation::Yes)
                throw std::runtime_error("Invalid external observation");
}

void csv(std::ostream& out, std::string_view value)
{
    out << '"';
    for (const char ch : value)
    {
        if (ch == '"') out << '"';
        out << ch;
    }
    out << '"';
}

void csv(std::ostream& out, std::optional<double> value)
{
    if (value) out << *value;
}

void csvFormat(std::ostream& out)
{
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
}

std::filesystem::path newDirectory(const std::filesystem::path& root, std::string prefix)
{
    std::filesystem::create_directories(root);
    auto stamp = wifi::formatObservationTime(std::chrono::system_clock::now());
    std::ranges::replace(stamp, ':', '-');
    std::ranges::replace(stamp, ' ', 'T');
    const auto stem = std::move(prefix) + stamp;
    for (unsigned n = 0; n < 10000; ++n)
    {
        auto dir = root / (n ? stem + "-" + std::to_string(n) : stem);
        if (std::filesystem::create_directory(dir)) return dir;
    }
    throw std::runtime_error("Could not create a unique experiment directory");
}

template<class Write> void writeFile(const std::filesystem::path& path, Write write)
{
    std::ofstream file(path, std::ios::binary);
    file.exceptions(std::ios::badbit | std::ios::failbit);
    write(file);
    file.close();
}

void exportTables(const std::filesystem::path& dir, const Experiment& experiment)
{
    writeFile(dir / "comparison.csv", [&](auto& out) { writeComparisonCsv(out, experiment); });
    writeFile(dir / "measurements.csv", [&](auto& out) { writeMeasurementsCsv(out, experiment); });
}

}

void writeComparisonCsv(std::ostream& out, const Experiment& experiment)
{
    csvFormat(out);
    out << "band,channel,metric,unit,baseline,active,difference,relative_difference_percent,threshold_dbfs_like,"
           "difference_unit,compatibility,baseline_flags,active_flags,baseline_attempts,active_attempts\n";
    const auto* base = experiment.baseline.get();
    const auto* active = experiment.active.get();
    const auto plan_issue = base && active ? incompatibility(*base, *active) : "Both conditions are required";
    for (const auto& channel : plannedChannels(experiment))
    {
        const auto* b = base ? primaryDwell(*base, channel) : nullptr;
        const auto* a = active ? primaryDwell(*active, channel) : nullptr;
        const auto issue = !plan_issue.empty() ? plan_issue :
            b && a ? incompatibility(*b, *a) : "Channel missing in one condition";
        for (size_t i = 0; i < std::size(metrics); ++i)
        {
            const auto row = compare(b, a, static_cast<Metric>(i), experiment.threshold_step, issue.empty());
            out << wifi::bandName(channel.band) << ',' << channel.number << ',';
            csv(out, metrics[i].name); out << ',';
            csv(out, metrics[i].unit); out << ',';
            csv(out, row.baseline); out << ',';
            csv(out, row.active); out << ',';
            csv(out, row.difference); out << ',';
            csv(out, row.relative_percent); out << ',' << experiment.threshold_step / 2.0 << ',';
            csv(out, differenceUnit(metrics[i].unit)); out << ',';
            csv(out, issue); out << ',';
            csv(out, b ? flags(b->rx.validity) : ""); out << ',';
            csv(out, a ? flags(a->rx.validity) : ""); out << ','
                << (base ? attemptCount(*base, channel) : 0) << ','
                << (active ? attemptCount(*active, channel) : 0) << '\n';
        }
    }
}

void writeMeasurementsCsv(std::ostream& out, const Experiment& experiment)
{
    csvFormat(out);
    out << "condition,attempt,band,channel,primary,timed_start_utc,frequency_hz,rate_hz,rx_channel,rx_antenna,"
           "rx_subdevice,requested_samples,validity,issue,inventory_limited,threshold_dbfs_like";
    for (const auto& metric : metrics)
    {
        out << ',';
        csv(out, std::string(metric.name) + " (" + metric.unit + ")");
    }
    out << '\n';
    for (const auto condition : {Condition::Baseline, Condition::Active})
    {
        const auto* capture = condition == Condition::Baseline ? experiment.baseline.get() : experiment.active.get();
        if (!capture) continue;
        size_t attempt = 0;
        for (const auto& dwell : capture->attempts)
        {
            out << (condition == Condition::Baseline ? "Baseline" : "Protection Active") << ',' << ++attempt
                << ',' << wifi::bandName(dwell.channel.band) << ',' << dwell.channel.number << ','
                << (&dwell == primaryDwell(*capture, dwell.channel)) << ',';
            if (dwell.start != rx::ObservationTime{}) csv(out, wifi::formatObservationTime(dwell.start));
            out << ',';
            if (dwell.rx.settings.rate_hz > 0)
                out << dwell.rx.settings.frequency_hz << ',' << dwell.rx.settings.rate_hz << ',' << dwell.path.channel;
            else out << ",,";
            out << ','; csv(out, dwell.path.antenna);
            out << ','; csv(out, dwell.path.subdevice);
            out << ',' << dwell.requested_samples << ',';
            csv(out, flags(dwell.rx.validity)); out << ',';
            csv(out, dwell.issue);
            out << ',' << dwell.inventory_limited << ',' << experiment.threshold_step / 2.0;
            for (size_t i = 0; i < std::size(metrics); ++i)
            {
                out << ',';
                csv(out, value(&dwell, static_cast<Metric>(i), experiment.threshold_step));
            }
            out << '\n';
        }
    }
}

std::filesystem::path saveExperiment(const std::filesystem::path& root, const Experiment& experiment)
{
    validateExperiment(experiment);
    const auto dir = newDirectory(root, "experiment-");
    exportTables(dir, experiment);
    const auto file = dir / "experiment.json";
    const auto temp = dir / "experiment.json.tmp";
    writeFile(temp, [&](auto& out) {
        Json(Object{{"schema_version", Json(schema_version)}, {"experiment", encode(experiment)}}).serialize(std::ostream_iterator<char>(out), true);
        out << '\n';
    });
    std::filesystem::rename(temp, file);
    return file;
}

Experiment loadExperiment(const std::filesystem::path& path)
{
    const auto file = std::filesystem::is_directory(path) ? path / "experiment.json" : path;
    std::ifstream input(file, std::ios::binary);
    if (!input)
        throw std::runtime_error("Could not open experiment JSON");
    const auto size = std::filesystem::file_size(file);
    if (size > max_json_bytes)
        throw std::runtime_error("Experiment JSON is too large");
    std::string source(static_cast<size_t>(size), '\0');
    if (!input.read(source.data(), source.size()) || input.peek() != std::char_traits<char>::eof())
        throw std::runtime_error("Could not read complete experiment JSON");
    Json json;
    std::string error;
    const auto end = picojson::parse(json, source.cbegin(), source.cend(), &error);
    if (!error.empty() || !std::all_of(end, source.cend(), [](char ch) {
            return ch == ' ' || ch == '\r' || ch == '\n' || ch == '\t';
        }))
        throw std::runtime_error("Invalid experiment JSON");
    const auto& object = as<Object>(json);
    if (as<int64_t>(object.at("schema_version")) != schema_version)
        throw std::runtime_error("Unsupported experiment JSON schema");
    Experiment result;
    decode(object.at("experiment"), result);
    validateExperiment(result);
    return result;
}

std::filesystem::path exportCsv(const std::filesystem::path& root, const Experiment& experiment)
{
    const auto dir = newDirectory(root, "csv-");
    exportTables(dir, experiment);
    return dir;
}

}
