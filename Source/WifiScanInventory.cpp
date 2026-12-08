#include "WifiScanInventory.h"
#include "WifiDataDecoder.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>

namespace wifi {

PhyStatistics& PhyStatistics::operator+=(const PhyStatistics& rhs)
{
    lstf_candidates += rhs.lstf_candidates;
    lltf_confirmed += rhs.lltf_confirmed;
    valid_lsig += rhs.valid_lsig;
    legacy_ppdus += rhs.legacy_ppdus;
    ht_ppdus += rhs.ht_ppdus;
    unsupported_ht += rhs.unsupported_ht;
    legacy_mpdus += rhs.legacy_mpdus;
    ht_mpdus += rhs.ht_mpdus;
    data_attempts += rhs.data_attempts;
    psdus += rhs.psdus;
    fcs_passed += rhs.fcs_passed;
    fcs_failed += rhs.fcs_failed;
    interrupted_ppdus += rhs.interrupted_ppdus;
    cfo += rhs.cfo;
    snr += rhs.snr;
    for (size_t i = 0; i < cfo_bins.size(); ++i)
        cfo_bins[i] += rhs.cfo_bins[i];
    for (size_t i = 0; i < outcomes.size(); ++i)
        outcomes[i] += rhs.outcomes[i];
    return *this;
}

std::string_view bandName(Band band)
{
    return band == Band::GHz24 ? "2.4" : "5";
}

std::optional<Channel> wifiChannel(Band band, unsigned number)
{
    if (band == Band::GHz24)
    {
        if (number >= 1 && number <= 13)
            return Channel{band, number, 2407 + 5 * number};
    }
    else if (((number >= 32 && number <= 68) || (number >= 96 && number <= 144)) && number % 4 == 0)
        return Channel{band, number, 5000 + 5 * number};
    else if (number >= 149 && number <= 177 && number % 4 == 1)
        return Channel{band, number, 5000 + 5 * number};
    return {};
}

std::vector<Channel> defaultScanChannels(Band band)
{
    constexpr unsigned channels24[]{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13};
    constexpr unsigned channels5[]{36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116,
                                    120, 124, 128, 132, 136, 140, 144, 149, 153, 157, 161, 165};
    const auto numbers = band == Band::GHz24 ? std::span<const unsigned>(channels24)
                                            : std::span<const unsigned>(channels5);
    std::vector<Channel> channels;
    for (unsigned number : numbers)
        channels.push_back(*wifiChannel(band, number));
    return channels;
}

std::vector<Channel> readScanChannels(std::istream& settings, Band band)
{
    std::vector<Channel> result;
    bool configured = false;
    for (std::string line; std::getline(settings, line);)
    {
        if (const auto comment = line.find('#'); comment != std::string::npos)
            line.erase(comment);
        std::istringstream row(line);
        std::string label;
        if (!(row >> label))
            continue;
        if (label != "2.4" && label != "5")
            throw std::runtime_error("Expected a 2.4 or 5 band label in wifi_scan_channels.txt");
        if (label != bandName(band))
            continue;
        if (configured)
            throw std::runtime_error("Duplicate band in wifi_scan_channels.txt");
        configured = true;
        for (unsigned number; row >> number;)
        {
            const auto channel = wifiChannel(band, number);
            if (!channel || std::ranges::find(result, *channel) != result.end())
                throw std::runtime_error("Invalid or duplicate channel " + std::to_string(number));
            result.push_back(*channel);
        }
        if (!row.eof() || result.empty())
            throw std::runtime_error("Expected a list of channel numbers in wifi_scan_channels.txt");
    }
    if (settings.bad())
        throw std::runtime_error("Could not read wifi_scan_channels.txt");
    return configured ? result : defaultScanChannels(band);
}

std::vector<Channel> loadScanChannels(Band band)
{
    constexpr auto config = "wifi_scan_channels.txt";
    if (!std::filesystem::exists(config))
        return defaultScanChannels(band);
    std::ifstream input(config);
    if (!input)
        throw std::runtime_error("Cannot open wifi_scan_channels.txt");
    return readScanChannels(input, band);
}

bool isGroupAddress(const MacAddress& address)
{
    return (address.front() & 1u) != 0;
}

NoisePowerWindows::NoisePowerWindows(size_t dwell_samples)
    : powers_(dwell_samples / window_samples, std::numeric_limits<double>::quiet_NaN())
{
}

void NoisePowerWindows::reset()
{
    std::ranges::fill(powers_, std::numeric_limits<double>::quiet_NaN());
    next_sample_ = 0;
    window_start_ = 0;
    energy_ = 0;
    peak_power_.reset();
}

void NoisePowerWindows::add(uint64_t first, std::span<const Sc16> samples, rx::SignalAccumulator* signal,
                            bool discontinuity)
{
    const auto block_start = first;
    if (discontinuity || first != next_sample_)
    {
        // Drop the incomplete window on each side of an IQ gap.
        window_start_ = (first + window_samples - 1) / window_samples * window_samples;
        energy_ = 0;
    }
    next_sample_ = first + samples.size();

    while (first < next_sample_ && window_start_ / window_samples < powers_.size())
    {
        if (first < window_start_)
        {
            const auto begin = std::min(next_sample_, window_start_);
            if (signal)
                signal->add(samples.subspan(first - block_start, begin - first));
            first = begin;
            continue;
        }
        const auto end = std::min(next_sample_, window_start_ + window_samples);
        const auto slice = samples.subspan(first - block_start, end - first);
        if (signal)
            energy_ += signal->add(slice);
        else
        {
            uint64_t energy = 0;
            for (const auto iq : slice)
            {
                const int i = iq.real(), q = iq.imag();
                energy += static_cast<uint32_t>(i * i) + static_cast<uint32_t>(q * q);
            }
            energy_ += energy;
        }
        first = end;
        if (first == window_start_ + window_samples)
        {
            const double power = energy_ / (window_samples * sc16_scale * sc16_scale);
            powers_[window_start_ / window_samples] = power;
            peak_power_ = std::max(peak_power_.value_or(0), power);
            window_start_ = first;
            energy_ = 0;
        }
    }
    if (signal && first < next_sample_)
        signal->add(samples.subspan(first - block_start));
}

NoiseEstimate NoisePowerWindows::estimate(std::span<const SampleInterval> occupied) const
{
    const auto windows = std::min<uint64_t>(powers_.size(), next_sample_ / window_samples);
    std::vector<bool> excluded(windows, false);
    for (auto interval : occupied)
    {
        if (interval.end <= interval.first)
            continue;
        const auto begin = std::min<uint64_t>(excluded.size(), interval.first / window_samples);
        const auto end = std::min<uint64_t>(excluded.size(), (interval.end - 1) / window_samples + 1);
        std::fill(excluded.begin() + begin, excluded.begin() + end, true);
    }

    std::vector<double> quiet;
    quiet.reserve(windows);
    for (size_t i = 0; i < windows; ++i)
        if (!excluded[i] && std::isfinite(powers_[i]))
            quiet.push_back(powers_[i]);

    NoiseEstimate result;
    result.quiet_windows = quiet.size();
    if (quiet.size() < min_quiet_windows)
        return result;
    const double rank = 0.10 * (quiet.size() - 1);
    const auto lower = static_cast<size_t>(rank);
    const auto nth = quiet.begin() + lower;
    std::nth_element(quiet.begin(), nth, quiet.end());
    const double power = std::lerp(*nth, *std::min_element(nth + 1, quiet.end()), rank - lower);
    if (power > 0)
        result.linear_power = power;
    return result;
}

std::optional<double> NoiseEstimate::dbfs() const
{
    return powerDbfs(linear_power.value_or(0));
}

std::optional<double> powerDbfs(double power)
{
    if (!std::isfinite(power) || power <= 0)
        return {};
    // Reference power is 1 for normalized complex IQ.
    return 10 * std::log10(power);
}

std::optional<double> packetSnr(double total_power, double noise_power)
{
    if (!(noise_power > 0 && total_power > noise_power) ||
        !std::isfinite(noise_power) || !std::isfinite(total_power))
        return {};
    const double db = 10 * std::log10((total_power - noise_power) / noise_power);
    if (!std::isfinite(db))
        return {};
    return db;
}

void SnrStatistics::add(double db, const DwellContext& dwell, ObservationTime timestamp)
{
    ++measurements;
    if (!maximum || db > maximum->db)
        maximum = SnrPeak{db, dwell.rx.rx_gain_db, dwell.segment, timestamp};
}

std::string_view ScanMacEntry::role() const
{
    if (ta_count && ra_count)
        return "TA/RA";
    return ta_count ? "TA" : "RA";
}

uint64_t ScanInventory::add(DwellResult dwell)
{
    const auto& context = dwell.context;
    const auto& channel = context.channel;
    auto [it, inserted] = channels_.try_emplace({channel.band, channel.number});
    auto& channel_entry = it->second;
    if (!inserted && channel_entry.segment >= context.segment)
        return 0;

    channel_entry.channel = channel;
    channel_entry.segment = context.segment;
    if (context.rx.rate_hz > 0 && (channel_entry.rx.rate_hz == 0 || dwell.reception.received))
    {
        channel_entry.rx = context.rx;
        channel_entry.noise = dwell.noise;
    }
    channel_entry.reception += dwell.reception;
    channel_entry.issue = std::move(dwell.issue);
    channel_entry.latest = dwell.measurement;
    channel_entry.latest.segment = context.segment;
    channel_entry.latest.settings = context.rx;
    channel_entry.latest.reception = dwell.reception;
    channel_entry.latest.noise = dwell.noise;
    channel_entry.intervals.add(dwell.measurement.validity);
    channel_entry.diagnostics = std::move(dwell.decode.diagnostics);

    // A dwell may contain overlapping decode work and A-MPDUs. One physical
    // observation is keyed by segment, PPDU start, and subframe position.
    auto& mpdus = dwell.decode.mpdus;
    std::ranges::sort(mpdus, {}, [](const auto& mpdu) { return std::pair{mpdu.ppdu_start, mpdu.subframe}; });
    const auto duplicate = std::ranges::unique(mpdus, {}, [](const auto& mpdu) {
        return std::pair{mpdu.ppdu_start, mpdu.subframe};
    });
    mpdus.erase(duplicate.begin(), duplicate.end());

    const auto getEntry = [&](const MacAddress& address) -> ScanMacEntry* {
        const auto key = std::tuple{channel.band, channel.number, address};
        if (auto found = macs_.find(key); found != macs_.end())
            return &found->second;
        if (macs_.size() >= max_entries)
        {
            capacity_reached_ = true;
            return nullptr;
        }
        auto& entry = macs_[key];
        entry.channel = channel;
        entry.address = address;
        if (isGroupAddress(address))
            ++channel_entry.group_macs;
        else
            ++channel_entry.unicast_macs;
        return &entry;
    };

    const double noise = dwell.noise.linear_power.value_or(0);

    dwell.decode.phy.legacy_mpdus = 0;
    dwell.decode.phy.ht_mpdus = 0;
    for (size_t i = 0; i < mpdus.size();)
    {
        const auto& first = mpdus[i];
        const auto offset = std::chrono::duration<double>(first.ppdu_start / context.rx.rate_hz);
        const auto timestamp = context.acquisition_start +
            std::chrono::duration_cast<ObservationTime::duration>(offset);
        const bool legacy = first.phy == WifiPhyFormat::LegacyOfdm;
        const auto snr = packetSnr(first.lltf_power, noise);
        std::set<MacAddress> transmitters;
        do
        {
            const auto& mpdu = mpdus[i++];
            const auto update = [&](ScanMacEntry& entry) {
                ++entry.frames;
                entry.frequency_mhz = context.rx.frequency_hz / 1e6;
                if (entry.last_seen <= timestamp)
                {
                    entry.last_seen = timestamp;
                    entry.last_type = mpdu.type;
                    entry.last_subtype = mpdu.subtype;
                }
            };
            if (mpdu.ta)
            {
                if (auto* entry = getEntry(*mpdu.ta))
                {
                    ++entry->ta_count;
                    update(*entry);
                }
                if (!isGroupAddress(*mpdu.ta))
                    transmitters.insert(*mpdu.ta);
            }
            if (mpdu.ra)
            {
                if (auto* entry = getEntry(*mpdu.ra))
                {
                    ++entry->ra_count;
                    if (mpdu.ta != mpdu.ra)
                        update(*entry);
                }
            }
            if (mpdu.phy == WifiPhyFormat::LegacyOfdm)
                ++dwell.decode.phy.legacy_mpdus;
            else
                ++dwell.decode.phy.ht_mpdus;
        } while (i < mpdus.size() && mpdus[i].ppdu_start == first.ppdu_start);

        if (transmitters.size() == 1)
        {
            if (auto* entry = getEntry(*transmitters.begin()))
            {
                if (legacy)
                    ++entry->legacy_count;
                else
                    ++entry->ht_count;
                if (snr)
                    entry->snr.add(*snr, context, timestamp);
            }
        }
        else if (snr)
            channel_entry.unattributed_snr.add(*snr, context, timestamp);
    }
    channel_entry.latest_phy = dwell.decode.phy;
    channel_entry.phy += dwell.decode.phy;
    return mpdus.size();
}

InventorySnapshot ScanInventory::snapshot() const
{
    InventorySnapshot result;
    result.capacity_reached = capacity_reached_;
    result.macs.reserve(macs_.size());
    result.channels.reserve(channels_.size());
    std::set<MacAddress> unicast;
    for (const auto& [key, entry] : macs_)
    {
        result.macs.push_back(entry);
        if (!isGroupAddress(entry.address))
            unicast.insert(entry.address);
    }
    result.unique_unicast = unicast.size();
    for (const auto& [key, entry] : channels_)
        result.channels.push_back(entry);
    return result;
}

std::string formatObservationTime(ObservationTime time)
{
    const std::time_t seconds = std::chrono::system_clock::to_time_t(time);
    std::tm utc{};
#ifdef _WIN32
    gmtime_s(&utc, &seconds);
#else
    gmtime_r(&seconds, &utc);
#endif
    std::ostringstream text;
    text.imbue(std::locale::classic());
    text << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
    return text.str();
}

void writeInventoryCsv(std::ostream& out, const InventorySnapshot& snapshot)
{
    out.imbue(std::locale::classic());
    out << std::fixed << std::setprecision(3);
    out << "mac_address,role,band,channel,frequency_mhz,ta_count,ra_count,verified_frames,max_snr_db,"
           "snr_measurements,last_seen,legacy_count,ht_count,unknown_count\n";
    for (const auto& entry : snapshot.macs)
    {
        out << formatMacAddress(entry.address) << ',' << entry.role() << ',' << bandName(entry.channel.band) << ','
            << entry.channel.number << ',' << entry.frequency_mhz << ',' << entry.ta_count << ',' << entry.ra_count
            << ',' << entry.frames << ',';
        if (entry.snr.maximum)
            out << entry.snr.maximum->db;
        out << ',' << entry.snr.measurements << ',' << formatObservationTime(entry.last_seen) << ','
            << entry.legacy_count << ',' << entry.ht_count << ",0\n";
    }
}

void writeChannelsCsv(std::ostream& out, const InventorySnapshot& snapshot)
{
    constexpr struct { const char* name; uint64_t ReceptionStatistics::*field; } iq_columns[]{
        {"received_iq", &ReceptionStatistics::received}, {"expected_iq", &ReceptionStatistics::expected},
        {"missing_iq", &ReceptionStatistics::lost_samples}, {"unknown_loss_events", &ReceptionStatistics::unknown_loss_events},
        {"untimestamped_iq", &ReceptionStatistics::untimestamped_samples}, {"overruns", &ReceptionStatistics::overruns},
        {"sequence_errors", &ReceptionStatistics::sequence_errors}, {"timeouts", &ReceptionStatistics::timeouts},
        {"queue_overflows", &ReceptionStatistics::queue_overflows}, {"queue_drops", &ReceptionStatistics::queue_drops},
        {"discontinuities", &ReceptionStatistics::discontinuities}, {"blocks", &ReceptionStatistics::blocks},
        {"partial_blocks", &ReceptionStatistics::partial_blocks}
    };
    out.imbue(std::locale::classic());
    out << std::fixed << std::setprecision(3);
    out << "band,channel,frequency_mhz,rx_gain_db,noise_floor_dbfs,quiet_windows,"
           "lstf_candidates,lltf_confirmed,valid_lsig,legacy_ppdus,ht_ppdus,unsupported_ht_ppdus,unknown_ppdus,"
           "legacy_mpdus,ht_mpdus,verified_mpdus,unique_unicast_macs,group_macs,receiver_overruns,"
           "lost_iq_samples,queue_overflows,queue_dropped_samples,receiver_timeouts,unattributed_snr_measurements,"
           "max_unattributed_snr_db,max_unattributed_snr_rx_gain_db,"
           "dwell_segment,dwell_frequency_mhz,dwell_gain_db,dwell_rate_hz,dwell_observed_seconds,"
           "dwell_complete,dwell_validity_bits,dwell_iq_mean_power,dwell_iq_mean_dbfs,dwell_iq_peak,"
           "dwell_peak_i,dwell_peak_q,dwell_rms_i,dwell_rms_q,dwell_dc_i,dwell_dc_q,"
           "dwell_near_full_scale_percent,dwell_near_full_scale_samples,dwell_saturated_samples,"
           "dwell_full_scale_threshold,dwell_clipping_warning_percent,dwell_peak_window_dbfs,dwell_noise_p10_dbfs,"
           "dwell_quiet_windows,dwell_lstf_candidates,dwell_verified_mpdus,"
           "received_iq,expected_iq,unknown_loss_events,untimestamped_iq,sequence_errors,"
           "discontinuities,blocks,partial_blocks,complete_intervals,partial_intervals,flagged_intervals,"
           "data_attempts,recovered_psdus,fcs_passed,fcs_failed,fcs_pass_percent,interrupted_ppdus,"
           "cfo_count,cfo_min_hz,cfo_mean_hz,cfo_max_hz,snr_count,snr_min_db,snr_mean_db,snr_max_db";
    for (const auto& column : iq_columns)
        out << ",dwell_" << column.name;
    for (const auto name : rx::flag_names)
        out << ",intervals_" << name;
    for (size_t i = 0; i <= cfo_edges_hz.size(); ++i)
        out << ",cfo_bin_" << i;
    for (size_t i = 1; i < std::size(reasons); ++i)
        out << ",count_" << reasons[i].name;
    out << '\n';

    const auto value = [&](std::optional<double> number) {
        out << ',';
        if (number)
            out << *number;
    };
    const auto distribution = [&](const Distribution& stats) {
        out << ',' << stats.count;
        if (stats.count)
            out << ',' << stats.minimum << ',' << stats.sum / stats.count << ',' << stats.maximum;
        else
            out << ",,,";
    };
    for (const auto& entry : snapshot.channels)
    {
        const auto& phy = entry.phy;
        const auto& rx = entry.reception;
        const auto center = entry.rx.rate_hz > 0 ? entry.rx.frequency_hz / 1e6 : entry.channel.frequency_mhz;
        out << bandName(entry.channel.band) << ',' << entry.channel.number << ',' << center << ',';
        if (entry.rx.rate_hz > 0)
            out << entry.rx.rx_gain_db;
        out << ',';
        if (const auto noise = entry.noise.dbfs())
            out << *noise;
        out << ',' << entry.noise.quiet_windows << ',' << phy.lstf_candidates << ',' << phy.lltf_confirmed << ','
            << phy.valid_lsig << ',' << phy.legacy_ppdus << ',' << phy.ht_ppdus << ',' << phy.unsupported_ht << ','
            << phy.unclassified() << ',' << phy.legacy_mpdus << ',' << phy.ht_mpdus << ',' << phy.verifiedMpdus() << ','
            << entry.unicast_macs << ',' << entry.group_macs << ',' << rx.overruns << ',' << rx.lost_samples << ','
            << rx.queue_overflows << ',' << rx.queue_drops << ',' << rx.timeouts << ','
            << entry.unattributed_snr.measurements << ',';
        if (entry.unattributed_snr.maximum)
            out << entry.unattributed_snr.maximum->db << ',' << entry.unattributed_snr.maximum->rx_gain_db;
        else
            out << ',';
        const auto& dwell = entry.latest;
        const auto& signal = dwell.signal;
        out << ',' << dwell.segment;
        if (dwell.settings.rate_hz > 0)
            out << ',' << dwell.settings.frequency_hz / 1e6 << ',' << dwell.settings.rx_gain_db
                << ',' << dwell.settings.rate_hz;
        else
            out << ",,,";
        out << ',' << dwell.duration_s << ',' << !dwell.validity.has(rx::Flag::Partial) << ',' << dwell.validity.bits;
        out << std::scientific << std::setprecision(8);
        const auto signalValue = [&](double number) {
            value(signal.samples ? std::optional<double>(number) : std::nullopt);
        };
        signalValue(signal.mean_power);
        value(powerDbfs(signal.mean_power));
        signalValue(signal.peak_complex);
        signalValue(signal.peak_i);
        signalValue(signal.peak_q);
        signalValue(signal.rms_i);
        signalValue(signal.rms_q);
        signalValue(signal.dc_i);
        signalValue(signal.dc_q);
        signalValue(signal.nearPercent());
        out << ',' << signal.near_full_scale << ',' << signal.saturated << ',' << signal.threshold
            << ',' << signal.warning_percent;
        value(powerDbfs(dwell.peak_window_power.value_or(0)));
        value(dwell.noise.dbfs());
        out << std::fixed << std::setprecision(3);
        out << ',' << dwell.noise.quiet_windows << ',' << entry.latest_phy.lstf_candidates
            << ',' << entry.latest_phy.verifiedMpdus() << ',' << rx.received << ',' << rx.expected
            << ',' << rx.unknown_loss_events << ',' << rx.untimestamped_samples << ',' << rx.sequence_errors
            << ',' << rx.discontinuities << ',' << rx.blocks << ',' << rx.partial_blocks << ',' << entry.intervals.complete
            << ',' << entry.intervals.partial << ',' << entry.intervals.flagged << ',' << phy.data_attempts << ',' << phy.psdus
            << ',' << phy.fcs_passed << ',' << phy.fcs_failed;
        const auto checks = phy.fcs_passed + phy.fcs_failed;
        value(checks ? std::optional<double>(100.0 * phy.fcs_passed / checks) : std::nullopt);
        out << ',' << phy.interrupted_ppdus;
        distribution(phy.cfo);
        distribution(phy.snr);
        for (const auto& column : iq_columns)
            out << ',' << dwell.reception.*column.field;
        for (const auto count : entry.intervals.flags)
            out << ',' << count;
        for (const auto count : phy.cfo_bins)
            out << ',' << count;
        for (size_t i = 1; i < phy.outcomes.size(); ++i)
            out << ',' << phy.outcomes[i];
        out << '\n';
    }
}

std::pair<std::filesystem::path, std::filesystem::path> exportScanCsv(
    const std::filesystem::path& directory, const InventorySnapshot& snapshot)
{
    std::filesystem::create_directories(directory);
    auto stamp = formatObservationTime(std::chrono::system_clock::now());
    std::erase(stamp, ':'); // Windows filenames cannot contain colons.
    std::filesystem::path destination;
    unsigned suffix = 0;
    do
    {
        destination = directory / (stamp + "_" + std::to_string(suffix++));
    } while (!std::filesystem::create_directory(destination));
    const auto mac = destination / "mac_inventory.csv";
    const auto channels = destination / "channel_statistics.csv";
    const auto write = [&](const std::filesystem::path& file, auto writer) {
        std::ofstream out;
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.open(file);
        writer(out, snapshot);
        out.close();
    };
    try
    {
        write(mac, writeInventoryCsv);
        write(channels, writeChannelsCsv);
    }
    catch (...)
    {
        std::error_code ignored;
        std::filesystem::remove(mac, ignored);
        std::filesystem::remove(channels, ignored);
        std::filesystem::remove(destination, ignored);
        throw;
    }
    return {mac, channels};
}

}
