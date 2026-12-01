#include "Application.h"

#include <cinttypes>
#include <cstdio>

namespace {

void showEventDetails(const wifi::PacketDiagnostic& event);

void showMacAddress(const std::optional<MacAddress>& address)
{
    if (address)
        ImGui::TextUnformatted(formatMacAddress(*address).c_str());
    else
        ImGui::TextDisabled("-");
}

void showWifiFrames(const WiFiDemodulator::Snapshot& wifi)
{
    ImGui::Text("Verified MPDUs: %llu", static_cast<unsigned long long>(wifi.verified_frames));
    if (!wifi.error.empty())
        ImGui::TextWrapped("%s", wifi.error.c_str());
    if (!wifi.recent_diagnostics.empty())
    {
        const auto& diagnostic = wifi.recent_diagnostics.back();
        ImGui::TextWrapped("Segment %llu, sample %llu: %s",
            static_cast<unsigned long long>(diagnostic.segment),
            static_cast<unsigned long long>(diagnostic.sample_index), diagnostic.message.c_str());
    }

    if (wifi.recent_frames.empty())
        return;
    constexpr auto flags = ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY |
                           ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg |
                           ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable |
                           ImGuiTableFlags_Hideable;
    if (!ImGui::BeginTable("Verified Wi-Fi frames", 11, flags, ImVec2(0, 230)))
        return;
    ImGui::TableSetupScrollFreeze(1, 1);
    ImGui::TableSetupColumn("Segment / sample");
    ImGui::TableSetupColumn("PHY");
    ImGui::TableSetupColumn("Rate / MCS");
    ImGui::TableSetupColumn("Source (SA)");
    ImGui::TableSetupColumn("Destination (DA)");
    ImGui::TableSetupColumn("BSSID");
    ImGui::TableSetupColumn("Receiver (RA)");
    ImGui::TableSetupColumn("Transmitter (TA)");
    ImGui::TableSetupColumn("Type / subtype");
    ImGui::TableSetupColumn("Bytes");
    ImGui::TableSetupColumn("FCS");
    ImGui::TableHeadersRow();

    for (auto it = wifi.recent_frames.rbegin(); it != wifi.recent_frames.rend(); ++it)
    {
        const auto& packet = *it;
        const auto& mac = packet.mac;
        const bool legacy = packet.format == WifiPhyFormat::LegacyOfdm;
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::Text("%llu / %llu", static_cast<unsigned long long>(packet.segment),
            static_cast<unsigned long long>(packet.sample_index));
        showEventDetails(packet.diagnostic);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(legacy ? "Legacy OFDM" : "HT20");
        ImGui::TableNextColumn();
        ImGui::Text(legacy ? "%u Mb/s" : "MCS %u", packet.rate_or_mcs);
        ImGui::TableNextColumn();
        showMacAddress(mac.source);
        ImGui::TableNextColumn();
        showMacAddress(mac.destination);
        ImGui::TableNextColumn();
        showMacAddress(mac.bssid);
        ImGui::TableNextColumn();
        showMacAddress(mac.receiver);
        ImGui::TableNextColumn();
        showMacAddress(mac.transmitter);
        ImGui::TableNextColumn();
        ImGui::Text("%s / %s", macFrameTypeName(mac.type), macFrameSubtypeName(mac.type, mac.subtype));
        ImGui::TableNextColumn();
        ImGui::Text("%zu", mac.length_bytes);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Valid");
    }
    ImGui::EndTable();
}

void showIntegrity(const wifi::ReceptionStatistics& iq, const rx::IntervalCounts& intervals)
{
    ImGui::SeparatorText("RX integrity");
    ImGui::Text("IQ received / expected  %" PRIu64 " / %" PRIu64, iq.received, iq.expected);
    ImGui::Text("Known missing samples  %" PRIu64 "    Unknown loss events  %" PRIu64,
                iq.lost_samples, iq.unknown_loss_events);
    ImGui::Text("UHD overflows  %" PRIu64 "    Out of sequence  %" PRIu64 "    Timeouts  %" PRIu64,
                iq.overruns, iq.sequence_errors, iq.timeouts);
    ImGui::Text("Queue drops  %" PRIu64 " samples (%" PRIu64 " overflows)    IQ discontinuities  %" PRIu64,
                iq.queue_drops, iq.queue_overflows, iq.discontinuities);
    ImGui::Text("Blocks  %" PRIu64 " (%" PRIu64 " short)    IQ without timestamps  %" PRIu64,
                iq.blocks, iq.partial_blocks, iq.untimestamped_samples);
    ImGui::Text("Intervals  %" PRIu64 " complete, %" PRIu64 " partial, %" PRIu64 " flagged",
                intervals.complete, intervals.partial, intervals.flagged);
    if (intervals.flagged && ImGui::TreeNode("Interval flags"))
    {
        for (size_t i = 0; i < intervals.flags.size(); ++i)
            if (intervals.flags[i])
                ImGui::Text("%s  %" PRIu64, rx::flag_names[i], intervals.flags[i]);
        ImGui::TreePop();
    }
}

void showSignalQuality(const wifi::MeasurementInterval& measured, const wifi::PhyStatistics* dwell_phy)
{
    const auto& signal = measured.signal;
    if (measured.settings.rate_hz > 0)
        ImGui::Text("Latest interval, segment %" PRIu64 "  |  %.3f s  |  %.3f MHz  |  %.6g MS/s  |  %.1f dB gain",
                    measured.segment, measured.duration_s, measured.settings.frequency_hz / 1e6,
                    measured.settings.rate_hz / 1e6, measured.settings.rx_gain_db);
    const auto& iq = measured.reception;
    ImGui::Text("Latest IQ  %" PRIu64 " / %" PRIu64 "    Missing  %" PRIu64
                "    Unknown events  %" PRIu64 "    Queue drops  %" PRIu64,
                iq.received, iq.expected, iq.lost_samples, iq.unknown_loss_events, iq.queue_drops);
    ImGui::TextUnformatted(measured.validity.has(rx::Flag::Partial) ? "Partial acquisition" : "Complete acquisition");
    for (size_t i = 1; i < rx::flag_names.size(); ++i)
        if (measured.validity.has(static_cast<rx::Flag>(i)))
        {
            ImGui::SameLine();
            ImGui::TextDisabled("%s", rx::flag_names[i]);
        }
    if (!signal.samples)
        ImGui::TextDisabled("No IQ to assess signal quality");
    else
    {
        if (const auto db = wifi::powerDbfs(signal.mean_power))
            ImGui::Text("Mean complex power  %.2f dBFS-like", *db);
        else
            ImGui::TextUnformatted("Mean complex power  -inf dBFS-like");
        ImGui::Text("Peak  %.4f complex / %.4f I / %.4f Q    RMS I/Q  %.5f / %.5f",
                    signal.peak_complex, signal.peak_i, signal.peak_q, signal.rms_i, signal.rms_q);
        ImGui::Text("DC I/Q  %+.6f / %+.6f    Near full scale  %.4f%% (%" PRIu64 ")    Saturated  %" PRIu64,
                    signal.dc_i, signal.dc_q, signal.nearPercent(), signal.near_full_scale, signal.saturated);
        if (signal.clippingWarning())
            ImGui::TextColored(ImVec4(1, .72f, .22f, 1),
                "Possible digital clipping (%.1f%% full-scale threshold, %.3f%% warning fraction)",
                100 * signal.threshold, signal.warning_percent);
    }
    if (const auto noise = measured.noise.dbfs())
        ImGui::Text("Noise P10  %.2f dBFS-like (%zu eligible windows)", *noise, measured.noise.quiet_windows);
    else
        ImGui::TextDisabled("Noise P10 unavailable (%zu eligible windows)", measured.noise.quiet_windows);

    if (dwell_phy && dwell_phy->lstf_candidates && !dwell_phy->lltf_confirmed)
        ImGui::TextUnformatted("Latest dwell  L-STF candidates without L-LTF confirmation");
    else if (!dwell_phy || !dwell_phy->lstf_candidates)
    {
        if (!measured.peak_window_power)
            ImGui::TextDisabled("Insufficient continuous IQ windows for activity assessment");
        else if (*measured.peak_window_power >= wifi::activity_threshold)
            ImGui::TextUnformatted(dwell_phy ? "Digital activity above -60 dBFS-like without an L-STF candidate"
                                             : "Digital activity above -60 dBFS-like in observed windows");
        else
            ImGui::TextUnformatted("No digital activity above -60 dBFS-like in observed windows");
    }
}

void showEventDetails(const wifi::PacketDiagnostic& event)
{
    if (!ImGui::BeginItemTooltip())
        return;
    ImGui::TextUnformatted(event.message.c_str());
    if (event.frequency_hz > 0)
        ImGui::Text("Ch. %u  %.3f MHz", event.channel, event.frequency_hz / 1e6);
    if (event.lstf_correlation)
        ImGui::Text("L-STF correlation  %.3f", *event.lstf_correlation);
    if (event.lltf_correlation)
        ImGui::Text("L-LTF correlation  %.3f", *event.lltf_correlation);
    if (event.cfo_hz)
        ImGui::Text("Estimated CFO  %+.1f Hz", *event.cfo_hz);
    if (event.power)
        ImGui::Text("Normalized packet/candidate power  %.4g", *event.power);
    if (event.snr_db)
        ImGui::Text("Estimated packet SNR  %.2f dB", *event.snr_db);
    if (event.discontinuity)
        ImGui::TextUnformatted("IQ continuity affected");
    ImGui::EndTooltip();
}

void showDiagnosticEvents(std::span<const wifi::PacketDiagnostic> phy, std::span<const wifi::PacketDiagnostic> rx = {})
{
    if (phy.empty() && rx.empty())
        return;
    ImGui::TextUnformatted("Recent diagnostic events");
    constexpr auto flags = ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit |
                           ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable;
    if (!ImGui::BeginTable("RX diagnostic events", 7, flags, ImVec2(0, 170)))
        return;
    ImGui::TableSetupScrollFreeze(0, 1);
    for (const char* title : {"Stage", "Result", "Ch. / MHz", "Segment / sample", "Approx. UTC", "PHY", "IQ gap"})
        ImGui::TableSetupColumn(title);
    ImGui::TableHeadersRow();

    size_t i = phy.size(), j = rx.size();
    while (i || j)
    {
        const auto& event = i && (!j || phy[i - 1].timestamp >= rx[j - 1].timestamp) ? phy[--i] : rx[--j];
        const auto info = wifi::reasons[static_cast<size_t>(event.reason)];
        ImGui::TableNextRow();
        if (ImGui::TableNextColumn())
            ImGui::TextUnformatted(wifi::stageName(info.stage));
        if (ImGui::TableNextColumn())
        {
            ImGui::TextUnformatted(info.name);
            showEventDetails(event);
        }
        if (ImGui::TableNextColumn())
        {
            if (event.channel)
                ImGui::Text("%u / %.3f", event.channel, event.frequency_hz / 1e6);
            else if (event.frequency_hz > 0)
                ImGui::Text("%.3f", event.frequency_hz / 1e6);
            else
                ImGui::TextDisabled("-");
        }
        if (ImGui::TableNextColumn())
            ImGui::Text("%" PRIu64 " / %" PRIu64, event.segment, event.sample_index);
        if (ImGui::TableNextColumn())
        {
            if (event.timestamp == wifi::ObservationTime{})
                ImGui::TextDisabled("-");
            else
                ImGui::TextUnformatted(wifi::formatObservationTime(event.timestamp).c_str());
        }
        if (ImGui::TableNextColumn())
            ImGui::TextUnformatted(!event.phy ? "-" :
                *event.phy == WifiPhyFormat::LegacyOfdm ? "Legacy OFDM" : "HT-mixed");
        if (ImGui::TableNextColumn())
            ImGui::TextUnformatted(event.discontinuity ? "Yes" : "-");
    }
    ImGui::EndTable();
}

void showPhyStatistics(const wifi::PhyStatistics& phy)
{
    using wifi::Stage;
    ImGui::Text("Synchronized PPDUs  %" PRIu64 "    Legacy  %" PRIu64 "    HT-mixed  %" PRIu64 "    Unclassified  %" PRIu64,
                phy.lltf_confirmed, phy.legacy_ppdus, phy.ht_ppdus, phy.unclassified());
    ImGui::Text("L-STF candidates  %" PRIu64 "    Rejected before confirmation  %" PRIu64
                "    PPDUs interrupted by IQ gap  %" PRIu64, phy.lstf_candidates,
                phy.failures(Stage::Lltf) + phy.count(wifi::Reason::LltfDuplicate), phy.interrupted_ppdus);
    if (ImGui::BeginTable("RX PHY stages", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV))
    {
        for (const char* column : {"Stage", "Success", "Failure", "Unsupported"})
            ImGui::TableSetupColumn(column);
        ImGui::TableHeadersRow();
        const auto row = [](const char* stage, uint64_t passed, uint64_t failed, std::optional<uint64_t> unsupported = {}) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(stage);
            ImGui::TableNextColumn();
            ImGui::Text("%" PRIu64, passed);
            ImGui::TableNextColumn();
            ImGui::Text("%" PRIu64, failed);
            ImGui::TableNextColumn();
            if (unsupported)
                ImGui::Text("%" PRIu64, *unsupported);
            else
                ImGui::TextDisabled("-");
        };
        row("L-STF / L-LTF", phy.lltf_confirmed, phy.failures(Stage::Lltf));
        row("L-SIG", phy.valid_lsig, phy.failures(Stage::LSig));
        row("HT-SIG", phy.ht_ppdus - phy.unsupported_ht, phy.failures(Stage::HtSig), phy.unsupported_ht);
        row("DATA", phy.psdus, phy.failures(Stage::Data));
        row("MAC FCS", phy.fcs_passed, phy.fcs_failed);
        ImGui::EndTable();
    }
    ImGui::Text("DATA attempts  %" PRIu64 "    Recovered PSDUs  %" PRIu64 "    Verified MPDUs  %" PRIu64,
                phy.data_attempts, phy.psdus, phy.verifiedMpdus());
    if (const auto checked = phy.fcs_passed + phy.fcs_failed)
        ImGui::Text("FCS pass rate  %.2f%% (%" PRIu64 " / %" PRIu64 " completed checks)",
                    100.0 * phy.fcs_passed / checked, phy.fcs_passed, checked);
    if (phy.cfo.count && ImGui::TreeNode("CFO distribution"))
    {
        ImGui::Text("Min / mean / max  %.1f / %.1f / %.1f Hz  (%" PRIu64 " measurements)",
                    phy.cfo.minimum, phy.cfo.sum / phy.cfo.count, phy.cfo.maximum, phy.cfo.count);
        const auto& edges = wifi::cfo_edges_hz;
        const auto& bins = phy.cfo_bins;
        ImGui::Text("< %d Hz   %" PRIu64, edges.front(), bins.front());
        for (size_t i = 1; i < edges.size(); ++i)
            ImGui::Text("[%d, %d) Hz   %" PRIu64, edges[i - 1], edges[i], bins[i]);
        ImGui::Text(">= %d Hz   %" PRIu64, edges.back(), bins.back());
        ImGui::TreePop();
    }
    if (ImGui::TreeNode("PHY result codes"))
    {
        for (size_t i = 1; i < phy.outcomes.size(); ++i)
        {
            const auto code = static_cast<wifi::Reason>(i);
            if (phy.count(code) && code != wifi::Reason::MpduVerified)
                ImGui::Text("%s  %" PRIu64, wifi::reasons[i].name, phy.count(code));
        }
        ImGui::TreePop();
    }
}

void showWifiDiagnostics(USRPDevice& device, const wifi::ScanSnapshot& scan,
                         const WiFiDemodulator::Snapshot& decoder, int& selection)
{
    if (!ImGui::CollapsingHeader("Wi-Fi RX Diagnostics"))
        return;

    auto knobs = device.GetWiFiQualitySettings();
    float threshold = static_cast<float>(100 * knobs.near_full_scale);
    float warning = static_cast<float>(knobs.warning_percent);
    bool changed = ImGui::SliderFloat("Near-full-scale threshold", &threshold, 1, 100, "%.1f%%");
    changed |= ImGui::SliderFloat("Clipping warning fraction", &warning, 0, 100, "%.3f%%",
                                  ImGuiSliderFlags_Logarithmic);
    if (changed)
        device.SetWiFiQualitySettings({threshold / 100.0, warning});

    const wifi::ScanChannelEntry* selected = nullptr;
    if (scan.inventory && selection != 0 && (selection > 0 || device.GetRxState() != rx::State::WiFiReceiving))
        for (const auto& entry : scan.inventory->channels)
            if (static_cast<int>(entry.channel.number) == selection ||
                (selection < 0 && (!selected || entry.segment > selected->segment)))
                selected = &entry;

    char scope[80];
    if (selected)
        std::snprintf(scope, sizeof scope, "Scan channel %u%s", selected->channel.number,
                      selection < 0 ? " (following scan)" : "");
    else
        std::snprintf(scope, sizeof scope, "%s", selection < 0 ? "Follow reception" : "Continuous Wi-Fi");
    if (ImGui::BeginCombo("Diagnostic scope", scope))
    {
        if (ImGui::Selectable("Follow reception", selection < 0)) selection = -1;
        if (ImGui::Selectable("Continuous Wi-Fi", selection == 0)) selection = 0;
        if (scan.inventory)
            for (const auto& entry : scan.inventory->channels)
            {
                const int channel = static_cast<int>(entry.channel.number);
                char label[32];
                std::snprintf(label, sizeof label, "Scan channel %d", channel);
                if (ImGui::Selectable(label, selection == channel)) selection = channel;
            }
        ImGui::EndCombo();
    }

    wifi::ContinuousRxSnapshot continuous;
    if (!selected)
        continuous = device.GetWiFiRxDiagnostics();
    const auto& phy = selected ? selected->phy : decoder.phy;
    showIntegrity(selected ? selected->reception : continuous.reception,
                  selected ? selected->intervals : continuous.intervals);
    ImGui::SeparatorText("Signal quality");
    if (selected)
        showSignalQuality(selected->latest, &selected->latest_phy);
    else if (continuous.latest)
        showSignalQuality(*continuous.latest, nullptr);
    else
        ImGui::TextDisabled("Waiting for a Wi-Fi acquisition interval");
    if (phy.snr.count)
        ImGui::Text("Packet SNR min / mean / max  %.2f / %.2f / %.2f dB  (%" PRIu64 " estimates)",
                    phy.snr.minimum, phy.snr.sum / phy.snr.count, phy.snr.maximum, phy.snr.count);
    else
        ImGui::TextDisabled("Packet SNR unavailable");
    ImGui::TextDisabled("Synchronized PPDUs without an SNR estimate  %" PRIu64, phy.lltf_confirmed - phy.snr.count);
    ImGui::SeparatorText("PHY decoding");
    showPhyStatistics(phy);
    if (selected)
        showDiagnosticEvents(selected->diagnostics);
    else
        showDiagnosticEvents(decoder.recent_diagnostics, continuous.diagnostics);
}

const char* scanPhase(wifi::ScanPhase phase)
{
    switch (phase)
    {
    case wifi::ScanPhase::Idle: return "Ready";
    case wifi::ScanPhase::Tuning: return "Tuning and settling";
    case wifi::ScanPhase::Receiving: return "Receiving";
    case wifi::ScanPhase::Decoding: return "Finishing decode";
    case wifi::ScanPhase::Restoring: return "Restoring manual tuning";
    case wifi::ScanPhase::Completed: return "Scan finished";
    case wifi::ScanPhase::Stopped: return "Scan stopped";
    case wifi::ScanPhase::Failed: return "Scan failed";
    }
    return "";
}

void showScanProgress(const wifi::ScanSnapshot& scan)
{
    const auto& progress = scan.progress;
    if (progress.phase == wifi::ScanPhase::Idle)
        return;

    ImGui::Text("%s | %s GHz | %zu/%zu channels scanned", scanPhase(progress.phase),
        wifi::bandName(progress.band).data(), progress.completed_channels, progress.total_channels);
    if (progress.channel)
        ImGui::Text("Channel %u | %.3f MHz | %u/%u ms dwell", progress.channel->number,
            progress.center_mhz, progress.dwell_ms, wifi::WifiScanner::dwell_ms);
    ImGui::Text("Verified MPDUs: %llu | Unique unicast MACs: %zu",
        static_cast<unsigned long long>(progress.verified_mpdus), scan.inventory->unique_unicast);
    ImGui::Text("RX overruns: %llu | Lost IQ: %llu | Decoder drops: %llu samples (%llu overflows)",
        static_cast<unsigned long long>(progress.reception.overruns),
        static_cast<unsigned long long>(progress.reception.lost_samples),
        static_cast<unsigned long long>(progress.reception.queue_drops),
        static_cast<unsigned long long>(progress.reception.queue_overflows));
    if (progress.failed_channels || progress.reception.timeouts)
        ImGui::Text("Channel failures: %zu | RX timeouts: %llu", progress.failed_channels,
            static_cast<unsigned long long>(progress.reception.timeouts));
    if (!progress.issue.empty())
        ImGui::TextWrapped("%s", progress.issue.c_str());
}

void showScanMacs(const wifi::InventorySnapshot& scan, int& address_scope)
{
    ImGui::SeparatorText("Wi-Fi MAC inventory");
    const char* scopes[]{"Individual", "Broadcast / multicast", "All"};
    ImGui::Combo("Address scope", &address_scope, scopes, IM_ARRAYSIZE(scopes));
    if (scan.capacity_reached)
        ImGui::TextDisabled("Inventory limit reached. Existing addresses continue to update.");

    constexpr auto flags = ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY |
                           ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg |
                           ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable | ImGuiTableFlags_Sortable;
    if (!ImGui::BeginTable("Wi-Fi inventory", 10, flags, ImVec2(0, 220)))
        return;
    ImGui::TableSetupScrollFreeze(1, 1);
    ImGui::TableSetupColumn("MAC address", ImGuiTableColumnFlags_NoSort);
    ImGui::TableSetupColumn("Role", ImGuiTableColumnFlags_NoSort);
    ImGui::TableSetupColumn("Channel", ImGuiTableColumnFlags_DefaultSort);
    ImGui::TableSetupColumn("Frequency (MHz)", ImGuiTableColumnFlags_NoSort);
    ImGui::TableSetupColumn("TA count", ImGuiTableColumnFlags_NoSort);
    ImGui::TableSetupColumn("RA count", ImGuiTableColumnFlags_NoSort);
    ImGui::TableSetupColumn("Frames", ImGuiTableColumnFlags_PreferSortDescending);
    ImGui::TableSetupColumn("Max SNR (dB)", ImGuiTableColumnFlags_PreferSortDescending);
    ImGui::TableSetupColumn("Last seen (UTC)", ImGuiTableColumnFlags_NoSort);
    ImGui::TableSetupColumn("TX PPDUs by PHY", ImGuiTableColumnFlags_NoSort);
    ImGui::TableHeadersRow();

    std::vector<const wifi::ScanMacEntry*> rows;
    rows.reserve(scan.macs.size());
    for (const auto& entry : scan.macs)
    {
        const bool group = wifi::isGroupAddress(entry.address);
        if (address_scope == 2 || group == (address_scope == 1))
            rows.push_back(&entry);
    }
    if (const auto* sort = ImGui::TableGetSortSpecs(); sort && sort->SpecsCount)
    {
        const auto& spec = sort->Specs[0];
        const bool descending = spec.SortDirection == ImGuiSortDirection_Descending;
        const auto compare = [descending](auto a, auto b) { return descending ? a > b : a < b; };
        if (spec.ColumnIndex != 2 || descending)
        {
            std::stable_sort(rows.begin(), rows.end(), [&](auto a, auto b) {
                if (spec.ColumnIndex == 2)
                    return compare(a->channel.number, b->channel.number);
                if (spec.ColumnIndex == 6)
                    return compare(a->frames, b->frames);
                if (a->snr.maximum && b->snr.maximum)
                    return compare(a->snr.maximum->db, b->snr.maximum->db);
                return a->snr.maximum.has_value() && !b->snr.maximum.has_value();
            });
        }
    }

    ImGuiListClipper clipper;
    clipper.Begin(static_cast<int>(rows.size()));
    while (clipper.Step())
    {
        for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
        {
            const auto& entry = *rows[row];
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            const auto address = formatMacAddress(entry.address);
            ImGui::Text("%s%s", address.c_str(), wifi::isGroupAddress(entry.address) ? " (group)" : "");
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Last frame: %s / %s", macFrameTypeName(entry.last_type),
                    macFrameSubtypeName(entry.last_type, entry.last_subtype));
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(entry.role().data());
            ImGui::TableNextColumn();
            ImGui::Text("%u", entry.channel.number);
            ImGui::TableNextColumn();
            ImGui::Text("%.3f", entry.frequency_mhz);
            ImGui::TableNextColumn();
            ImGui::Text("%llu", static_cast<unsigned long long>(entry.ta_count));
            ImGui::TableNextColumn();
            ImGui::Text("%llu", static_cast<unsigned long long>(entry.ra_count));
            ImGui::TableNextColumn();
            ImGui::Text("%llu", static_cast<unsigned long long>(entry.frames));
            ImGui::TableNextColumn();
            if (entry.snr.maximum)
            {
                const auto& peak = *entry.snr.maximum;
                ImGui::Text("%.1f", peak.db);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("%llu measurements | Peak at RX gain %.1f dB, segment %llu",
                        static_cast<unsigned long long>(entry.snr.measurements), peak.rx_gain_db,
                        static_cast<unsigned long long>(peak.segment));
            }
            else
                ImGui::TextDisabled("N/A");
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(wifi::formatObservationTime(entry.last_seen).c_str());
            ImGui::TableNextColumn();
            ImGui::Text("Legacy %llu / HT %llu", static_cast<unsigned long long>(entry.legacy_count),
                static_cast<unsigned long long>(entry.ht_count));
        }
    }
    ImGui::EndTable();
}

void showScanChannels(const wifi::InventorySnapshot& scan)
{
    ImGui::SeparatorText("Wi-Fi channel statistics");
    constexpr auto flags = ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY |
                           ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV;
    if (!ImGui::BeginTable("Scanned channels", 8, flags, ImVec2(0, 160)))
        return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("Channel");
    ImGui::TableSetupColumn("Frequency (MHz)");
    ImGui::TableSetupColumn("Noise floor (dBFS)");
    ImGui::TableSetupColumn("Legacy PPDUs");
    ImGui::TableSetupColumn("HT PPDUs");
    ImGui::TableSetupColumn("Unknown PPDUs");
    ImGui::TableSetupColumn("Verified MPDUs");
    ImGui::TableSetupColumn("Unique MACs");
    ImGui::TableHeadersRow();

    for (const auto& entry : scan.channels)
    {
        const auto& phy = entry.phy;
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::Text("%u", entry.channel.number);
        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::Text("L-STF: %llu | Confirmed L-LTF: %llu | Valid L-SIG: %llu",
                static_cast<unsigned long long>(phy.lstf_candidates), static_cast<unsigned long long>(phy.lltf_confirmed),
                static_cast<unsigned long long>(phy.valid_lsig));
            ImGui::Text("Unattributed SNR measurements: %llu",
                static_cast<unsigned long long>(entry.unattributed_snr.measurements));
            if (entry.unattributed_snr.maximum)
                ImGui::Text("Max unattributed SNR: %.1f dB", entry.unattributed_snr.maximum->db);
            if (!entry.issue.empty())
                ImGui::TextUnformatted(entry.issue.c_str());
            ImGui::EndTooltip();
        }
        ImGui::TableNextColumn();
        ImGui::Text("%.3f", entry.rx.rate_hz > 0 ? entry.rx.frequency_hz / 1e6 : entry.channel.frequency_mhz);
        ImGui::TableNextColumn();
        if (const auto dbfs = entry.noise.dbfs())
        {
            ImGui::Text("%.1f", *dbfs);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%zu quiet windows | RX gain %.1f dB", entry.noise.quiet_windows, entry.rx.rx_gain_db);
        }
        else
            ImGui::TextDisabled("Insufficient");
        ImGui::TableNextColumn();
        ImGui::Text("%llu", static_cast<unsigned long long>(phy.legacy_ppdus));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%llu verified legacy MPDUs", static_cast<unsigned long long>(phy.legacy_mpdus));
        ImGui::TableNextColumn();
        ImGui::Text("%llu", static_cast<unsigned long long>(phy.ht_ppdus));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%llu unsupported HT PPDUs | %llu verified HT MPDUs",
                static_cast<unsigned long long>(phy.unsupported_ht), static_cast<unsigned long long>(phy.ht_mpdus));
        ImGui::TableNextColumn();
        ImGui::Text("%llu", static_cast<unsigned long long>(phy.unclassified()));
        ImGui::TableNextColumn();
        ImGui::Text("%llu", static_cast<unsigned long long>(phy.verifiedMpdus()));
        ImGui::TableNextColumn();
        ImGui::Text("%zu", entry.unicast_macs);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%zu group addresses tracked separately", entry.group_macs);
    }
    ImGui::EndTable();
}

}

Application::Application(const int width, const int height)
    : io(ImGuiIO{})
{
    temp_data.resize(DEFAULT_FFT_SIZE);
    local_data.resize(DEFAULT_FFT_SIZE);
    averaged_data.resize(DEFAULT_FFT_SIZE);
    average_sum.resize(DEFAULT_FFT_SIZE);
    if (!glfwInit())
        throw std::runtime_error("GLFW runtime error");

    const char* glsl_version = "#version 130";
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    // Create window with graphics context
    float main_scale = ImGui_ImplGlfw_GetContentScaleForMonitor(glfwGetPrimaryMonitor()); // Valid on GLFW 3.3+ only
    window = glfwCreateWindow((int)(width * main_scale), (int)(height * main_scale), "Vorot", nullptr, nullptr);
    if (window == nullptr)
        throw std::runtime_error("Creating window error");
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // Enable vsync

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable Keyboard Controls
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;      // Enable Gamepad Controls
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;         // Enable Docking
    io.ConfigFlags |= ImGuiConfigFlags_ViewportsEnable;       // Enable Multi-Viewport / Platform Windows
    //io.ConfigViewportsNoAutoMerge = true;
    //io.ConfigViewportsNoTaskBarIcon = true;

    // Setup Dear ImGui style
    ImGui::StyleColorsDark();
    //ImGui::StyleColorsLight();

    // Setup scaling
    ImGuiStyle& style = ImGui::GetStyle();
    style.ScaleAllSizes(main_scale);        // Bake a fixed style scale. (until we have a solution for dynamic style scaling, changing this requires resetting Style + calling this again)
    style.FontScaleDpi = main_scale;        // Set initial font scale. (in docking branch: using io.ConfigDpiScaleFonts=true automatically overrides this for every window depending on the current monitor)

    io.ConfigDpiScaleFonts = true;          // [Experimental] Automatically overwrite style.FontScaleDpi in Begin() when Monitor DPI changes. This will scale fonts but _NOT_ scale sizes/padding for now.
    io.ConfigDpiScaleViewports = true;      // [Experimental] Scale Dear ImGui and Platform Windows when Monitor DPI changes.

    // When viewports are enabled we tweak WindowRounding/WindowBg so platform windows can look identical to regular ones.
    if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
    {
        style.WindowRounding = 0.0f;
        style.Colors[ImGuiCol_WindowBg].w = 1.0f;
    }

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init(glsl_version);

    esp_receiver = std::make_unique<EspSdrReceiver>(monitor_parameters, 32);
    esp_sampling_rates = { 0,1,2,3,4,5 };
    esp_sampling_rates_MHz = {
        "80 MHz",
        "40 MHz",
        "20 MHz",
        "10 MHz",
        "8 MHz",
        "4 MHz"
    };

 }

void Application::ShowPlot()
{
    bool show_demo_window = false;
    ImPlot::ShowDemoWindow(&show_demo_window);
}

void Application::ShowWiFiScan(const wifi::ScanSnapshot& scan)
{
    const auto state = usrp_device->GetRxState();
    const bool busy = !rx::canStart(state);
    ImGui::BeginDisabled(busy);
    if (ImGui::Button("Scan Wi-Fi 2.4 GHz"))
        usrp_device->StartWiFiScan(wifi::Band::GHz24);
    ImGui::SameLine();
    if (ImGui::Button("Scan Wi-Fi 5 GHz"))
        usrp_device->StartWiFiScan(wifi::Band::GHz5);
    ImGui::EndDisabled();

    ImGui::BeginDisabled(state != rx::State::WiFiScanning);
    if (ImGui::Button("Stop Scan"))
        usrp_device->StopWiFiScan();
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(busy || scan.inventory->channels.empty());
    if (ImGui::Button("Clear Results"))
        usrp_device->ClearWiFiScanResults();
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (wifi_csv_export_.valid() && wifi_csv_export_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
        wifi_export_status_ = wifi_csv_export_.get();
    ImGui::BeginDisabled(wifi_csv_export_.valid() || scan.inventory->channels.empty());
    if (ImGui::Button("Export CSV"))
    {
        wifi_export_status_ = "Exporting Wi-Fi CSV files...";
        try
        {
            wifi_csv_export_ = std::async(std::launch::async, [inventory = scan.inventory] {
                try
                {
                    const auto [macs, channels] = wifi::exportScanCsv("wifi_scans", *inventory);
                    return "Saved " + macs.string() + " and " + channels.string();
                }
                catch (const std::exception& e)
                {
                    return std::string("CSV export failed: ") + e.what();
                }
            });
        }
        catch (const std::exception& e)
        {
            wifi_export_status_ = e.what();
        }
    }
    ImGui::EndDisabled();
    if (!wifi_export_status_.empty())
        ImGui::TextWrapped("%s", wifi_export_status_.c_str());
    showScanProgress(scan);
    if (!scan.inventory->channels.empty())
    {
        showScanMacs(*scan.inventory, wifi_address_scope_);
        showScanChannels(*scan.inventory);
    }
}

void Application::ShowUSRPInterface()
{
    const bool connected = usrp_device_exists.load();
    const auto scan = connected ? usrp_device->GetWiFiScanStatus() : wifi::ScanSnapshot{};
    const auto state = connected ? usrp_device->GetRxState() : rx::State::Idle;
    const bool spectrum = state == rx::State::SpectrumReceiving;
    const bool streaming = spectrum || state == rx::State::WiFiReceiving;
    ImGui::Begin("Spectrum Analysis");
    {
        ImGui::Begin("Receiver Parameters");
        // Код для ESP-SDR;


        if (!connected)
        {
            // Включаем приёмник
            ImGui::BeginDisabled(usrp_connecting_.load());
            if (ImGui::Button("Turn on receiver"))
            {
                if (usrp_connect_thread_.joinable())
                    usrp_connect_thread_.join();
                usrp_connecting_.store(true);
                try
                {
                    usrp_connect_thread_ = std::jthread(&Application::CreateUSRPDevice, this);
                }
                catch (const std::exception& e)
                {
                    usrp_connecting_.store(false);
                    std::cerr << "[RX] Could not start USRP connection: " << e.what() << '\n';
                }
            }
            ImGui::EndDisabled();
        }
        else
        {
            ImGui::Text("USRP device connected");
            ImGui::BeginDisabled(state == rx::State::WiFiScanning || state == rx::State::Stopping || state == rx::State::Faulted);
            // Изменяем центральную частоту
            ImGui::SliderScalar("Frequency, MHz", ImGuiDataType_Double, &current_frequency, &frequency_min, &frequency_max, "%.2f");
            //ImGui::InputDouble("USRP Frequency, MHz", &current_frequency);
            if (ImGui::IsItemDeactivatedAfterEdit())
            {
                usrp_device->SetFrequency(current_frequency);
                ResetSpectrumAveraging();
            }
            ImGui::Text("Current Frequency: %.2f MHz", usrp_device->GetFrequency());

            // Изменяем частоту дискретизации
            if (sampling_rates_mhz.empty())
            {
                sampling_rates_mhz = usrp_device->GetAvailableSamplingRates();
                for (int i = 0; i < static_cast<int>(sampling_rates_mhz.size()); ++i)
                {
                    if (sampling_rates_mhz[i] >= usrp_device->GetSamplingRate())
                    {
                        selected_sampling_rate_index = i;
                        break;
                    }
                }
            }

            if (!sampling_rates_mhz.empty())
            {
                char sampling_rate_label[32];
                snprintf(sampling_rate_label, sizeof(sampling_rate_label), "%.3f MHz", sampling_rates_mhz[selected_sampling_rate_index]);
                if (ImGui::BeginCombo("Sampling rate", sampling_rate_label))
                {
                    for (int i = 0; i < static_cast<int>(sampling_rates_mhz.size()); ++i)
                    {
                        const bool is_selected = (selected_sampling_rate_index == i);
                        char item_label[32];
                        snprintf(item_label, sizeof(item_label), "%.3f MHz", sampling_rates_mhz[i]);
                        if (ImGui::Selectable(item_label, is_selected))
                        {
                            selected_sampling_rate_index = i;
                            usrp_device->SetSamplingRate(sampling_rates_mhz[i]);
                            ResetSpectrumAveraging();
                        }
                        if (is_selected)
                            ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }
                ImGui::Text("Current sampling rate: %.3f MHz", usrp_device->GetSamplingRate());
            }

            // Изменяем усиление приемника в дБ
            ImGui::SliderScalar(
                "RX gain",
                ImGuiDataType_Double,
                &current_rx_gain,
                &rx_gain_min,
                &rx_gain_max,
                "%.1f dB"
            );

            if (ImGui::IsItemDeactivatedAfterEdit())
            {
                usrp_device->SetRXGain(current_rx_gain);
            }
            ImGui::Text("Current RX gain: %.1f dB", usrp_device->GetRXGain());

            ImGui::BeginDisabled(state != rx::State::Idle);
            char fft_size_label[32];
            snprintf(fft_size_label, sizeof(fft_size_label), "2^%d (%zu)", selected_fft_exponent,
                size_t{1} << selected_fft_exponent);
            if (ImGui::BeginCombo("FFT points", fft_size_label))
            {
                for (int exponent = MIN_FFT_EXPONENT; exponent <= MAX_FFT_EXPONENT; ++exponent)
                {
                    const bool is_selected = selected_fft_exponent == exponent;
                    char item_label[32];
                    snprintf(item_label, sizeof(item_label), "2^%d (%zu)", exponent, size_t{1} << exponent);
                    if (ImGui::Selectable(item_label, is_selected))
                    {
                        const size_t fft_size = size_t{1} << exponent;
                        usrp_device->SetFFTSize(fft_size);
                        usrp_spectrum_.clear();
                        selected_fft_exponent = exponent;
                        std::lock_guard lock(receiver_mutex);
                        temp_data.assign(fft_size, 0.0f);
                        local_data.assign(fft_size, 0.0f);
                        averaged_data.assign(fft_size, 0.0f);
                        average_sum.assign(fft_size, 0.0f);
                        ResetSpectrumAveraging();
                    }
                    if (is_selected)
                        ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
            if (streaming)
                ImGui::TextDisabled("Stop the stream to change the FFT size");
            ImGui::EndDisabled();

        }

        ImGui::End();
        if (connected)
        {
            // Логика, контролирующая стрим данных
            // wifi часть
            const auto wifi = usrp_device->GetWiFiStatus();
            bool enabled = wifi.enabled;
            const bool supported = std::abs(usrp_device->GetSamplingRate() * 1e6 - 20e6) <= 20;
            ImGui::BeginDisabled(!rx::canStart(state));
            ImGui::Checkbox("Turn on Wi-Fi detection", &wifi_receive_mode);
            ImGui::EndDisabled();
            ImGui::SeparatorText("Wi-Fi reception");
            ImGui::BeginDisabled(!supported || state == rx::State::WiFiScanning ||
                                  state == rx::State::Stopping || state == rx::State::Faulted);
            if (ImGui::Checkbox("Enable Wi-Fi detection", &enabled)) usrp_device->WiFiEnable(enabled);
            ImGui::EndDisabled();
            if (!supported) ImGui::TextDisabled("Requires actual RX rate of 20 MS/s");
            if (wifi_receive_mode)
                ImGui::TextDisabled("DSSS/CCK rates (1, 2, 5.5, 11 Mb/s) are unsupported");


            if (const auto issue = usrp_device->GetRxError(); !issue.empty())
                ImGui::TextWrapped("RX: %s", issue.c_str());
            if (rx::canStart(state))
            {
                if (ImGui::Button("Start stream") && usrp_device->StartStream(wifi_receive_mode))
                {
                    usrp_spectrum_.clear();
                    ResetSpectrumAveraging();
                }
            }
            else if (state == rx::State::Stopping)
                ImGui::TextDisabled("Stopping RX...");
            else if (streaming)
            {
                if (spectrum)
                {
                    auto freq = usrp_device->GetFrequency() * 1e6;
                    auto fd = usrp_device->GetSamplingRate() * 1e6;
                    const double max_spectrum_display_width_khz = fd / 2e3;
                    if (spectrum_display_width_khz < 0.0 || spectrum_display_width_khz > max_spectrum_display_width_khz)
                        spectrum_display_width_khz = max_spectrum_display_width_khz;
                    ImGui::Text("Im streaming");
                    ImGui::Checkbox("Marker To Peak", &enable_marker);
                    ImGui::Checkbox("Average spectrum over time", &average_spectrum_enabled);
                    ImGui::BeginDisabled(!average_spectrum_enabled);
                    if (ImGui::SliderFloat("Averaging time, s", &average_time_seconds, 0.1f, 30.0f, "%.1f"))
                        ResetSpectrumAveraging();
                    ImGui::EndDisabled();

                    ImGui::SeparatorText("IQ recording");
                    ImGui::SliderFloat("Recording time, s", &recording_time_seconds, 0.1f, 10.0f, "%.1f");
                    ImGui::BeginDisabled(usrp_device->IsRecording());
                    if (ImGui::Button("Record raw IQ"))
                        usrp_device->StartRecording(recording_time_seconds);
                    ImGui::EndDisabled();
                    if (usrp_device->IsRecording())
                        ImGui::Text("Recording raw IQ...");
                    else if (!usrp_device->GetLastRecordingBasePath().empty())
                        ImGui::Text("Last recording: %s", usrp_device->GetLastRecordingBasePath().string().c_str());
                    if (usrp_device->TakeSpectrumFrame(usrp_spectrum_))
                    {
                        data_sequence.fetch_add(1, std::memory_order_relaxed);
                        UpdateSpectrumAveraging(usrp_spectrum_, fd);
                    }

                    ImGui::Checkbox("Low Frequency Spectrum", &enable_low_frequency_spectrum);
                    // Отрисовка спектра
                    ImGui::Begin("Spectrum Plot");
                        //const double spectrum_display_width_min_khz = 0.0;
                        //ImGui::SliderScalar(
                        //    "Spectrum display half-width, kHz",
                        //    ImGuiDataType_Double,
                        //    &spectrum_display_width_khz,
                        //    &spectrum_display_width_min_khz,
                        //    &max_spectrum_display_width_khz,
                        //    "%.1f"
                        //);
                        if (usrp_spectrum_.empty())
                            ImGui::TextDisabled("Waiting for the first FFT frame");
                        else
                            FFTPlot(GetSpectrumForPlot(usrp_spectrum_), freq, fd, enable_low_frequency_spectrum, current_rx_gain, enable_marker);
                    ImGui::End();

                }

                if (ImGui::Button("Stop stream"))
                    usrp_device->StopStream();

                if (!wifi.recent.empty())
                {
                    const auto& last = wifi.recent.back();
                    ImGui::Text("Latest L-STF score %.3f; coarse CFO %.1f Hz", last.correlation, last.cfo_hz);
                }
                ImGui::Text("L-LTF confirmed: %llu; rejected: %llu",
                    static_cast<unsigned long long>(wifi.synchronized_packets),
                    static_cast<unsigned long long>(wifi.rejected_candidates));
                if (!wifi.recent_sync.empty())
                {
                    const auto& sync = wifi.recent_sync.back();
                    ImGui::Text("LTF1: %llu; inferred start: %llu; total CFO: %.1f Hz",
                        static_cast<unsigned long long>(sync.ltf_first_index),
                        static_cast<unsigned long long>(sync.packet_start_index), sync.total_cfo_hz);
                    if (sync.lsig_result.valid)
                        ImGui::Text("L-SIG: %u Mb/s, LENGTH %u (%s)", sync.lsig_result.rate_mbps,
                            sync.lsig_result.length_bytes, sync.lsig_result.channel_parameters.c_str());
                    else
                        ImGui::Text("L-SIG: %s", sync.lsig_result.error.c_str());
                }
                if (!wifi.recent_ht.empty())
                {
                    const auto& event = wifi.recent_ht.back();
                    const auto& signal = event.signal;
                    if (signal.valid)
                        ImGui::Text("HT-SIG at LTF1 %llu: MCS %u, %u MHz, LENGTH %u",
                            static_cast<unsigned long long>(event.ltf_first_index),
                            signal.mcs, signal.cbw40 ? 40u : 20u, signal.length_bytes);
                    else
                        ImGui::Text("HT-SIG at LTF1 %llu: %s",
                            static_cast<unsigned long long>(event.ltf_first_index), signal.error.c_str());
                }
            }

            ShowWiFiScan(scan);
            showWifiDiagnostics(*usrp_device, scan, wifi, wifi_diagnostic_channel_);
            if (wifi_receive_mode || scan.progress.active || wifi.enabled || !wifi.recent_frames.empty() || !wifi.error.empty())
                showWifiFrames(wifi);
        }
    }
    ImGui::End();
}

void Application::ShowESPReceiverInterface()
{
    ImGui::Begin("ESP_SDR interface");
    if (esp_receiver)
    {
        ImGui::Text("ESP-SDR Receiver controls");
        if (!esp_receiver->isConnected())
        {
            if (ImGui::Button("Connect to ESP-SDR"))
            {
                if (!esp_receiver->connect("COM4"))
                    std::cout << esp_receiver->lastError() << std::endl;
                esp_selected_sample_rate_index = esp_receiver->getSampleRate();
            }
        }
        else
        {
            // Выбор центральной частоты 
            static int old_frequency = esp_current_frequency;
            ImGui::SliderInt("Frequency, MHz:", &old_frequency, 100, 6000);
            changeWithMouseWheel(old_frequency, 1.0);

            // Выбор ширины полосы
            static int old_bandwidth = esp_current_bandwidth;
            ImGui::SliderInt("Bandwidth, MHz:", &old_bandwidth, 11, 48);
            changeWithMouseWheel(old_bandwidth, 1.0);

            // Выбор коэффициента усиления
            static int old_gain = esp_current_gain;
            ImGui::SliderInt("Gain, dB:", &old_gain, 0, 81);
            changeWithMouseWheel(old_gain, 1.0);

            static int old_regime = esp_current_regime;
            static int option = 0;
            ImGui::RadioButton("FFT", &option, 0);
            ImGui::RadioButton("Image", &option, 1);
            if (option == 0)
                old_regime = 0;
            else
                old_regime = 1;

            if ((static_cast<uint32_t>(old_bandwidth) != esp_current_bandwidth) ||
                (static_cast<uint32_t>(old_frequency)!=esp_current_frequency) ||
                (static_cast<uint32_t>(old_gain) != esp_current_gain) ||
                old_regime != esp_current_regime
                )
            {
                ResetSpectrumAveraging();
                bool was_streaming = esp_receiver->isStreaming();
                if (was_streaming)
                {
                    EspStopStream();
                }

                esp_current_bandwidth = static_cast<uint32_t>(old_bandwidth);
                esp_receiver->setBandwidth(esp_current_bandwidth);
                esp_current_frequency = static_cast<uint32_t>(old_frequency);
                esp_receiver->setFrequency(esp_current_frequency);
                esp_current_gain = static_cast<uint32_t>(old_gain);
                esp_receiver->setManualGain(esp_current_gain);
                esp_current_regime = old_regime;

                if (was_streaming)
                {
                    EspStartStream();
                }
            }
            // Усреднение спектра
            ImGui::Checkbox("Average spectrum over time", &average_spectrum_enabled);
            // Выбор частоты дискретизации

            if (ImGui::BeginCombo("Sampling rate", esp_sampling_rates_MHz[esp_selected_sample_rate_index].c_str()))
            {
                for (int i = 0; i < static_cast<int>(esp_sampling_rates_MHz.size()); ++i)
                {
                    const bool is_selected = (esp_selected_sample_rate_index == i);
                    if (ImGui::Selectable(esp_sampling_rates_MHz[i].c_str(), is_selected))
                    {
                        esp_selected_sample_rate_index = i;
                        esp_receiver->setSampleRate(esp_sampling_rates[esp_selected_sample_rate_index]);
                        ResetSpectrumAveraging();
                    }
                    if (is_selected)
                        ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
            
            if (!esp_receiver->isStreaming())
            {
                std::string esp_sdr_info = esp_receiver->getInfo();
                ImGui::Text(esp_sdr_info.c_str());

                std::string esp_sdr_limits = esp_receiver->getLimits();
                ImGui::Text("\n");
                ImGui::Text(esp_sdr_limits.c_str());

                if (ImGui::Button("Start stream"))
                {
                    EspStartStream();
                }
            }
            else
            {
                uint32_t fd_index = esp_receiver->getSampleRate();
                double fd = esp_receiver->sampleRate(fd_index);
                double f_c_hz = esp_current_frequency * 1e6;
                UpdateSpectrumAveraging(local_data, fd);
                ImGui::Begin("Spectrum Plot");
                
                FFTPlot(GetSpectrumForPlot(local_data), f_c_hz, fd, false, 0.0, false);
                ImGui::End();

                if (ImGui::Button("Stop stream"))
                {
                    EspStopStream();
                }

                // Отображение картинки
                ImGui::Begin("Real Time Image");
                try
                {
                    if (esp_current_regime == 1)
                    {
                        if (is_texture_ready.load())
                        {
                            real_time_texture_id = CreateTextureFromCVMat(local_image, 2200, 1125);
                            
                            is_texture_ready.store(false);
                        }
                        ImVec2 size = ImGui::GetContentRegionAvail();
                        ImGui::Image((ImTextureID)(intptr_t)real_time_texture_id, size);
                    }
                }
                catch (std::exception& e)
                {
                    std::cout << e.what() << "\n";
                }
                ImGui::End();
            }

            if (ImGui::Button("Disconnect ESP-SDR"))
            {
                esp_receiver->disconnect();
            }
        }
                
    }
    ImGui::End();
}

void Application::EspStopStream()
{
    esp_receiver->stopStream();
    for (auto& thread : app_threads)
    {
        if (thread.joinable())
            thread.join();
    }
}

void Application::EspStartStream()
{
    esp_receiver->startStream();
    app_threads.push_back(std::jthread{ &Application::GetAndRenderESPData, this });
}

void Application::CreateUSRPDevice()
{
    bool connected = false;
    try
    {
        usrp_device = std::make_unique<USRPDevice>(connected);
    }
    catch (const std::exception& e)
    {
        std::cerr << "[RX] USRP initialization failed: " << e.what() << '\n';
    }
    usrp_device_exists.store(connected);
    usrp_connecting_.store(false);
}

void Application::GetAndRenderESPData()
{
    if (esp_current_regime == 0)
    {
        std::jthread jth(&EspSdrReceiver::StreamIQData, esp_receiver.get(), std::ref(temp_data), std::ref(is_data_ready), std::ref(receiver_mutex));
        while (esp_receiver->isStreaming())
        {
            std::lock_guard lock(receiver_mutex);
            if (is_data_ready.load())
            {
                local_data = temp_data;
                data_sequence.fetch_add(1, std::memory_order_relaxed);
                is_data_ready.store(false);
            }
        }
    }
    else if (esp_current_regime == 1)
    {
        std::jthread jth(&EspSdrReceiver::StreamImages, esp_receiver.get(), std::ref(tmp_image), std::ref(is_image_ready), std::ref(receiver_mutex));
        while (esp_receiver->isStreaming())
        {
            std::lock_guard lock(receiver_mutex);
            if (is_image_ready.load())
            {
                local_image = tmp_image;
                is_texture_ready.store(true);
                data_sequence.fetch_add(1, std::memory_order_relaxed);
                is_image_ready.store(false);
            }
        }
    }
}

void Application::ResetSpectrumAveraging()
{
    average_history.clear();
    std::fill(average_sum.begin(), average_sum.end(), 0.0f);
    std::fill(averaged_data.begin(), averaged_data.end(), 0.0f);
    last_averaged_sequence = data_sequence.load(std::memory_order_relaxed);
}

void Application::UpdateSpectrumAveraging(const std::vector<float>& spectrum, double sampling_rate_hz)
{
    const uint64_t sequence = data_sequence.load(std::memory_order_relaxed);
    if (!average_spectrum_enabled || sequence == last_averaged_sequence || spectrum.empty())
        return;

    if (average_sum.size() != spectrum.size())
    {
        average_sum.assign(spectrum.size(), 0.0f);
        averaged_data.assign(spectrum.size(), 0.0f);
        average_history.clear();
    }

    const double block_duration_seconds = static_cast<double>(spectrum.size()) / sampling_rate_hz;
    const size_t max_blocks = std::max<size_t>(1, static_cast<size_t>(std::ceil(average_time_seconds / block_duration_seconds)));

    average_history.push_back(spectrum);
    for (size_t i = 0; i < spectrum.size(); ++i)
        average_sum[i] += spectrum[i];

    while (average_history.size() > max_blocks)
    {
        const auto& oldest = average_history.front();
        for (size_t i = 0; i < oldest.size(); ++i)
            average_sum[i] -= oldest[i];
        average_history.pop_front();
    }

    const float scale = 1.0f / static_cast<float>(average_history.size());
    for (size_t i = 0; i < average_sum.size(); ++i)
        averaged_data[i] = average_sum[i] * scale;

    last_averaged_sequence = sequence;
}

const std::vector<float>& Application::GetSpectrumForPlot(const std::vector<float>& spectrum) const
{
    return average_spectrum_enabled && !average_history.empty() ? averaged_data : spectrum;
}

GLuint Application::CreateTextureFromCVMat(cv::Mat& texture, const int hor, const int ver)
{
   
 //   if (texture.ptr() != nullptr)
    
       // if (real_time_texture_id == GL_INVALID_VALUE || real_time_texture_id == current_texture)
       // if (real_time_texture_id == GL_INVALID_VALUE )
        GLuint textureID = (real_time_texture_id == GL_INVALID_VALUE) ? 0 : real_time_texture_id;
        if (real_time_texture_id != textureID)
            glGenTextures(1, &textureID);

        glBindTexture(GL_TEXTURE_2D, textureID);

        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

        glPixelStorei(GL_UNPACK_ALIGNMENT, (texture.step & 3) ? 1 : 4);
        GLenum inputFormat = GL_RGB;
        if (texture.channels() == 1)
        {
            inputFormat = GL_RED;
        }
        else if (texture.channels() == 4)
        {
            inputFormat = GL_RGBA;
        }
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, texture.cols, texture.rows, 0, inputFormat, GL_UNSIGNED_BYTE, texture.ptr());

        glBindTexture(GL_TEXTURE_2D, 0);
        // Установка параметров фильтрации текстуры
        
    
  //  else
    {
        // Обработка ошибки изображения
       /* std::string message = "Error during texture creation";
        throw std::runtime_error(message);
        real_time_texture_id = GL_INVALID_VALUE;
        return;*/
    }
    return textureID;
}

void Application::Run()
{
    bool docking_interface = true;
    bool show_demo_window = false;
    bool show_another_window = false;
    ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
    ImGuiIO& current_io = ImGui::GetIO();
    current_io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    while (!glfwWindowShouldClose(window))
    {

        // Poll and handle events (inputs, window resize, etc.)
        // You can read the io.WantCaptureMouse, io.WantCaptureKeyboard flags to tell if dear imgui wants to use your inputs.
        // - When io.WantCaptureMouse is true, do not dispatch mouse input data to your main application, or clear/overwrite your copy of the mouse data.
        // - When io.WantCaptureKeyboard is true, do not dispatch keyboard input data to your main application, or clear/overwrite your copy of the keyboard data.
        // Generally you may always pass all inputs to dear imgui, and hide them from your application based on those two flags.
        glfwPollEvents();
        if (glfwGetWindowAttrib(window, GLFW_ICONIFIED) != 0)
        {
            ImGui_ImplGlfw_Sleep(10);
            continue;
        }

        // Start the Dear ImGui frame
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        ImGui::DockSpaceOverViewport();
        // 1. Show the big demo window (Most of the sample code is in ImGui::ShowDemoWindow()! You can browse its code to learn more about Dear ImGui!).
        if (show_demo_window)
            ImGui::ShowDemoWindow(&show_demo_window);

        // 3. Show another simple window.
        if (show_another_window)
        {
            ShowPlot();
        }
        ShowESPReceiverInterface();
        ShowUSRPInterface();
        // Rendering
        ImGui::Render();
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w, clear_color.z * clear_color.w, clear_color.w);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        // Update and Render additional Platform Windows
        // (Platform functions may change the current OpenGL context, so we save/restore it to make it easier to paste this code elsewhere.
        //  For this specific demo app we could also call glfwMakeContextCurrent(window) directly)
        if (io.ConfigFlags & ImGuiConfigFlags_ViewportsEnable)
        {
            GLFWwindow* backup_current_context = glfwGetCurrentContext();
            ImGui::UpdatePlatformWindows();
            ImGui::RenderPlatformWindowsDefault();
            glfwMakeContextCurrent(backup_current_context);
        }

        glfwSwapBuffers(window);
    }
}


Application::~Application()
{
    if (usrp_connect_thread_.joinable())
        usrp_connect_thread_.join();
    if (usrp_device)
        usrp_device->StopStream();

    // Cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();
}

void Application::ESPShowRealTimeImage()
{
    
    // Если никакой текстуры не создано, то отображаем заглушку
  /*  auto esp_texture_id = esp_receiver->image_processor_->get_texture_id();
    if (esp_texture_id == GL_INVALID_VALUE)
        return;
    if (!is_image_ready.load())
    {
        std::lock_guard lock(texture_mutex);
        CreateTextureFromCVMat(local_image, 2200, 1125);
        esp_receiver->image_processor_->set_creation_condition();
    }*/
    
    
}

