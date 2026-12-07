#include "ProtectionTestUI.h"
#include "USRPDevice.h"
#include "imgui/imgui.h"
#include "imgui/implot.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
using namespace protection;
using namespace std::chrono_literals;

const char* conditionName(Condition condition)
{
    return condition == Condition::Baseline ? "Baseline" : "Protection Active";
}

auto& dataset(Experiment& experiment, Condition condition)
{
    return condition == Condition::Baseline ? experiment.baseline : experiment.active;
}

const Plan* lockedPlan(const Experiment& experiment)
{
    const auto& reference = experiment.baseline ? experiment.baseline : experiment.active;
    return reference ? &reference->plan : nullptr;
}

bool editText(const char* label, std::string& value, bool multiline = false)
{
    const auto resize = [](ImGuiInputTextCallbackData* data) -> int {
        auto& value = *static_cast<std::string*>(data->UserData);
        value.resize(data->BufTextLen);
        data->Buf = value.data();
        return 0;
    };
    constexpr auto flags = ImGuiInputTextFlags_CallbackResize;
    return multiline ? ImGui::InputTextMultiline(label, value.data(), value.capacity() + 1, ImVec2(-1, 64),
                                                flags, resize, &value)
                     : ImGui::InputText(label, value.data(), value.capacity() + 1, flags, resize, &value);
}

std::string displayPath(const std::filesystem::path& path)
{
    const auto utf8 = path.u8string();
    return {utf8.begin(), utf8.end()};
}

std::string channelName(const wifi::Channel& channel)
{
    return std::string(wifi::bandName(channel.band)) + " GHz / " + std::to_string(channel.number);
}

void selectChannel(const char* label, std::span<const wifi::Channel> channels, int& selected)
{
    selected = std::clamp(selected, 0, static_cast<int>(channels.size()) - 1);
    if (ImGui::BeginCombo(label, channelName(channels[selected]).c_str()))
    {
        for (int i = 0; i < static_cast<int>(channels.size()); ++i)
            if (ImGui::Selectable(channelName(channels[i]).c_str(), selected == i))
                selected = i;
        ImGui::EndCombo();
    }
}

void showObservations(Experiment& experiment)
{
    if (!ImGui::CollapsingHeader("External observations"))
        return;
    editText("SSID", experiment.ssid);
    editText("Expected BSSID", experiment.bssid);
    editText("External antenna", experiment.antenna);
    editText("Antenna placement", experiment.placement);
    constexpr const char* answers[] = {"Unrecorded", "No", "Yes"};
    for (const auto condition : {Condition::Baseline, Condition::Active})
    {
        const char* name = conditionName(condition);
        ImGui::PushID(name);
        ImGui::SeparatorText(name);
        auto& observation = condition == Condition::Baseline ? experiment.baseline_observations : experiment.active_observations;
        const auto edit = [&](const char* label, Observation& value) {
            int selected = static_cast<int>(value);
            if (ImGui::Combo(label, &selected, answers, IM_ARRAYSIZE(answers)))
                value = static_cast<Observation>(selected);
        };
        edit("Network appeared in Windows", observation.appeared);
        edit("Client associated", observation.associated);
        edit("Communication succeeded", observation.communicated);
        editText("Notes", observation.notes, true);
        ImGui::PopID();
    }
}

void showCapture(const Capture* capture, const wifi::Channel& channel, const Dwell* primary, Condition condition)
{
    ImGui::PushID(conditionName(condition));
    if (capture)
    {
        const auto attempts = attemptCount(*capture, channel);
        ImGui::Text("%s  |  %zu attempts", conditionName(condition), attempts);
        if (capture->outcome != Outcome::Completed || !capture->issue.empty())
        {
            const char* status = capture->outcome == Outcome::Cancelled ? "Cancelled" :
                                 capture->outcome == Outcome::Failed ? "Failed" : "Capture issue";
            ImGui::TextWrapped("%s  %s", status, capture->issue.c_str());
        }
        if (primary)
        {
            if (primary->rx.settings.rate_hz > 0)
                ImGui::Text("%.6f MHz  |  %.6f MS/s  |  %.1f dB  |  RX %u %s",
                    primary->rx.settings.frequency_hz / 1e6, primary->rx.settings.rate_hz / 1e6,
                    primary->rx.settings.rx_gain_db, primary->path.channel, primary->path.antenna.c_str());
            const auto validity = primary->rx.validity;
            if (validity.has(rx::Flag::Partial) || validity.has(rx::Flag::PossibleClipping))
                ImGui::TextColored(ImVec4(1, .65f, .2f, 1), "Reduced reliability  |  %s",
                    validity.has(rx::Flag::Partial) && validity.has(rx::Flag::PossibleClipping)
                    ? "Incomplete acquisition with possible clipping"
                    : validity.has(rx::Flag::Partial) ? "Incomplete acquisition" : "Possible digital clipping");
            const auto flag_text = flags(validity);
            if (!flag_text.empty()) ImGui::TextWrapped("Flags  %s", flag_text.c_str());
            if (primary->inventory_limited) ImGui::TextWrapped("The MAC inventory reached its limit. Unique TA and RA are lower bounds.");
            if (ImGui::TreeNode("Acquisition attempts"))
            {
                size_t i = 0;
                for (const auto& dwell : capture->attempts)
                    if (dwell.channel == channel)
                    {
                        ImGui::TextWrapped("%zu%s  |  %llu / %llu IQ  |  %.3f s of valid IQ  |  %s  %s",
                            ++i, &dwell == primary ? " (shown)" : "",
                            static_cast<unsigned long long>(dwell.rx.reception.received),
                            static_cast<unsigned long long>(dwell.rx.reception.expected), dwell.validSeconds(),
                            flags(dwell.rx.validity).c_str(), dwell.issue.c_str());
                    }
                ImGui::TreePop();
            }
        }
        else ImGui::TextDisabled("No acquisition for this channel");
    }
    else ImGui::TextDisabled("%s has not been recorded", conditionName(condition));
    ImGui::PopID();
}

void formatValue(std::optional<double> value, const MetricLabel& metric, bool delta = false)
{
    if (value)
    {
        const std::string_view unit = metric.unit;
        const auto displayed_unit = !delta ? unit : unit == "%" ? std::string_view("pp") : differenceUnit(unit);
        const bool integral = unit == "events" || unit == "samples" || unit == "windows" || unit == "addresses" ||
                              unit == "PPDUs" || unit == "MPDUs" || unit == "PSDUs";
        ImGui::Text(integral ? (delta ? "%+.0f %s" : "%.0f %s") : (delta ? "%+.6g %s" : "%.6g %s"),
                    *value, displayed_unit.data());
    }
    else ImGui::TextDisabled("N/A");
}

void showTable(const Dwell* baseline, const Dwell* active, int threshold, bool compatible)
{
    const auto table_flags = ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY |
                             ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchProp;
    if (!ImGui::BeginTable("Protection measures", 4, table_flags, ImVec2(0, 390)))
        return;
    ImGui::TableSetupColumn("Metric");
    ImGui::TableSetupColumn("Baseline");
    ImGui::TableSetupColumn("Protection Active");
    ImGui::TableSetupColumn("Difference");
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableHeadersRow();
    for (size_t i = 0; i < std::size(metrics); ++i)
    {
        const auto row = compare(baseline, active, static_cast<Metric>(i), threshold, compatible);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted(metrics[i].name);
        ImGui::TableSetColumnIndex(1);
        formatValue(row.baseline, metrics[i]);
        ImGui::TableSetColumnIndex(2);
        formatValue(row.active, metrics[i]);
        ImGui::TableSetColumnIndex(3);
        formatValue(row.difference, metrics[i], true);
        if (row.relative_percent)
        {
            ImGui::SameLine();
            ImGui::Text("(%+.3g%%)", *row.relative_percent);
        }
    }
    ImGui::EndTable();
}

struct PlotChannels
{
    std::vector<double> x;
    std::vector<const Dwell*> baseline, active;
    std::vector<std::string> names;
    std::vector<const char*> ticks;
    std::vector<bool> compatible;
};

constexpr double missing = std::numeric_limits<double>::quiet_NaN();

void plotLine(const char* name, std::span<const double> x, std::span<const double> y)
{
    ImPlotSpec style;
    style.Marker = ImPlotMarker_Circle;
    style.MarkerSize = 3;
    ImPlot::PlotLine(name, x.data(), y.data(), static_cast<int>(x.size()), style);
}

void channelPlot(const char* title, const char* y_unit, const PlotChannels& channels,
                 std::span<const Metric> metrics, int threshold, bool delta = false)
{
    if (!ImPlot::BeginPlot(title, ImVec2(-1, 235)))
        return;
    ImPlot::SetupAxes("Channel", y_unit, ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
    ImPlot::SetupAxisTicks(ImAxis_X1, channels.x.data(), static_cast<int>(channels.x.size()), channels.ticks.data());
    for (const auto metric : metrics)
    {
        std::vector<double> b, a, differences;
        for (size_t i = 0; i < channels.x.size(); ++i)
        {
            const auto row = compare(channels.baseline[i], channels.active[i], metric, threshold, channels.compatible[i]);
            b.push_back(row.baseline.value_or(missing));
            a.push_back(row.active.value_or(missing));
            differences.push_back(row.difference.value_or(missing));
        }
        const std::string name = label(metric).name;
        if (delta)
            plotLine(name.c_str(), channels.x, differences);
        else
        {
            plotLine(("Baseline / " + name).c_str(), channels.x, b);
            plotLine(("Active / " + name).c_str(), channels.x, a);
        }
    }
    ImPlot::EndPlot();
}

void showFunnel(const Dwell* baseline, const Dwell* active)
{
    constexpr const char* names[] = {"L-STF", "L-LTF", "L-SIG", "DATA", "PSDU", "Verified MPDU"};
    constexpr double x[] = {0, 1, 2, 3, 4, 5};
    constexpr Metric stages[] = {Metric::Lstf, Metric::Lltf, Metric::Lsig, Metric::DataAttempts, Metric::Psdus, Metric::Verified};
    if (ImPlot::BeginPlot("PHY and MAC decoding funnel", ImVec2(-1, 280)))
    {
        ImPlot::SetupAxes(nullptr, "Observed events / s", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisTicks(ImAxis_X1, x, IM_ARRAYSIZE(x), names);
        for (const auto condition : {Condition::Baseline, Condition::Active})
        {
            const auto* dwell = condition == Condition::Baseline ? baseline : active;
            if (!dwell || dwell->validSeconds() <= 0)
                continue;
            double bars[IM_ARRAYSIZE(stages)];
            for (size_t i = 0; i < std::size(stages); ++i)
                bars[i] = value(dwell, stages[i], 0).value_or(0) / dwell->validSeconds();
            ImPlot::PlotBars(conditionName(condition), bars, IM_ARRAYSIZE(bars), 0.35,
                condition == Condition::Baseline ? -0.18 : 0.18);
        }
        ImPlot::EndPlot();
    }
    ImGui::TextWrapped("Rates use valid IQ time. A PPDU can contain multiple MPDUs.");
}

void showSeries(const Dwell* baseline, const Dwell* active)
{
    if (ImPlot::BeginPlot("Fixed-channel window median", ImVec2(-1, 235)))
    {
        ImPlot::SetupAxes("Seconds from burst start", "Power (dBFS-like)");
        for (const auto condition : {Condition::Baseline, Condition::Active})
        {
            const auto* dwell = condition == Condition::Baseline ? baseline : active;
            if (!dwell || dwell->series.empty()) continue;
            std::vector<double> x, values;
            for (const auto& bin : dwell->series)
            {
                x.push_back(bin.end_s);
                values.push_back(wifi::powerDbfs(bin.power.p50.value_or(0)).value_or(missing));
            }
            plotLine(conditionName(condition), x, values);
        }
        ImPlot::EndPlot();
    }
    if (ImPlot::BeginPlot("Fixed-channel decoding", ImVec2(-1, 235)))
    {
        ImPlot::SetupAxes("Seconds from burst start", "Observed events / s");
        for (const auto condition : {Condition::Baseline, Condition::Active})
        {
            const auto* dwell = condition == Condition::Baseline ? baseline : active;
            if (!dwell || dwell->series.empty() || dwell->rx.settings.rate_hz <= 0) continue;
            std::vector<double> x, lltf, verified;
            for (const auto& bin : dwell->series)
            {
                x.push_back(bin.end_s);
                const auto valid_time = bin.received / dwell->rx.settings.rate_hz;
                lltf.push_back(rate(bin.phy.lltf_confirmed, valid_time).value_or(missing));
                verified.push_back(rate(bin.phy.verifiedMpdus(), valid_time).value_or(missing));
            }
            const std::string name = conditionName(condition);
            plotLine((name + " / L-LTF").c_str(), x, lltf);
            plotLine((name + " / Verified MPDUs").c_str(), x, verified);
        }
        ImPlot::EndPlot();
    }
}
}

void ProtectionTestUI::poll()
{
    if (capture_.valid() && capture_.wait_for(0s) == std::future_status::ready)
    {
        try
        {
            auto capture = std::make_shared<const Capture>(capture_.get());
            const auto outcome = capture->outcome;
            auto& current = dataset(experiment_, *recording_);
            capture_status_ = conditionName(*recording_);
            capture_status_ += outcome == Outcome::Completed ? " captured" :
                               outcome == Outcome::Cancelled ? " stopped" : " failed";
            if (current && capture->attempts.empty())
            {
                capture_status_ += ". Previous recording kept.";
                if (!capture->issue.empty()) capture_status_ += " " + capture->issue;
            }
            else current = std::move(capture);
        }
        catch (const std::future_error&)
        {
            capture_status_ = "Recording cancelled before acquisition began";
        }
        catch (const std::exception& e) { capture_status_ = e.what(); }
        recording_.reset();
    }
    if (file_job_.valid() && file_job_.wait_for(0s) == std::future_status::ready)
    {
        try
        {
            auto result = file_job_.get();
            if (result.loaded)
            {
                experiment_ = std::move(*result.loaded);
                capture_status_.clear();
                show_results_ = true;
                result_channel_ = 0;
            }
            if (!result.path.empty()) location_ = displayPath(result.path);
            file_status_ = result.message;
        }
        catch (const std::exception& e) { file_status_ = e.what(); }
    }
}

void ProtectionTestUI::record(USRPDevice& device, Condition condition)
{
    try
    {
        Plan plan;
        if (const auto* locked = lockedPlan(experiment_))
            plan = *locked;
        else
        {
            const auto band = band_ == 0 ? wifi::Band::GHz24 : wifi::Band::GHz5;
            plan.mode = static_cast<Mode>(mode_);
            plan.channels = plan.mode == Mode::FixedChannel ?
                std::vector<wifi::Channel>{wifi::defaultScanChannels(band).at(fixed_channel_)} : wifi::loadScanChannels(band);
            constexpr unsigned durations[] = {5000, 10000, 30000};
            if (plan.mode == Mode::FixedChannel) plan.duration_ms = durations[duration_];
            plan.quality = device.GetWiFiQualitySettings();
            plan.gain_db = device.GetRXGain();
        }
        capture_ = device.StartProtectionCapture(std::move(plan));
        if (capture_.valid())
        {
            recording_ = condition;
            capture_status_ = std::string("Recording ") + conditionName(condition);
        }
        else capture_status_ = "The receiver is busy or could not start";
    }
    catch (const std::exception& e) { capture_status_ = e.what(); }
}

void ProtectionTestUI::show(USRPDevice* device)
{
    poll();
    ImGui::SetNextWindowSize(ImVec2(950, 750), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Protection Test"))
    {
        ImGui::End();
        return;
    }

    const bool busy = recording_ || file_job_.valid();
    const auto* locked = lockedPlan(experiment_);
    ImGui::BeginDisabled(busy);
    editText("Experiment name", experiment_.name);
    if (ImGui::Button("New Experiment")) ImGui::OpenPopup("Start new experiment");
    if (ImGui::BeginPopupModal("Start new experiment", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ImGui::TextWrapped("Start an empty experiment? Save the current experiment first to keep it on disk.");
        if (ImGui::Button("Start new"))
        {
            experiment_ = {};
            locked = nullptr;
            show_results_ = false;
            capture_status_.clear();
            file_status_.clear();
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (locked)
    {
        const bool fixed = locked->mode == Mode::FixedChannel;
        ImGui::Text("%s GHz  |  %s  |  %zu channels  |  %.3g s per channel  |  %.1f dB requested gain",
            wifi::bandName(locked->channels.front().band).data(), fixed ? "Fixed channel" : "Channel scan",
            locked->channels.size(), locked->duration_ms / 1000.0, locked->gain_db);
        if (fixed) ImGui::TextUnformatted(channelName(locked->channels.front()).c_str());
    }
    else
    {
        constexpr const char* bands[] = {"2.4 GHz", "5 GHz"};
        constexpr const char* modes[] = {"Channel scan", "Fixed channel"};
        if (ImGui::Combo("Frequency band", &band_, bands, IM_ARRAYSIZE(bands))) fixed_channel_ = 0;
        ImGui::Combo("Measurement mode", &mode_, modes, IM_ARRAYSIZE(modes));
        if (mode_ == static_cast<int>(Mode::FixedChannel))
        {
            selectChannel("Fixed channel", wifi::defaultScanChannels(band_ == 0 ? wifi::Band::GHz24 : wifi::Band::GHz5),
                          fixed_channel_);
            constexpr const char* durations[] = {"5 s", "10 s", "30 s"};
            ImGui::Combo("Measurement duration", &duration_, durations, IM_ARRAYSIZE(durations));
        }
        else ImGui::TextDisabled("500 ms per channel");
    }

    float threshold = experiment_.threshold_step / 2.0f;
    if (ImGui::InputFloat("Energy threshold (dBFS-like)", &threshold, 0.5f, 5, "%.1f") && std::isfinite(threshold))
        experiment_.threshold_step = thresholdStep(threshold);
    if (experiment_.baseline && ImGui::TreeNode("Derive threshold from Baseline"))
    {
        auto& baseline = *experiment_.baseline;
        int reference = result_channel_;
        selectChannel("Reference channel", baseline.plan.channels, reference);
        result_channel_ = reference;
        ImGui::InputFloat("Offset above P10 (dB)", &baseline_offset_db_, 0.5f, 5, "%.1f");
        const auto p10 = value(primaryDwell(baseline, baseline.plan.channels[reference]), Metric::P10, 0);
        ImGui::BeginDisabled(!p10 || !std::isfinite(baseline_offset_db_));
        if (ImGui::Button("Use Baseline P10 + offset") && p10)
            experiment_.threshold_step = thresholdStep(*p10 + baseline_offset_db_);
        ImGui::EndDisabled();
        if (!p10) ImGui::TextDisabled("Baseline P10 is unavailable for this channel");
        ImGui::TreePop();
    }

    const auto state = device ? device->GetRxState() : rx::State::Idle;
    ImGui::BeginDisabled(!device || (state != rx::State::SpectrumReceiving && !rx::canStart(state)));
    for (const auto condition : {Condition::Baseline, Condition::Active})
    {
        if (condition == Condition::Active) ImGui::SameLine();
        if (ImGui::Button(condition == Condition::Baseline ? "Record Baseline" : "Record Protection Active"))
        {
            confirmation_ = condition;
            ImGui::OpenPopup("Confirm condition");
        }
    }
    if (ImGui::BeginPopupModal("Confirm condition", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ImGui::TextUnformatted(confirmation_ == Condition::Baseline ?
            "Confirm the protection system is disabled." : "Confirm the protection system is enabled.");
        if (dataset(experiment_, confirmation_)) ImGui::TextUnformatted("This recording replaces the stored condition.");
        if (ImGui::Button("Confirm and record") && device)
        {
            record(*device, confirmation_);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();

    if (recording_ && device)
    {
        ImGui::SameLine();
        if (ImGui::Button("Stop Recording")) device->StopWiFiScan();
        const auto scan = device->GetWiFiScanStatus();
        if (scan.progress.active && scan.progress.channel)
            ImGui::Text("Channel %u  |  %u ms  |  %zu / %zu channels complete",
                scan.progress.channel->number, scan.progress.dwell_ms, scan.progress.completed_channels, scan.progress.total_channels);
        else ImGui::TextDisabled("Waiting for UHD RX");
    }
    if (!capture_status_.empty()) ImGui::TextWrapped("%s", capture_status_.c_str());

    ImGui::BeginDisabled(busy);
    const bool has_capture = experiment_.baseline || experiment_.active;
    ImGui::BeginDisabled(!has_capture);
    if (ImGui::Button("Compare Results")) show_results_ = true;
    ImGui::EndDisabled();
    showObservations(experiment_);
    editText("Experiment folder or JSON file", location_);
    try
    {
        ImGui::BeginDisabled(!has_capture);
        const bool save = ImGui::Button("Save Experiment");
        ImGui::SameLine();
        const bool csv = ImGui::Button("Export CSV");
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(location_.empty());
        const bool load = ImGui::Button("Load Experiment");
        ImGui::EndDisabled();
        if (save || csv)
        {
            file_status_ = save ? "Saving experiment..." : "Exporting CSV...";
            file_job_ = std::async(std::launch::async, [experiment = experiment_, save] {
                if (save)
                {
                    auto path = saveExperiment("protection_tests", experiment);
                    return FileResult{path, {}, "Saved " + displayPath(path)};
                }
                const auto path = exportCsv("protection_tests", experiment);
                return FileResult{{}, {}, "Exported " + displayPath(path)};
            });
        }
        if (load)
        {
            file_status_ = "Loading experiment...";
            file_job_ = std::async(std::launch::async, [path = std::filesystem::path(std::u8string(location_.begin(), location_.end()))] {
                return FileResult{path, loadExperiment(path), "Loaded " + displayPath(path)};
            });
        }
    }
    catch (const std::exception& e) { file_status_ = e.what(); }
    ImGui::EndDisabled();
    if (!file_status_.empty()) ImGui::TextWrapped("%s", file_status_.c_str());
    if (show_results_ && has_capture) showResults();
    ImGui::End();
}

void ProtectionTestUI::showResults()
{
    const auto* baseline = experiment_.baseline.get();
    const auto* active = experiment_.active.get();
    const auto channels = plannedChannels(experiment_);
    selectChannel("Result channel", channels, result_channel_);
    const auto threshold = experiment_.threshold_step;
    const auto plan_issue = baseline && active ? incompatibility(*baseline, *active) : std::string{};
    if (!plan_issue.empty()) ImGui::TextWrapped("Incompatible captures. %s", plan_issue.c_str());
    ImGui::TextDisabled("All activity values use %.1f dBFS-like", threshold / 2.0);

    const auto& channel = channels[result_channel_];
    const auto* b = baseline ? primaryDwell(*baseline, channel) : nullptr;
    const auto* a = active ? primaryDwell(*active, channel) : nullptr;
    const auto channel_issue = b && a ? incompatibility(*b, *a) : std::string{};
    if (!channel_issue.empty()) ImGui::TextWrapped("Incompatible channel. %s", channel_issue.c_str());
    if (!ImGui::BeginTabBar("Protection Test results")) return;
    if (ImGui::BeginTabItem("Measurements"))
    {
        showCapture(baseline, channel, b, Condition::Baseline);
        showCapture(active, channel, a, Condition::Active);
        showTable(b, a, threshold, plan_issue.empty() && channel_issue.empty());
        ImGui::EndTabItem();
    }
    PlotChannels plot;
    for (const auto& item : channels)
    {
        plot.x.push_back(static_cast<double>(plot.x.size()));
        plot.names.push_back(channels.front().band == channels.back().band ? std::to_string(item.number) : channelName(item));
        const auto* base = baseline ? primaryDwell(*baseline, item) : nullptr;
        const auto* act = active ? primaryDwell(*active, item) : nullptr;
        plot.baseline.push_back(base);
        plot.active.push_back(act);
        plot.compatible.push_back(base && act && plan_issue.empty() && incompatibility(*base, *act).empty());
    }
    for (const auto& name : plot.names) plot.ticks.push_back(name.c_str());
    if (ImGui::BeginTabItem("Power"))
    {
        if (baseline && active && plan_issue.empty() &&
            std::ranges::any_of(plot.compatible, [](bool compatible) { return !compatible; }))
            ImGui::TextDisabled("Power differences require compatible records for both conditions on each channel.");
        constexpr Metric quantiles[] = {Metric::P10, Metric::P50, Metric::P90};
        channelPlot("All-window power by channel", "Power (dBFS-like)", plot, quantiles, threshold);
        channelPlot("Active minus Baseline power", "Difference (dB)", plot, quantiles, threshold, true);
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Activity and frames"))
    {
        constexpr Metric activity[] = {Metric::Activity};
        constexpr Metric verified[] = {Metric::VerifiedRate};
        channelPlot("Digital energy activity", "Valid windows above threshold (%)", plot, activity, threshold);
        channelPlot("Verified MPDUs by channel", "Verified MPDUs / s", plot, verified, threshold);
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("PHY funnel"))
    {
        showFunnel(b, a);
        ImGui::EndTabItem();
    }
    if (((b && !b->series.empty()) || (a && !a->series.empty())) && ImGui::BeginTabItem("Time series"))
    {
        showSeries(b, a);
        ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
}
