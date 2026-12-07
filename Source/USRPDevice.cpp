#include "USRPDevice.h"
#include "SpectrumDisplay.h"
#include <uhd/utils/thread.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace {

using namespace std::chrono_literals;

void issueRxCommand(uhd::rx_streamer& stream, const uhd::stream_cmd_t& command, const char* name,
                    uint64_t generation)
{
    std::osyncstream line(std::clog);
    line << "[RX] UHD " << name << " gen " << generation;
    if (command.stream_now)
        line << " immediate";
    else
        line << " timed at device " << std::fixed << std::setprecision(6) << command.time_spec.get_real_secs() << " s";
    line << '\n';
    line.emit();
    try { stream.issue_stream_cmd(command); }
    catch (const std::exception& e)
    {
        throw rx::TransportError(std::string("UHD ") + name + " gen " + std::to_string(generation) + " | " + e.what());
    }
}

rx::Read readUhd(uhd::rx_streamer& stream, std::span<wifi::Sc16> buffer, double timeout,
                 uhd::rx_metadata_t& metadata)
{
    rx::Read read;
    try { read.count = stream.recv(buffer.data(), buffer.size(), metadata, timeout); }
    catch (const std::exception& e) { throw rx::TransportError(std::string("UHD recv | ") + e.what()); }
    read.out_of_sequence = metadata.out_of_sequence;
    read.end_of_burst = metadata.end_of_burst;
    using Code = uhd::rx_metadata_t;
    switch (metadata.error_code)
    {
    case Code::ERROR_CODE_NONE: break;
    case Code::ERROR_CODE_TIMEOUT: read.error = rx::Error::Timeout; break;
    case Code::ERROR_CODE_OVERFLOW: read.error = rx::Error::Overflow; break;
    default: read.error = rx::Error::Fatal; break;
    }
    if (read.error != rx::Error::None || read.out_of_sequence)
        read.detail = metadata.strerror();
    return read;
}

void drainUhd(uhd::rx_streamer& stream, std::span<wifi::Sc16> scratch)
{
    rx::Statistics drain_stats;
    std::string residual_error;
    rx::drain([&] {
        uhd::rx_metadata_t metadata;
        auto read = readUhd(stream, scratch, 0.02, metadata);
        drain_stats.observe(read);
        if (read.error != rx::Error::Timeout && !read.detail.empty())
            residual_error = read.detail;
        return read;
    });
    if (drain_stats.samples || !residual_error.empty())
        std::osyncstream(std::clog) << "[RX] Drained " << drain_stats.samples << " residual samples | "
            << drain_stats.overflows << " overruns | " << drain_stats.sequence_errors << " sequence errors"
            << (residual_error.empty() ? "" : " | last residual error ") << residual_error << '\n';
}

void finishCommands(rx::StreamCommands& commands, uhd::rx_streamer& stream,
                    std::span<wifi::Sc16> scratch, uint64_t generation)
{
    commands.quiesce([&] {
        // X310 radio_rx_core handles immediate STOP outside the command FIFO.
        // It cancels a timed command that is waiting as well as an active burst.
        uhd::stream_cmd_t stop(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
        stop.stream_now = true;
        issueRxCommand(stream, stop, "STOP_CONTINUOUS", generation);
    }, [&] { drainUhd(stream, scratch); });
}

void logSettings(double frequency, double rate, double gain)
{
    std::osyncstream(std::clog) << std::fixed << std::setprecision(3) << "[RX] Actual "
        << frequency / 1e6 << " MHz | " << rate / 1e6 << " MS/s | " << gain << " dB gain\n";
}

void logSession(rx::State mode, const rx::Statistics& stats)
{
    std::osyncstream out(std::clog);
    out << "[RX] " << rx::name(mode) << " totals | ";
    stats.summary(out);
    out << '\n';
}

class UhdScanReceiver final : public wifi::ScanReceiver
{
public:
    UhdScanReceiver(const uhd::usrp::multi_usrp::sptr& usrp, const uhd::rx_streamer::sptr& stream,
                    rx::StreamCommands& commands, const uint64_t& generation, rx::Statistics& stats,
                    std::optional<double> gain)
        : usrp_(usrp), stream_(stream), commands_(commands), generation_(generation), stats_(stats), gain_(gain) {}

    wifi::RxSettings tune(const wifi::Channel& channel, std::stop_token stop) override
    {
        if (gain_) usrp_->set_rx_gain(*gain_);
        usrp_->set_rx_freq(channel.frequencyHz());
        const auto sensors = usrp_->get_rx_sensor_names();
        const bool has_lo_lock = std::ranges::find(sensors, "lo_locked") != sensors.end();
        if (has_lo_lock)
        {
            const auto deadline = std::chrono::steady_clock::now() + 500ms;
            while (!stop.stop_requested() && !usrp_->get_rx_sensor("lo_locked").to_bool())
            {
                if (std::chrono::steady_clock::now() >= deadline)
                    throw std::runtime_error("RX LO did not lock");
                std::this_thread::sleep_for(10ms);
            }
        }
        const auto settle = std::chrono::steady_clock::now() + (has_lo_lock ? 20ms : 80ms);
        while (!stop.stop_requested() && std::chrono::steady_clock::now() < settle)
            std::this_thread::sleep_for(5ms);
        if (!stop.stop_requested())
            drainUhd(*stream_, discard_);
        const wifi::RxSettings settings{usrp_->get_rx_freq(), usrp_->get_rx_rate(), usrp_->get_rx_gain()};
        logSettings(settings.frequency_hz, settings.rate_hz, settings.rx_gain_db);
        return settings;
    }

    wifi::RxPath rxPath() const override
    {
        // UHD stream_args defaults to RX channel zero, as do the tune calls.
        const auto info = usrp_->get_usrp_rx_info();
        return {0, info.get("rx_antenna", ""), info.get("rx_subdev_spec", ""), info.get("rx_subdev_name", ""),
                info.get("mboard_serial", ""), info.get("rx_serial", "")};
    }

    wifi::ObservationTime startBurst(size_t samples, double rate_hz) override
    {
        constexpr auto lead = 50ms;
        const auto start_tick = usrp_->get_time_now().to_ticks(rate_hz) +
            std::llround(std::chrono::duration<double>(lead).count() * rate_hz);
        start_ = uhd::time_spec_t::from_ticks(start_tick, rate_hz);
        const auto host_start = std::chrono::system_clock::now() + lead;
        progress_.emplace("Wi-Fi burst", generation_);
        target_ = static_cast<int64_t>(samples);
        rate_ = rate_hz;
        uhd::stream_cmd_t command(uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
        command.stream_now = false;
        command.time_spec = start_;
        command.num_samps = samples;
        commands_.begin(rx::StreamCommands::Mode::Finite);
        issueRxCommand(*stream_, command, "NUM_SAMPS_AND_DONE", generation_);
        return host_start;
    }

    wifi::ScanRead receive(std::span<wifi::Sc16> buffer) override
    {
        uhd::rx_metadata_t metadata;
        auto block = readUhd(*stream_, buffer, 0.05, metadata);
        stats_.observe(block);
        wifi::ScanRead read{};
        read.count = block.count;
        read.overrun = block.error == rx::Error::Overflow;
        read.out_of_sequence = block.out_of_sequence;
        read.timeout = block.error == rx::Error::Timeout;
        if (read.count && metadata.has_time_spec)
            read.first_sample = (metadata.time_spec - start_).to_ticks(rate_);
        const bool in_burst = read.first_sample && *read.first_sample < target_ &&
                              *read.first_sample > -static_cast<int64_t>(read.count) && block.payloadUsable();
        read.end_of_burst = block.end_of_burst && in_burst;
        if (read.end_of_burst)
            commands_.finiteEnd();
        if (!in_burst)
            block.count = 0;
        progress_->observe(block);
        return read;
    }

    void stopBurst() override
    {
        finishCommands(commands_, *stream_, discard_, generation_);
    }

private:
    const uhd::usrp::multi_usrp::sptr& usrp_;
    const uhd::rx_streamer::sptr& stream_;
    uhd::time_spec_t start_;
    rx::StreamCommands& commands_;
    const uint64_t& generation_;
    std::optional<rx::ReceiveProgress> progress_;
    int64_t target_ = 0;
    rx::Statistics& stats_;
    std::optional<double> gain_;
    double rate_ = wifi::sample_rate_hz;
    std::vector<wifi::Sc16> discard_ = std::vector<wifi::Sc16>(32768);
};

}

USRPDevice::USRPDevice(bool& success)
    : fft_processor(std::make_unique<RealTimeFFT>(DEFAULT_FFT_SIZE)), requested_fft_size_(DEFAULT_FFT_SIZE)
{
    success = false;
    usrpBuffer.resize(DEFAULT_FFT_SIZE);
    uhd::set_thread_priority_safe(1.0f, true);
    try
    {
        OpenDevice();
        master_clock_rate_ = usrp_device->get_master_clock_rate();
        manual_controls_ = true;
        success = true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[USRP] Error in device initialization: " << e.what() << '\n';
    }
}

USRPDevice::~USRPDevice()
{
    rx_lifecycle_.stopAndJoin();
}

void USRPDevice::OpenDevice()
{
    usrp_device = uhd::usrp::multi_usrp::make(device_address_);
    const auto info = usrp_device->get_usrp_rx_info();
    const auto serial = info.get("mboard_serial", "");
    if (!serial.empty() && serial != "n/a")
        device_address_["serial"] = serial;
    RestoreManualSettings();
    reopen_required_ = false;
}

void USRPDevice::RestoreManualSettings()
{
    usrp_device->set_rx_rate(sample_rate.load());
    usrp_device->set_rx_freq(center_freq.load());
    usrp_device->set_rx_gain(rx_gain.load());
    sample_rate = usrp_device->get_rx_rate();
    center_freq = usrp_device->get_rx_freq();
    rx_gain = usrp_device->get_rx_gain();
    logSettings(center_freq.load(), sample_rate.load(), rx_gain.load());
    restore_settings_ = false;
}

void USRPDevice::AllowManualControls(bool allowed)
{
    // Withdraw access under the same mutex used by tuning and recv. Slow
    // graph teardown/reopen can then run without holding a UI-facing mutex.
    std::lock_guard lock(rx_control_mutex_);
    manual_controls_ = allowed;
}

void USRPDevice::CreateStream(bool scanning)
{
    if (reopen_required_ || !usrp_device)
        ReopenDevice();
    if (scanning)
    {
        restore_settings_ = true;
        usrp_device->set_rx_rate(wifi::sample_rate_hz);
        const auto rate = usrp_device->get_rx_rate();
        if (!std::isfinite(rate) || std::abs(rate - wifi::sample_rate_hz) > 20)
            throw std::runtime_error("USRP cannot provide 20 MS/s for Wi-Fi scanning");
    }
    if (rx_stream)
        throw std::logic_error("Previous UHD streamer still owns the RX path");
    rx_stream = usrp_device->get_rx_stream(uhd::stream_args_t("sc16", "sc16"));
    std::osyncstream(std::clog) << "[RX] Created RX streamer gen " << ++streamer_generation_ << '\n';
}

void USRPDevice::CloseStream()
{
    if (!rx_stream)
        return;
    finishCommands(commands_, *rx_stream, usrpBuffer, streamer_generation_);
    rx_stream.reset(); // UHD disconnects the RFNoC graph and releases its RX transport.
    continuous_start_.reset();
    std::osyncstream(std::clog) << "[RX] Released RX streamer gen " << streamer_generation_ << '\n';
}

void USRPDevice::ReopenDevice()
{
    reopen_required_ = true;
    try { CloseStream(); }
    catch (const std::exception& e)
    {
        std::osyncstream(std::clog) << "[RX] Could not quiesce old transport before device reopen: " << e.what() << '\n';
        rx_stream.reset();
    }
    commands_ = {};
    continuous_start_.reset();
    usrp_device.reset(); // Release the last multi_usrp reference before opening the same board.
    OpenDevice();
}

void USRPDevice::RepairTransport(rx::Repair repair, bool scanning)
{
    AllowManualControls(false);
    if (repair == rx::Repair::Device)
        ReopenDevice();
    else
        CloseStream();
    CreateStream(scanning);
}

void USRPDevice::StartContinuous()
{
    logSettings(center_freq.load(), sample_rate.load(), rx_gain.load());
    uhd::stream_cmd_t command(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    command.stream_now = false;
    command.time_spec = usrp_device->get_time_now() + uhd::time_spec_t(0.05);
    continuous_start_ = command.time_spec;
    commands_.begin(rx::StreamCommands::Mode::Continuous);
    issueRxCommand(*rx_stream, command, "START_CONTINUOUS", streamer_generation_);
    AllowManualControls(true);
}

bool USRPDevice::StartStream(bool wifi_mode)
{
    const auto mode = wifi_mode ? rx::State::WiFiReceiving : rx::State::SpectrumReceiving;
    auto stats = std::make_shared<rx::Statistics>();
    return rx_lifecycle_.start(mode, [this, wifi_mode, stats](std::stop_token stop) {
        *stats = {};
        AllowManualControls(false);
        if (stop.stop_requested())
            return;
        std::optional<wifi::WifiRxMonitor> monitor;
        if (wifi_mode)
        {
            monitor.emplace(wifi, stream_segment, GetWiFiQualitySettings());
            std::lock_guard lock(wifi_rx_mutex_);
            wifi_rx_diagnostics_ = {};
        }
        else
            PrepareFFT();

        rx::RecoveryBudget recovery;
        try
        {
            while (!stop.stop_requested())
            {
                try
                {
                    if (!rx_stream)
                        CreateStream(false);
                    StartContinuous();
                }
                catch (const std::exception& e)
                {
                    recovery.recover(stop, e.what(), [this](auto repair) { RepairTransport(repair, false); });
                    continue;
                }
                try
                {
                    if (wifi_mode)
                        GetWiFiData(stop, *stats, *monitor);
                    else
                        GetUSRPData(stop, *stats);
                    break;
                }
                catch (const rx::TransportError& e)
                {
                    if (monitor)
                    {
                        monitor->transportRestart();
                        std::lock_guard lock(wifi_rx_mutex_);
                        wifi_rx_diagnostics_ = monitor->snapshot();
                        stats->integrity = wifi_rx_diagnostics_.reception;
                    }
                    else
                        rx_lifecycle_.spectrumRecovering();
                    FinishRecording();
                    recovery.recover(stop, e.what(), [this](auto repair) { RepairTransport(repair, false); });
                }
            }
        }
        catch (const rx::RecoveryFailed&)
        {
            reopen_required_ = true;
            throw;
        }
    }, [this, wifi_mode] {
        if (wifi_mode)
            wifi.discardPendingIq();
        QuiesceRx();
    }, [stats, mode](bool, const std::string&) { logSession(mode, *stats); });
}

void USRPDevice::StopStream()
{
    rx_lifecycle_.stopAndJoin();
}

bool USRPDevice::TakeSpectrumFrame(std::vector<float>& output, rx::Settings& settings)
{
    std::lock_guard lock(spectrum_mutex_);
    if (GetSpectrumState() != rx::SpectrumState::Live || !spectrum_ready_)
        return false;
    output.swap(spectrum_frame_);
    settings = spectrum_frame_settings_;
    spectrum_ready_ = false;
    return true;
}

void USRPDevice::QuiesceRx()
{
    AllowManualControls(false);
    FinishRecording();
    try
    {
        if (cleanup_failed_) // Explicit start from Faulted retries the failed cleanup.
            ReopenDevice();
        else
            CloseStream();
        if (restore_settings_ && usrp_device)
            RestoreManualSettings();
        cleanup_failed_ = false;
        AllowManualControls(!reopen_required_ && usrp_device != nullptr);
    }
    catch (...)
    {
        cleanup_failed_ = true;
        throw;
    }
}

void USRPDevice::StartRecording(double duration_seconds)
{
	std::lock_guard lock(recording_mutex);
	if (GetSpectrumState() != rx::SpectrumState::Live || recording_running.load())
		return;

	const auto now = std::chrono::system_clock::now();
	const std::time_t now_time = std::chrono::system_clock::to_time_t(now);
	std::tm timestamp{};
#if defined(_WIN32)
	localtime_s(&timestamp, &now_time);
#else
	localtime_r(&now_time, &timestamp);
#endif
	std::ostringstream name;
	name << "iq_recording_" << std::put_time(&timestamp, "%Y%m%d_%H%M%S");

	const auto recording_dir = std::filesystem::current_path() / "recordings";
	std::filesystem::create_directories(recording_dir);
	last_recording_base_path = recording_dir / name.str();

	recording_file.open(last_recording_base_path.string() + ".bin", std::ios::binary | std::ios::trunc);
	if (!recording_file.is_open())
	{
		std::cerr << "[USRP] Could not open IQ recording file\n";
		return;
	}

	recording_samples_remaining = static_cast<size_t>(std::max(1.0, std::round(duration_seconds * sample_rate.load())));
	std::ofstream metadata_file(last_recording_base_path.string() + ".txt", std::ios::trunc);
	metadata_file << "Central frequency, Hz: " << center_freq.load() << "\n"
		<< "Sampling rate, Hz: " << sample_rate.load() << "\n"
		<< "RX gain, dB: " << rx_gain.load() << "\n"
		<< "Duration, s: " << duration_seconds << "\n"
		<< "IQ format: interleaved signed 16-bit I/Q (sc16)\n";
	recording_running.store(true);
}

void USRPDevice::WriteRecordingChunk(const std::complex<int16_t>* samples, size_t sample_count)
{
	std::lock_guard lock(recording_mutex);
	if (!recording_running.load() || !recording_file.is_open())
		return;

	const size_t samples_to_write = std::min(sample_count, recording_samples_remaining);
	recording_file.write(reinterpret_cast<const char*>(samples), static_cast<std::streamsize>(samples_to_write * sizeof(std::complex<int16_t>)));
	recording_samples_remaining -= samples_to_write;
	if (recording_samples_remaining == 0)
	{
		if (recording_file.is_open())
			recording_file.close();
		recording_running.store(false);
	}
}

void USRPDevice::FinishRecording()
{
	std::lock_guard lock(recording_mutex);
	if (recording_file.is_open())
		recording_file.close();
	recording_samples_remaining = 0;
	recording_running.store(false);
}

rx::Read USRPDevice::ReceiveContinuous(std::span<wifi::Sc16> samples, std::optional<uint64_t>& revision,
                                      std::stop_token stop)
{
    std::lock_guard lock(rx_control_mutex_);
    if (stop.stop_requested())
        return {};
    uhd::rx_metadata_t metadata;
    auto read = readUhd(*rx_stream, samples, 0.05, metadata);
    read.settings_changed = revision && *revision != rx_settings_revision_;
    revision = rx_settings_revision_;
    read.settings = {center_freq.load(), sample_rate.load(), rx_gain.load()};
    if (metadata.has_time_spec && read.settings.rate_hz > 0 &&
        (read.count || read.error == rx::Error::Overflow || read.out_of_sequence))
        read.first_sample = metadata.time_spec.to_ticks(read.settings.rate_hz);
    if (continuous_start_ && rx::admitFirstBlock(read, samples, continuous_start_->to_ticks(read.settings.rate_hz)))
        continuous_start_.reset();
    return read;
}

void USRPDevice::GetUSRPData(std::stop_token stop, rx::Statistics& stats)
{
    std::optional<uint64_t> revision;
    rx::Settings settings{};
    rx::acquireSpectrum(stop, std::span(usrpBuffer), [&](auto buffer) {
        auto read = ReceiveContinuous(buffer, revision, stop);
        settings = read.settings;
        return read;
    }, [&](auto block) {
        WriteRecordingChunk(block.data(), block.size());
        fft_processor->processBlock(block.data(), block.size());
        std::lock_guard lock(spectrum_mutex_);
        spectrum_frame_ = fft_processor->getLatestMagnitudes();
        spectrum_frame_settings_ = settings;
        spectrum_ready_ = true;
        rx_lifecycle_.spectrumFrameReady(streamer_generation_);
    }, stats, rx::ReceiveProgress("Spectrum", streamer_generation_));
}

void USRPDevice::GetWiFiData(std::stop_token stop, rx::Statistics& stats, wifi::WifiRxMonitor& monitor)
{
    std::optional<uint64_t> revision;
    rx::ReceiveProgress progress("Wi-Fi reception", streamer_generation_);
    const auto publish = [&] {
        std::lock_guard lock(wifi_rx_mutex_);
        wifi_rx_diagnostics_ = monitor.snapshot();
        stats.integrity = wifi_rx_diagnostics_.reception;
        monitor.setQualitySettings(wifi_quality_settings_);
    };
    try
    {
        while (!stop.stop_requested())
        {
            const auto read = ReceiveContinuous(usrpBuffer, revision, stop);
            stats.observe(read);
            if (monitor.ingest(read, usrpBuffer, wifi::WifiRxMonitor::Clock::now()))
                publish();
            if (stop.stop_requested() && read.error != rx::Error::Fatal)
                break;
            progress.observe(read);
        }
    }
    catch (...)
    {
        if (monitor.finish(wifi::WifiRxMonitor::Clock::now()))
            publish();
        throw;
    }
    if (monitor.finish(wifi::WifiRxMonitor::Clock::now()))
        publish();
}

wifi::ContinuousRxSnapshot USRPDevice::GetWiFiRxDiagnostics() const
{
    std::lock_guard lock(wifi_rx_mutex_);
    return wifi_rx_diagnostics_;
}

rx::QualitySettings USRPDevice::GetWiFiQualitySettings() const
{
    std::lock_guard lock(wifi_rx_mutex_);
    return wifi_quality_settings_;
}

void USRPDevice::SetWiFiQualitySettings(rx::QualitySettings settings)
{
    if (!std::isfinite(settings.near_full_scale) || !std::isfinite(settings.warning_percent))
        return;
    std::lock_guard lock(wifi_rx_mutex_);
    wifi_quality_settings_ = {std::clamp(settings.near_full_scale, 0.01, 1.0),
                              std::clamp(settings.warning_percent, 0.0, 100.0)};
}

void USRPDevice::WiFiEnable(bool enabled)
{
    std::lock_guard lock(rx_control_mutex_);
    if (CanAdjustRx())
        wifi.enable(enabled, sample_rate.load());
}

bool USRPDevice::StartWiFiScan(wifi::Band band)
{
    const auto state = GetRxState();
    if (!rx::canStart(state) && state != rx::State::SpectrumReceiving)
        return false;

    try
    {
        return StartScan(wifi::loadScanChannels(band));
    }
    catch (const std::exception& e)
    {
        wifi_scanner_.finish(false, e.what());
        return false;
    }
}

std::future<protection::Capture> USRPDevice::StartProtectionCapture(protection::Plan plan)
{
    protection::validate(plan);
    auto capture = std::make_shared<protection::Capture>();
    capture->plan = std::move(plan);
    auto completion = std::make_shared<std::promise<protection::Capture>>();
    auto result = completion->get_future();
    if (!StartScan(capture->plan.channels, capture, completion))
        return {};
    return result;
}

bool USRPDevice::StartScan(std::vector<wifi::Channel> channels, std::shared_ptr<protection::Capture> capture,
                           std::shared_ptr<std::promise<protection::Capture>> completion)
{
    auto stats = std::make_shared<rx::Statistics>();
    return rx_lifecycle_.start(rx::State::WiFiScanning,
        [this, plan = std::move(channels), stats, capture](std::stop_token stop) {
            if (!wifi_scanner_.begin(plan.front().band, plan.size()))
                throw std::runtime_error("Could not begin Wi-Fi scan");
            if (capture) capture->start = std::chrono::system_clock::now();
            GetWiFiData(stop, plan, *stats, capture.get());
        }, [this] { QuiesceRx(); }, [this, stats, capture, completion](bool stopped, const std::string& issue) {
            wifi_scanner_.finish(stopped, issue);
            const auto progress = wifi_scanner_.snapshot().progress;
            stats->integrity = progress.reception;
            logSession(rx::State::WiFiScanning, *stats);
            if (capture)
            {
                capture->end = std::chrono::system_clock::now();
                capture->outcome = !issue.empty() || (!stopped && progress.failed_channels) ? protection::Outcome::Failed :
                    stopped ? protection::Outcome::Cancelled : protection::Outcome::Completed;
                capture->issue = progress.issue;
                completion->set_value(std::move(*capture));
            }
        });
}

void USRPDevice::StopWiFiScan()
{
    rx_lifecycle_.requestStop(rx::State::WiFiScanning);
}

void USRPDevice::GetWiFiData(std::stop_token stop, std::span<const wifi::Channel> channels, rx::Statistics& stats,
                            protection::Capture* capture)
{
    AllowManualControls(false);
    if (stop.stop_requested())
        return;
    rx::RecoveryBudget recovery;
    const auto recover = [&](std::stop_token token, const std::string& issue) {
        recovery.recover(token, issue, [this](auto repair) { RepairTransport(repair, true); });
    };
    try
    {
        try { CreateStream(true); }
        catch (const std::exception& e) { recover(stop, e.what()); }
        if (!stop.stop_requested())
        {
            UhdScanReceiver receiver(usrp_device, rx_stream, commands_, streamer_generation_, stats,
                                     capture ? std::optional(capture->plan.gain_db) : std::nullopt);
            std::optional<wifi::WifiScanner::Measurement> measurement;
            if (capture)
                measurement = wifi::WifiScanner::Measurement{capture->plan.duration_ms,
                    capture->plan.mode == protection::Mode::FixedChannel,
                    [capture](auto result, auto path, auto target, auto powers, auto series) {
                        return protection::recordDwell(*capture, std::move(result), std::move(path), target, powers, series);
                    }};
            wifi_scanner_.run(receiver, wifi, channels, stream_segment, stop,
                capture ? capture->plan.quality : GetWiFiQualitySettings(), recover,
                measurement ? &*measurement : nullptr);
        }
    }
    catch (const rx::RecoveryFailed&)
    {
        reopen_required_ = true;
        throw;
    }
}

bool USRPDevice::CanAdjustRx() const
{
    const auto state = GetRxState();
    return manual_controls_ &&
           (state == rx::State::Idle || state == rx::State::WiFiReceiving || state == rx::State::SpectrumReceiving);
}

void USRPDevice::SetFFTSize(size_t fft_size)
{
    if (fft_size < (size_t{1} << MIN_FFT_EXPONENT) || fft_size > (size_t{1} << MAX_FFT_EXPONENT) ||
        (fft_size & (fft_size - 1)) != 0)
        throw std::invalid_argument("FFT size must be a power of two from 2^11 through 2^16");
    if (requested_fft_size_.exchange(fft_size) != fft_size)
        rx_lifecycle_.restartSpectrum();
}

void USRPDevice::PrepareFFT()
{
    const auto size = requested_fft_size_.load();
    if (fft_processor->getFFTSize() != size)
    {
        auto fft = std::make_unique<RealTimeFFT>(size);
        usrpBuffer.resize(size);
        fft_processor = std::move(fft);
    }
}

double USRPDevice::SetFrequency(const double frequency)
{
	std::lock_guard lock(rx_control_mutex_);
	if (!CanAdjustRx())
		return GetFrequency();
	usrp_device->set_rx_freq(frequency * 1e6);
	center_freq = usrp_device->get_rx_freq();
	++rx_settings_revision_;
	return GetFrequency();
}

double USRPDevice::SetSamplingRate(const double rate)
{
	std::lock_guard lock(rx_control_mutex_);
	if (!CanAdjustRx())
		return GetSamplingRate();
	usrp_device->set_rx_rate(rate * 1e6);
	sample_rate = usrp_device->get_rx_rate();
	++rx_settings_revision_;
	return GetSamplingRate();
}

double USRPDevice::SetRXGain(const double gain)
{
	std::lock_guard lock(rx_control_mutex_);
	if (!CanAdjustRx())
		return GetRXGain();
	usrp_device->set_rx_gain(gain);
	rx_gain = usrp_device->get_rx_gain();
	++rx_settings_revision_;
	return GetRXGain();
}

std::vector<double> USRPDevice::GetAvailableSamplingRates() const
{
	std::vector<double> rates_mhz;
	const double master_clock_rate = master_clock_rate_;
	constexpr int decimations[] = {1, 2, 3, 4, 5, 10, 20, 40, 60, 200, 1024};
	for (const int decimation : decimations)
		rates_mhz.push_back(master_clock_rate / decimation / 1e6);

	std::sort(rates_mhz.begin(), rates_mhz.end());
	return rates_mhz;
}
