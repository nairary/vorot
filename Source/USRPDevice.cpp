#include "USRPDevice.h"
#include "Core.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
//#include "Utils.h"

namespace {

using namespace std::chrono_literals;

void issueRxCommand(uhd::rx_streamer& stream, const uhd::stream_cmd_t& command, const char* name)
{
    std::osyncstream(std::clog) << "[RX] UHD " << name << '\n';
    stream.issue_stream_cmd(command);
}

rx::Read readUhd(uhd::rx_streamer& stream, std::span<wifi::Sc16> buffer, double timeout,
                 uhd::rx_metadata_t& metadata)
{
    rx::Read read;
    read.count = stream.recv(buffer.data(), buffer.size(), metadata, timeout);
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

void stopAndDrainUhd(uhd::rx_streamer& stream, std::span<wifi::Sc16> scratch,
                     std::optional<std::chrono::steady_clock::time_point>& scheduled_start)
{
    // Order STOP after any already queued timed start, even on early cancel.
    if (scheduled_start)
        std::this_thread::sleep_until(*scheduled_start + 10ms);
    uhd::stream_cmd_t command(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
    command.stream_now = true;
    issueRxCommand(stream, command, "STOP_CONTINUOUS");
    drainUhd(stream, scratch);
    scheduled_start.reset();
    std::osyncstream(std::clog) << "[RX] UHD stopped and receive buffers drained\n";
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
    UhdScanReceiver(uhd::usrp::multi_usrp& usrp, uhd::rx_streamer& stream,
                    std::optional<std::chrono::steady_clock::time_point>& scheduled_start, rx::Statistics& stats)
        : usrp_(usrp), stream_(stream), scheduled_start_(scheduled_start), stats_(stats) {}

    wifi::RxSettings tune(const wifi::Channel& channel, std::stop_token stop) override
    {
        usrp_.set_rx_freq(channel.frequencyHz());
        const auto sensors = usrp_.get_rx_sensor_names();
        const bool has_lo_lock = std::ranges::find(sensors, "lo_locked") != sensors.end();
        if (has_lo_lock)
        {
            const auto deadline = std::chrono::steady_clock::now() + 500ms;
            while (!stop.stop_requested() && !usrp_.get_rx_sensor("lo_locked").to_bool())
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
            drainUhd(stream_, discard_);
        const wifi::RxSettings settings{usrp_.get_rx_freq(), usrp_.get_rx_rate(), usrp_.get_rx_gain()};
        logSettings(settings.frequency_hz, settings.rate_hz, settings.rx_gain_db);
        return settings;
    }

    wifi::ObservationTime startBurst(size_t samples, double rate_hz) override
    {
        constexpr auto lead = 50ms;
        const auto start_tick = usrp_.get_time_now().to_ticks(rate_hz) +
            std::llround(std::chrono::duration<double>(lead).count() * rate_hz);
        start_ = uhd::time_spec_t::from_ticks(start_tick, rate_hz);
        const auto host_start = std::chrono::system_clock::now() + lead;
        scheduled_start_ = std::chrono::steady_clock::now() + lead;
        rate_ = rate_hz;
        uhd::stream_cmd_t command(uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
        command.stream_now = false;
        command.time_spec = start_;
        command.num_samps = samples;
        issueRxCommand(stream_, command, "NUM_SAMPS_AND_DONE");
        return host_start;
    }

    wifi::ScanRead receive(std::span<wifi::Sc16> buffer) override
    {
        uhd::rx_metadata_t metadata;
        const auto block = readUhd(stream_, buffer, 0.05, metadata);
        stats_.observe(block);
        if (block.error == rx::Error::Overflow || block.out_of_sequence)
            return {0, std::nullopt, false, block.error == rx::Error::Overflow, false, block.out_of_sequence};
        if (block.error == rx::Error::Fatal)
            throw std::runtime_error(block.detail);

        wifi::ScanRead read{};
        read.count = block.count;
        read.end_of_burst = block.end_of_burst;
        read.timeout = block.error == rx::Error::Timeout;
        if (read.count && metadata.has_time_spec)
            read.first_sample = (metadata.time_spec - start_).to_ticks(rate_);
        return read;
    }

    void stopBurst() override
    {
        stopAndDrainUhd(stream_, discard_, scheduled_start_);
    }

private:
    uhd::usrp::multi_usrp& usrp_;
    uhd::rx_streamer& stream_;
    uhd::time_spec_t start_;
    std::optional<std::chrono::steady_clock::time_point>& scheduled_start_;
    rx::Statistics& stats_;
    double rate_ = wifi::sample_rate_hz;
    std::vector<wifi::Sc16> discard_ = std::vector<wifi::Sc16>(32768);
};

}

USRPDevice::USRPDevice(bool& success)
    : fft_processor(std::make_unique<RealTimeFFT>(DEFAULT_FFT_SIZE))
{
    success = false;
    usrpBuffer.resize(DEFAULT_FFT_SIZE);
    uhd::set_thread_priority_safe(1.0f, true);
    std::cout << "[USRP] Connecting to USRP X300...\n";
    try
    {
        usrp_device = uhd::usrp::multi_usrp::make("type=x300");
        usrp_device->set_rx_rate(sample_rate.load());
        usrp_device->set_rx_freq(center_freq.load());
        usrp_device->set_rx_gain(rx_gain.load());
        sample_rate = usrp_device->get_rx_rate();
        center_freq = usrp_device->get_rx_freq();
        rx_gain = usrp_device->get_rx_gain();
        master_clock_rate_ = usrp_device->get_master_clock_rate();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        rx_stream = usrp_device->get_rx_stream(uhd::stream_args_t("sc16", "sc16"));
        success = true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[USRP] Error in device initialization: " << e.what() << '\n';
    }
}

USRPDevice::~USRPDevice()
{
    StopStream();
}

bool USRPDevice::StartStream(bool wifi_mode)
{
    if (!rx_stream)
        return false;
    const auto mode = wifi_mode ? rx::State::WiFiReceiving : rx::State::SpectrumReceiving;
    auto stats = std::make_shared<rx::Statistics>();
    return rx_lifecycle_.start(mode, [this, wifi_mode, stats](std::stop_token stop) {
        {
            std::lock_guard lock(rx_control_mutex_);
            if (stop.stop_requested())
                return;
            logSettings(center_freq.load(), sample_rate.load(), rx_gain.load());
            uhd::stream_cmd_t command(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
            command.stream_now = true;
            issueRxCommand(*rx_stream, command, "START_CONTINUOUS");
        }
        if (wifi_mode)
            GetWiFiData(stop, *stats);
        else
            GetUSRPData(stop, *stats);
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

bool USRPDevice::TakeSpectrumFrame(std::vector<float>& output)
{
    std::lock_guard lock(spectrum_mutex_);
    if (GetRxState() != rx::State::SpectrumReceiving || !spectrum_ready_)
        return false;
    output.swap(spectrum_frame_);
    spectrum_ready_ = false;
    return true;
}

void USRPDevice::QuiesceRx()
{
    {
        std::lock_guard lock(spectrum_mutex_);
        spectrum_ready_ = false;
    }
    FinishRecording();

    std::lock_guard lock(rx_control_mutex_);
    cleanup_pending_ = true;
    stopAndDrainUhd(*rx_stream, usrpBuffer, pending_burst_start_);
    if (restore_settings_)
    {
        usrp_device->set_rx_rate(sample_rate.load());
        usrp_device->set_rx_freq(center_freq.load());
        usrp_device->set_rx_gain(rx_gain.load());
        const auto rate = usrp_device->get_rx_rate(), frequency = usrp_device->get_rx_freq(),
                   gain = usrp_device->get_rx_gain();
        sample_rate = rate;
        center_freq = frequency;
        rx_gain = gain;
        restore_settings_ = false;
        logSettings(frequency, rate, gain);
    }
    cleanup_pending_ = false;
}

void USRPDevice::StartRecording(double duration_seconds)
{
	std::lock_guard lock(recording_mutex);
	if (GetRxState() != rx::State::SpectrumReceiving || recording_running.load())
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
    return read;
}

void USRPDevice::GetUSRPData(std::stop_token stop, rx::Statistics& stats)
{
    std::optional<uint64_t> revision;
    rx::acquireSpectrum(stop, std::span(usrpBuffer), [&](auto buffer) {
        return ReceiveContinuous(buffer, revision, stop);
    }, [&](auto block) {
        WriteRecordingChunk(block.data(), block.size());
        fft_processor->processBlock(block.data(), block.size());
        std::lock_guard lock(spectrum_mutex_);
        spectrum_frame_ = fft_processor->getLatestMagnitudes();
        spectrum_ready_ = true;
    }, stats);
}

void USRPDevice::GetWiFiData(std::stop_token stop, rx::Statistics& stats)
{
    wifi::WifiRxMonitor monitor(wifi, stream_segment, GetWiFiQualitySettings());
    {
        std::lock_guard lock(wifi_rx_mutex_);
        wifi_rx_diagnostics_ = {};
    }

    std::optional<uint64_t> revision;
    unsigned idle_reads = 0;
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
            if (stop.stop_requested())
                break;
            rx::checkContinuous(read, idle_reads);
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
    if (!rx_stream || !rx::canStart(GetRxState()))
        return false;

    try
    {
        std::vector<wifi::Channel> channels;
        constexpr auto config = "wifi_scan_channels.txt";
        if (std::filesystem::exists(config))
        {
            std::ifstream input(config);
            if (!input)
                throw std::runtime_error("Cannot open wifi_scan_channels.txt");
            channels = wifi::readScanChannels(input, band);
        }
        else
            channels = wifi::defaultScanChannels(band);

        auto stats = std::make_shared<rx::Statistics>();
        return rx_lifecycle_.start(rx::State::WiFiScanning,
            [this, band, plan = std::move(channels), stats](std::stop_token stop) {
                if (!wifi_scanner_.begin(band, plan.size()))
                    throw std::runtime_error("Could not begin Wi-Fi scan");
                GetWiFiData(stop, plan, *stats);
            }, [this] { QuiesceRx(); }, [this, stats](bool stopped, const std::string& issue) {
                wifi_scanner_.finish(stopped, issue);
                logSession(rx::State::WiFiScanning, *stats);
            });
    }
    catch (const std::exception& e)
    {
        wifi_scanner_.finish(false, e.what());
        return false;
    }
}

void USRPDevice::StopWiFiScan()
{
    rx_lifecycle_.requestStop(rx::State::WiFiScanning);
}

void USRPDevice::GetWiFiData(std::stop_token stop, std::span<const wifi::Channel> channels, rx::Statistics& stats)
{
    {
        std::lock_guard lock(rx_control_mutex_);
        if (stop.stop_requested())
            return;
        restore_settings_ = true;
        usrp_device->set_rx_rate(wifi::sample_rate_hz);
        const auto actual_rate = usrp_device->get_rx_rate();
        if (!std::isfinite(actual_rate) || std::abs(actual_rate - wifi::sample_rate_hz) > 20)
            throw std::runtime_error("USRP cannot provide 20 MS/s for Wi-Fi scanning");
    }
    UhdScanReceiver receiver(*usrp_device, *rx_stream, pending_burst_start_, stats);
    wifi_scanner_.run(receiver, wifi, channels, stream_segment, stop, GetWiFiQualitySettings());
    stats.integrity = wifi_scanner_.snapshot().progress.reception;
}

bool USRPDevice::CanAdjustRx() const
{
    const auto state = GetRxState();
    return !cleanup_pending_ &&
           (state == rx::State::Idle || state == rx::State::WiFiReceiving || state == rx::State::SpectrumReceiving);
}

void USRPDevice::SetFFTSize(size_t fft_size)
{
	std::lock_guard lock(rx_control_mutex_);
	if (GetRxState() != rx::State::Idle)
		return;

	const size_t min_fft_size = size_t{1} << MIN_FFT_EXPONENT;
	const size_t max_fft_size = size_t{1} << MAX_FFT_EXPONENT;
	if (fft_size < min_fft_size || fft_size > max_fft_size || (fft_size & (fft_size - 1)) != 0)
		throw std::invalid_argument("FFT size must be a power of two from 2^11 through 2^16");

	auto new_fft_processor = std::make_unique<RealTimeFFT>(fft_size);
	std::vector<std::complex<int16_t>> new_usrp_buffer(fft_size);
	fft_processor = std::move(new_fft_processor);
	usrpBuffer = std::move(new_usrp_buffer);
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
	const int max_decimation = static_cast<int>(master_clock_rate / 1e6);

	std::vector<int> decimation_vector = {1, 2, 3, 4, 5, 10, 20, 40, 60, 200, 1024};

	rates_mhz.reserve(max_decimation);
	/*for (int decimation = 1; decimation <= max_decimation; ++decimation)
	{
		if ((decimation > 256 && decimation % 4 != 0) || (decimation > 128 && decimation % 2 != 0))
		{
			continue;
		}
		rates_mhz.push_back((master_clock_rate / decimation) / 1e6);
	}*/

	for (int decimation = 1; decimation <= decimation_vector.size(); ++decimation)
	{
		rates_mhz.push_back((master_clock_rate / decimation_vector[decimation - 1]) / 1e6);
	}

	std::sort(rates_mhz.begin(), rates_mhz.end());
	return rates_mhz;
}
