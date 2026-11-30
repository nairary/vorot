#include "USRPDevice.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
//#include "Utils.h"

namespace {

using namespace std::chrono_literals;

class UhdScanReceiver final : public wifi::ScanReceiver
{
public:
    UhdScanReceiver(uhd::usrp::multi_usrp& usrp, uhd::rx_streamer& stream)
        : usrp_(usrp), stream_(stream) {}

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
            discardSamples();
        return {usrp_.get_rx_freq(), usrp_.get_rx_rate(), usrp_.get_rx_gain()};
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
        stream_.issue_stream_cmd(command);
        return host_start;
    }

    wifi::ScanRead receive(std::span<wifi::Sc16> buffer) override
    {
        uhd::rx_metadata_t metadata;
        const size_t count = stream_.recv(buffer.data(), buffer.size(), metadata, 0.05);
        using Code = uhd::rx_metadata_t;
        const auto code = metadata.error_code;
        if (code == Code::ERROR_CODE_OVERFLOW || metadata.out_of_sequence)
            return {0, std::nullopt, false, true, false};
        if (code != Code::ERROR_CODE_NONE && code != Code::ERROR_CODE_TIMEOUT)
            throw std::runtime_error(metadata.strerror());

        wifi::ScanRead read{};
        read.count = count;
        read.end_of_burst = metadata.end_of_burst;
        read.timeout = code == Code::ERROR_CODE_TIMEOUT;
        if (count && metadata.has_time_spec)
            read.first_sample = (metadata.time_spec - start_).to_ticks(rate_);
        return read;
    }

    void stopBurst() override
    {
        uhd::stream_cmd_t command(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
        command.stream_now = true;
        stream_.issue_stream_cmd(command);
        // If cancelled before the timed command has fired, let UHD finish
        // applying the queued start and stop before draining and retuning.
        if (scheduled_start_)
            std::this_thread::sleep_until(*scheduled_start_ + 10ms);
        discardSamples();
        scheduled_start_.reset();
    }

private:
    void discardSamples()
    {
        // Retuning occurs with streaming stopped. Drain any packets still
        // buffered by UHD before a timed start may establish a new segment.
        for (unsigned reads = 0; reads < 128; ++reads)
        {
            uhd::rx_metadata_t metadata;
            const auto count = stream_.recv(discard_.data(), discard_.size(), metadata, 0.01);
            if (count == 0 && metadata.error_code == uhd::rx_metadata_t::ERROR_CODE_TIMEOUT)
                return;
        }
        throw std::runtime_error("Could not drain the UHD receive buffer");
    }

    uhd::usrp::multi_usrp& usrp_;
    uhd::rx_streamer& stream_;
    uhd::time_spec_t start_;
    std::optional<std::chrono::steady_clock::time_point> scheduled_start_;
    double rate_ = wifi::sample_rate_hz;
    std::vector<wifi::Sc16> discard_ = std::vector<wifi::Sc16>(32768);
};

}

USRPDevice::USRPDevice(bool& success)
	: fft_processor(std::make_unique<RealTimeFFT>(DEFAULT_FFT_SIZE))
{
	usrpBuffer.resize(DEFAULT_FFT_SIZE);
	uhd::set_thread_priority_safe(1.0f, true);
	std::string device_args = "type=x300";
	std::cout << "[USRP] Serach and connection to USRP X300...\n";
	try
	{
		usrp_device = uhd::usrp::multi_usrp::make(device_args);
	}
	catch (const std::exception& e)
	{
		std::cerr << "[USRP] Error in device initialization: " << e.what() << "\n";
		success = false;
		return;
	}

	usrp_device->set_rx_rate(sample_rate.load());
	usrp_device->set_rx_freq(center_freq.load());
	usrp_device->set_rx_gain(rx_gain.load());
	sample_rate = usrp_device->get_rx_rate();
	center_freq = usrp_device->get_rx_freq();
	rx_gain = usrp_device->get_rx_gain();
	master_clock_rate_ = usrp_device->get_master_clock_rate();

	std::this_thread::sleep_for(std::chrono::milliseconds(100));

	// Устанавливаем тип данных std::coplex<int16_t>
	uhd::stream_args_t stream_args("sc16", "sc16");
	rx_stream = usrp_device->get_rx_stream(stream_args);
	success = true;
}

USRPDevice::~USRPDevice()
{
	StopWiFiScan();
	if (wifi_scan_thread_.joinable())
		wifi_scan_thread_.join();
	if (recording_running.load())
		FinishRecording();
	if (stream_running.load())
		StopStream();
}

void USRPDevice::StartStream()
{
	std::lock_guard lock(rx_control_mutex_);
	if (wifi_scanner_.active() || stream_running.load())
		return;
	++stream_segment;
	uhd::stream_cmd_t stream_cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
	stream_cmd.stream_now = true;
	rx_stream->issue_stream_cmd(stream_cmd);
	stream_running.store(true);
}

void USRPDevice::StopStream()
{
	std::lock_guard lock(rx_control_mutex_);
	if (wifi_scanner_.active())
		return;
	if (recording_running.load())
		FinishRecording();
	uhd::stream_cmd_t stop_cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
	stream_running.store(false);
	try
	{
		rx_stream->issue_stream_cmd(stop_cmd);
	}
	catch (const std::exception& e)
	{
		std::cerr << "[USRP] Failed to stop RX stream: " << e.what() << '\n';
	}
}

void USRPDevice::StartRecording(double duration_seconds)
{
	std::lock_guard lock(recording_mutex);
	if (!stream_running.load() || recording_running.load())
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

void USRPDevice::GetUSRPData(std::vector<float>& output_data, std::atomic_bool& is_data_ready, std::mutex& data_mutex)
{
	const size_t fft_size = fft_processor->getFFTSize();
	while (stream_running)
	{
		size_t num_rx_samps = rx_stream->recv(usrpBuffer.data(), fft_size, md, 1.0);
		// Проверка на ошибки связи
		if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_TIMEOUT) {
			std::cerr << "[USRP] Таймаут получения данных!" << std::endl;
			continue;
		}
		if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
			// Буфер переполнен (процессор или сеть не успевают за USRP).
			// Печатаем "O" (стандартное поведение UHD) и продолжаем.
			std::cerr << "O" << std::flush;
			continue;
		}
		if (num_rx_samps != fft_size) {
			continue; // Получили неполный пакет — пропускаем во избежание артефактов FFT
		}
		WriteRecordingChunk(usrpBuffer.data(), num_rx_samps);
		fft_processor->processBlock(usrpBuffer.data(), fft_size);
		{
			std::lock_guard lk{ data_mutex };
			output_data = fft_processor->getLatestMagnitudes();
			is_data_ready.store(true);
		}
	}


}

void USRPDevice::GetWiFiData(std::vector<float>&, std::atomic_bool&, std::mutex&)
{
    uint64_t segment = 0;
    uint64_t revision = 0;
    uint64_t first = 0;
    bool gap = true;
    try
    {
        while (stream_running.load())
        {
            uhd::rx_metadata_t metadata;
            size_t count;
            {
                // Manual Wi-Fi controls and recv share the same lock. A
                // scanner holds exclusive ownership through wifi_scanner_.
                std::lock_guard lock(rx_control_mutex_);
                if (!stream_running.load() || wifi_scanner_.active())
                    break;
                if (segment == 0 || revision != wifi_rx_revision_)
                {
                    segment = ++stream_segment;
                    revision = wifi_rx_revision_;
                    first = 0;
                    gap = true;
                }
                count = rx_stream->recv(usrpBuffer.data(), usrpBuffer.size(), metadata, 0.05);
            }
            const bool overflow = metadata.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW;
            const bool error = metadata.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE &&
                               metadata.error_code != uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
            if (overflow) ++rx_overflows;
            if (metadata.out_of_sequence) ++rx_sequence_errors;
            if (error && !overflow) ++rx_errors;
            if (error || metadata.out_of_sequence)
            {
                segment = 0;
                continue;
            }
            if (count)
            {
                wifi.submit(std::span(usrpBuffer).first(count), first, segment, gap);
                first += count;
                gap = false;
            }
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "[USRP] Wi-Fi receive failed: " << e.what() << '\n';
        stream_running.store(false);
    }
}

void USRPDevice::WiFiEnable(bool enabled)
{
    std::lock_guard lock(rx_control_mutex_);
    if (!wifi_scanner_.active())
        wifi.enable(enabled, sample_rate.load());
}

bool USRPDevice::StartWiFiScan(wifi::Band band)
{
    std::lock_guard lock(rx_control_mutex_);
    if (stream_running.load() || wifi_scanner_.active())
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

        if (wifi_scan_thread_.joinable())
            wifi_scan_thread_.join();
        if (!wifi_scanner_.begin(band, channels.size()))
            return false;
        wifi_scan_thread_ = std::jthread([this, plan = std::move(channels)](std::stop_token stop) {
            GetWiFiData(stop, plan);
        });
        return true;
    }
    catch (const std::exception& e)
    {
        wifi_scanner_.finish(false, e.what());
        return false;
    }
}

void USRPDevice::StopWiFiScan()
{
    wifi_scan_thread_.request_stop();
}

void USRPDevice::GetWiFiData(std::stop_token stop, std::span<const wifi::Channel> channels)
{
    const double previous_rate = sample_rate.load();
    const double previous_frequency = center_freq.load();
    std::string error;
    try
    {
        UhdScanReceiver receiver(*usrp_device, *rx_stream);
        receiver.stopBurst();
        if (!stop.stop_requested())
        {
            usrp_device->set_rx_rate(wifi::sample_rate_hz);
            if (std::abs(usrp_device->get_rx_rate() - wifi::sample_rate_hz) > 20)
                throw std::runtime_error("USRP cannot provide 20 MS/s for Wi-Fi scanning");
            wifi_scanner_.run(receiver, wifi, channels, stream_segment, stop);
        }
    }
    catch (const std::exception& e)
    {
        error = e.what();
    }

    const auto restore = [&](auto set, auto read, double previous, std::atomic<double>& cache, const char* label) {
        try
        {
            set(previous);
            cache = read();
        }
        catch (const std::exception& e)
        {
            if (!error.empty())
                error += ". ";
            error += std::string("Could not restore RX ") + label + ": " + e.what();
            try { cache = read(); } catch (...) {}
        }
    };
    restore([&](double value) { usrp_device->set_rx_rate(value); },
            [&] { return usrp_device->get_rx_rate(); }, previous_rate, sample_rate, "sample rate");
    restore([&](double value) { usrp_device->set_rx_freq(value); },
            [&] { return usrp_device->get_rx_freq(); }, previous_frequency, center_freq, "frequency");
    wifi_scanner_.finish(stop.stop_requested(), std::move(error));
}

void USRPDevice::SetFFTSize(size_t fft_size)
{
	std::lock_guard lock(rx_control_mutex_);
	if (stream_running.load() || wifi_scanner_.active())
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
	if (wifi_scanner_.active())
		return GetFrequency();
	usrp_device->set_rx_freq(frequency * 1e6);
	center_freq = usrp_device->get_rx_freq();
	++wifi_rx_revision_;
	return GetFrequency();
}

double USRPDevice::SetSamplingRate(const double rate)
{
	std::lock_guard lock(rx_control_mutex_);
	if (wifi_scanner_.active())
		return GetSamplingRate();
	usrp_device->set_rx_rate(rate * 1e6);
	sample_rate = usrp_device->get_rx_rate();
	++wifi_rx_revision_;
	return GetSamplingRate();
}

double USRPDevice::SetRXGain(const double gain)
{
	std::lock_guard lock(rx_control_mutex_);
	if (wifi_scanner_.active())
		return GetRXGain();
	usrp_device->set_rx_gain(gain);
	rx_gain = usrp_device->get_rx_gain();
	++wifi_rx_revision_;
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
