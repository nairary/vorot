#pragma once

#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/utils/safe_main.hpp>
#include <uhd/utils/thread.hpp>
#include <uhd/convert.hpp>
#include <boost/format.hpp>
#include <boost/program_options.hpp>
#include <chrono>
#include <complex>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <mutex>
#include <memory>
#include <thread>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "ReaTimeFFT.h"
#include "RxLifecycle.h"
#include "RxStream.h"
#include "WiFiDemodulator.h"
#include "WifiRxMonitor.h"
#include "WifiScanner.h"

//#include "spectrumAnalyzer.h"
//#include "Console.h"

	class USRPDevice
	{
	public:
		USRPDevice(bool& success);
		~USRPDevice();
		bool StartStream(bool wifi_mode);
		void StopStream();
		rx::State GetRxState() const { return rx_lifecycle_.state(); }
		std::string GetRxError() const { return rx_lifecycle_.error(); }
		bool TakeSpectrumFrame(std::vector<float>& output);
		bool IsRecording() const { return recording_running.load(); }
		void StartRecording(double duration_seconds);
		const std::filesystem::path& GetLastRecordingBasePath() const { return last_recording_base_path; }
		
		// Входная частота в МГц. Возвращает реальную частоту в МГц
		double SetFrequency(const double frequency);

		// Получить центральную частоту в МГц
		double GetFrequency() const { return center_freq.load() / 1e6; };
		// Установить частоту дискретизации в МГц. Возвращает реальную частоту в МГц
		double SetSamplingRate(const double rate);
		// Получить частоту дискретизации в МГц
		double GetSamplingRate() const { return sample_rate.load() / 1e6; };
		// Получить список частот дискретизации в МГц, вычисленный из master clock rate
		std::vector<double> GetAvailableSamplingRates() const;
		// Установить усиление на приемнике в дБ.
		double SetRXGain(const double gain);
		// Получить усиление на приемнике в дБ.
		double GetRXGain() const { return rx_gain.load(); };
		// Изменить число точек FFT можно только при остановленном потоке.
		void SetFFTSize(size_t fft_size);
		size_t GetFFTSize() const { return fft_processor->getFFTSize(); }
		// Всё что касается wifi
		void WiFiEnable(bool enabled);
		WiFiDemodulator::Snapshot GetWiFiStatus() const { return wifi.snapshot(); }
		wifi::ContinuousRxSnapshot GetWiFiRxDiagnostics() const;
		rx::QualitySettings GetWiFiQualitySettings() const;
		void SetWiFiQualitySettings(rx::QualitySettings settings);
		bool StartWiFiScan(wifi::Band band);
		void StopWiFiScan();
		wifi::ScanSnapshot GetWiFiScanStatus() const { return wifi_scanner_.snapshot(); }
		bool ClearWiFiScanResults() { return wifi_scanner_.clear(); }
	private:
		std::vector<std::complex<int16_t>> usrpBuffer;
		uhd::rx_streamer::sptr rx_stream;
		uint64_t stream_segment = 0;
		uhd::usrp::multi_usrp::sptr usrp_device;
		std::atomic<double> rx_gain = 30.0;
		std::atomic<double> sample_rate = 20e6;
		std::atomic<double> center_freq = 2437.0e6;
		double master_clock_rate_ = 0;
		std::mutex rx_control_mutex_;
		uint64_t rx_settings_revision_ = 0;
		std::optional<std::chrono::steady_clock::time_point> pending_burst_start_;
		bool restore_settings_ = false;
		bool cleanup_pending_ = false;
		bool CanAdjustRx() const;
		void QuiesceRx();
		rx::Read ReceiveContinuous(std::span<wifi::Sc16> samples, std::optional<uint64_t>& revision, std::stop_token stop);
		void GetUSRPData(std::stop_token stop, rx::Statistics& stats);
		void GetWiFiData(std::stop_token stop, rx::Statistics& stats);
		void GetWiFiData(std::stop_token stop, std::span<const wifi::Channel> channels, rx::Statistics& stats);
		void WriteRecordingChunk(const std::complex<int16_t>* samples, size_t sample_count);
		void FinishRecording();
		std::atomic_bool recording_running = false;
		std::mutex recording_mutex;
		std::ofstream recording_file;
		size_t recording_samples_remaining = 0;
		std::filesystem::path last_recording_base_path;
		std::unique_ptr<RealTimeFFT> fft_processor;
		std::mutex spectrum_mutex_;
		std::vector<float> spectrum_frame_;
		bool spectrum_ready_ = false;

		WiFiDemodulator wifi;
		wifi::WifiScanner wifi_scanner_;
		mutable std::mutex wifi_rx_mutex_;
		wifi::ContinuousRxSnapshot wifi_rx_diagnostics_;
		rx::QualitySettings wifi_quality_settings_;
		rx::Lifecycle rx_lifecycle_;
	};
