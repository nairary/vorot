#pragma once

#include <uhd/usrp/multi_usrp.hpp>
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

#include "ProtectionTest.h"
#include <future>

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
		void DisableSpectrum() { rx_lifecycle_.requestStop(rx::State::SpectrumReceiving); }
		void StopWiFiReception() { rx_lifecycle_.requestStop(rx::State::WiFiReceiving); }
		rx::SpectrumState GetSpectrumState() const { return rx_lifecycle_.spectrum(); }
		bool ScanRequested() const { return rx_lifecycle_.scanRequested(); }
		rx::State GetRxState() const { return rx_lifecycle_.state(); }
		std::string GetRxError() const { return rx_lifecycle_.error(); }
		bool TakeSpectrumFrame(std::vector<float>& output, rx::Settings& settings);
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
		void SetFFTSize(size_t fft_size);
		size_t GetFFTSize() const { return requested_fft_size_.load(); }
		// Всё что касается wifi
		void WiFiEnable(bool enabled);
		WiFiDemodulator::Snapshot GetWiFiStatus() const { return wifi.snapshot(); }
		wifi::ContinuousRxSnapshot GetWiFiRxDiagnostics() const;
		rx::QualitySettings GetWiFiQualitySettings() const;
		void SetWiFiQualitySettings(rx::QualitySettings settings);
		bool StartWiFiScan(wifi::Band band);
		std::future<protection::Capture> StartProtectionCapture(protection::Plan plan);
		void StopWiFiScan();
		wifi::ScanSnapshot GetWiFiScanStatus() const { return wifi_scanner_.snapshot(); }
		bool ClearWiFiScanResults() { return wifi_scanner_.clear(); }
	private:
		std::vector<std::complex<int16_t>> usrpBuffer;
		uhd::rx_streamer::sptr rx_stream;
		uint64_t stream_segment = 0;
		uhd::usrp::multi_usrp::sptr usrp_device;
		uhd::device_addr_t device_address_{"type=x300"};
		rx::StreamCommands commands_;
		uint64_t streamer_generation_ = 0;
		std::optional<uhd::time_spec_t> continuous_start_;
		std::atomic<double> rx_gain = 30.0;
		std::atomic<double> sample_rate = 20e6;
		std::atomic<double> center_freq = 2437.0e6;
		double master_clock_rate_ = 0;
		std::mutex rx_control_mutex_;
		uint64_t rx_settings_revision_ = 0;
		bool restore_settings_ = false;
		bool manual_controls_ = false;
		bool cleanup_failed_ = false;
		bool reopen_required_ = false;
		bool CanAdjustRx() const;
		void AllowManualControls(bool allowed);
		void OpenDevice();
		void RestoreManualSettings();
		void CreateStream(bool scanning);
		void CloseStream();
		void ReopenDevice();
		void RepairTransport(rx::Repair repair, bool scanning);
		void StartContinuous();
		void PrepareFFT();
		void QuiesceRx();
		rx::Read ReceiveContinuous(std::span<wifi::Sc16> samples, std::optional<uint64_t>& revision, std::stop_token stop);
		void GetUSRPData(std::stop_token stop, rx::Statistics& stats);
		void GetWiFiData(std::stop_token stop, rx::Statistics& stats, wifi::WifiRxMonitor& monitor);
		bool StartScan(std::vector<wifi::Channel> channels, std::shared_ptr<protection::Capture> capture = {},
		               std::shared_ptr<std::promise<protection::Capture>> completion = {});
		void GetWiFiData(std::stop_token stop, std::span<const wifi::Channel> channels, rx::Statistics& stats,
		                 protection::Capture* capture);
		void WriteRecordingChunk(const std::complex<int16_t>* samples, size_t sample_count);
		void FinishRecording();
		std::atomic_bool recording_running = false;
		std::mutex recording_mutex;
		std::ofstream recording_file;
		size_t recording_samples_remaining = 0;
		std::filesystem::path last_recording_base_path;
		std::unique_ptr<RealTimeFFT> fft_processor;
		std::atomic<size_t> requested_fft_size_;
		std::mutex spectrum_mutex_;
		std::vector<float> spectrum_frame_;
		rx::Settings spectrum_frame_settings_{};
		bool spectrum_ready_ = false;

		WiFiDemodulator wifi;
		wifi::WifiScanner wifi_scanner_;
		mutable std::mutex wifi_rx_mutex_;
		wifi::ContinuousRxSnapshot wifi_rx_diagnostics_;
		rx::QualitySettings wifi_quality_settings_;
		rx::Lifecycle rx_lifecycle_;
	};
