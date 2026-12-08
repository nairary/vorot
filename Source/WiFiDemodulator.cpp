#include "WiFiDemodulator.h"
#include "WifiScanInventory.h"

#include <algorithm>
#include <iostream>
#include <iterator>

std::vector<uint8_t> demodulate_bpsk(const std::vector<std::complex<float>>& subcarriers)
{
	std::vector<uint8_t> bits;
	for (const auto& sample : subcarriers)
	{
		if (sample.real() > 0.0f)
		{
			bits.push_back(1);
		}
		else
		{
			bits.push_back(0);
		}
	}
	return bits;
}

void process_phy_demodulation(const std::vector<std::complex<int16_t>>& iq_buffer)
{
	if (iq_buffer.size() < 1000) return;

	size_t packet_start_index = 0;
	bool packet_found = false;

	// Обнаружение кадра
	for (size_t i = 0; i < iq_buffer.size() - OFDM_SYMBOL_SIZE; ++i)
	{
		std::complex<double> R = 0;
		double P = 0;
		for (int m = 0; m < STS_LENGTH; ++m)
		{
			std::complex<double> x1(iq_buffer[i + m].real(), iq_buffer[i + m].imag());
			std::complex<double> x2(iq_buffer[i + m + STS_LENGTH].real(), iq_buffer[i + m + STS_LENGTH].imag());

			R += x1 * std::conj(x2);
			P += std::norm(x1);
		}

		double metric = std::norm(R) / (P * P + 1e-6);
		if (metric > 0.75)
		{
			packet_start_index = i + 160;
			packet_found = true;
			break;
		}
	}

	if (!packet_found) return;
	std::cout << "[PHY] Found packet (sc16) on sample: " << packet_start_index << std::endl;

	// Удаление СР и нормализация для БПФ
	fftwf_complex* fft_in = (fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex) * FFT_SIZE);
	fftwf_complex* fft_out = (fftwf_complex*)fftwf_malloc(sizeof(fftwf_complex) * FFT_SIZE);
	fftwf_plan plan = fftwf_plan_dft_1d(FFT_SIZE, fft_in, fft_out, FFTW_FORWARD, FFTW_ESTIMATE);

	for (int i = 0; i < FFT_SIZE; ++i)
	{
		// пропускаем 16 сэмплов СР
		std::complex<int16_t> raw_sample = iq_buffer[packet_start_index + CP_SIZE + i];
		fft_in[i][0] = static_cast<float>(raw_sample.real()) / 32768.0f;
		fft_in[i][1] = static_cast<float>(raw_sample.imag()) / 32768.0f;
	}

	std::vector<std::complex<float>> subcarriers(FFT_SIZE);
	for (int i = 0; i < FFT_SIZE; ++i)
	{
		subcarriers[i] = std::complex<float>(fft_out[i][0], fft_out[i][1]);
	}

	fftwf_destroy_plan(plan);
	fftwf_free(fft_in);
	fftwf_free(fft_out);

	// Работа с созвездием
	std::vector<uint8_t> decoded_bits = demodulate_bpsk(subcarriers);

	std::cout << "[PHY] First 10 bits of packet: ";
	for (int i = 0; i < 10; ++i) {
		std::cout << (int)decoded_bits[i] << " ";
	}
	std::cout << "..." << std::endl;
}

namespace {

constexpr size_t diagnostic_history_limit = 8;

template<class T>
void appendHistory(std::vector<T>& history, std::vector<T>& events, size_t limit = diagnostic_history_limit)
{
    const size_t incoming = std::min(events.size(), limit);
    const size_t available = limit - incoming;
    if (history.size() > available)
        history.erase(history.begin(), history.end() - static_cast<std::ptrdiff_t>(available));
    history.insert(history.end(), std::make_move_iterator(events.end() - static_cast<std::ptrdiff_t>(incoming)),
                   std::make_move_iterator(events.end()));
}

}

WiFiDemodulator::WiFiDemodulator(size_t capacity) : queue_(capacity), worker_([this] { run(); }) {}

WiFiDemodulator::~WiFiDemodulator()
{
    queue_.close();
    worker_.join();
}

void WiFiDemodulator::enable(bool enabled, double rate)
{
    std::lock_guard lock(mutex_);
    if (scan_)
        return;
    state_.enabled = enabled && std::isfinite(rate) && std::abs(rate - wifi::sample_rate_hz) <= 20;
    ++generation_;
    state_.recent.clear();
    state_.recent_sync.clear();
    state_.recent_ht.clear();
    state_.recent_frames.clear();
    state_.recent_diagnostics.clear();
    state_.error = enabled && !state_.enabled ? "Wi-Fi OFDM requires a 20 MS/s RX rate" : "";
}

WiFiDemodulator::Submission WiFiDemodulator::submitMeasured(std::span<const wifi::Sc16> samples,
    uint64_t first, uint64_t segment, bool gap, const rx::SegmentContext& context)
{
    std::lock_guard lock(mutex_);
    if (scan_ ? scan_->context.segment != segment : !state_.enabled)
        return Submission::Ignored;
    return queue_.push(samples, first, segment, gap, generation_, context) ? Submission::Accepted : Submission::Full;
}

void WiFiDemodulator::beginDwell(const wifi::DwellContext& context)
{
    std::lock_guard lock(mutex_);
    if (scan_)
        throw std::logic_error("A Wi-Fi dwell is already active");
    auto scan = std::make_shared<ScanDwell>(ScanDwell{context, {}});
    scan->decode.series.resize(context.series_bins);
    scan_ = std::move(scan);
    ++generation_;
}

wifi::DwellDecode WiFiDemodulator::finishDwell(bool discontinuity)
{
    std::unique_lock lock(mutex_);
    if (!scan_)
        throw std::logic_error("No Wi-Fi dwell is active");
    queue_.endDwell(scan_->context.segment, generation_, discontinuity);
    dwell_finished_.wait(lock, [&] { return scan_->finished; });
    auto result = std::move(scan_->decode);
    scan_.reset();
    ++generation_;
    return result;
}

void WiFiDemodulator::setDwellNoise(uint64_t segment, double noise_power)
{
    std::lock_guard lock(mutex_);
    for (auto& frame : state_.recent_frames)
        if (frame.segment == segment && frame.diagnostic.power)
            frame.diagnostic.snr_db = wifi::packetSnr(*frame.diagnostic.power, noise_power);
}

void WiFiDemodulator::beginReception()
{
    std::lock_guard lock(mutex_);
    ++generation_;
    state_.phy = {};
    state_.recent_diagnostics.clear();
}

void WiFiDemodulator::breakReceptionSegment(uint64_t segment)
{
    std::lock_guard lock(mutex_);
    if (state_.enabled && !scan_)
        queue_.breakSegment(segment, generation_);
}

void WiFiDemodulator::discardPendingIq()
{
    std::lock_guard lock(mutex_);
    if (!scan_)
    {
        ++generation_;
        queue_.discardPending();
    }
}

WiFiDemodulator::Snapshot WiFiDemodulator::snapshot() const
{
    std::lock_guard lock(mutex_);
    auto result = state_;
    result.queue = queue_.stats();
    return result;
}

void WiFiDemodulator::run()
{
    uint64_t generation = ~uint64_t{0};
    uint64_t segment = ~uint64_t{0};
    uint64_t next = 0;
    rx::SegmentContext previous_context{};
    IqBlock block;
    while (queue_.pop(block))
    {
        std::shared_ptr<ScanDwell> scan;
        {
            std::lock_guard lock(mutex_);
            if (block.token != generation_ || (!state_.enabled && !scan_))
                continue;
            scan = scan_;
        }

        auto context = block.context;
        if (scan)
        {
            const auto& dwell = scan->context;
            context = {dwell.rx, dwell.acquisition_start, dwell.channel.number, {}};
        }

        try
        {
            Snapshot batch;
            if (block.end_of_dwell)
            {
                if (generation == block.token && segment == block.segment && (!scan || scan->decode.error.empty()))
                    finishSegment(segment, previous_context, batch, scan.get(), block.discontinuity);
            }
            else if (!scan || scan->decode.error.empty())
            {
                if (block.token != generation || block.segment != segment || block.first != next || block.discontinuity)
                {
                    if (block.token == generation)
                        finishSegment(segment, previous_context, batch, scan.get(), true);
                    detector_.reset(block.first);
                    synchronizer_.reset(block.first);
                    packets_.clear();
                    ++batch.resets;
                }

                constexpr size_t chunk_size = 256;
                const auto samples = std::span<const wifi::Sc16>(block.samples);
                for (size_t offset = 0; offset < samples.size(); offset += chunk_size)
                    processPart(samples.subspan(offset, (std::min)(chunk_size, samples.size() - offset)),
                                block.segment, batch, context, scan.get());
                batch.processed_samples = samples.size();
            }

            std::lock_guard lock(mutex_);
            if (generation_ == block.token)
            {
                if (scan)
                {
                    scan->decode.phy += batch.phy;
                    if (!scan->decode.series.empty())
                    {
                        // Attribute detections to the block that completed their processing.
                        // A final decoder flush belongs to the preceding block.
                        const auto end = block.end_of_dwell ? next : block.first + block.samples.size();
                        if (end && (end - 1) / scan->context.series_bin_samples < scan->decode.series.size())
                            scan->decode.series[(end - 1) / scan->context.series_bin_samples] += batch.phy;
                    }
                    for (const auto& event : batch.recent_diagnostics)
                        wifi::remember(scan->decode.diagnostics, event);
                }
                publish(batch, scan != nullptr);
            }
        }
        catch (const std::exception& e)
        {
            std::lock_guard lock(mutex_);
            if (scan)
                scan->decode.error = e.what();
            else if (generation_ == block.token)
            {
                state_.error = e.what();
                state_.enabled = false;
            }
        }

        if (block.end_of_dwell)
        {
            packets_.clear();
            detector_.reset(0);
            synchronizer_.reset(0);
            if (scan)
            {
                std::lock_guard lock(mutex_);
                scan->finished = true;
                dwell_finished_.notify_one();
            }
        }
        generation = block.end_of_dwell ? ~uint64_t{0} : block.token;
        segment = block.segment;
        next = block.first + block.samples.size();
        previous_context = context;
    }
}

void WiFiDemodulator::finishSegment(uint64_t segment, const rx::SegmentContext& context, Snapshot& batch,
                                    ScanDwell* scan, bool discontinuity)
{
    // Finish packets fully contained on this side of the gap. A pending
    // packet never reads samples from the next segment.
    processPart({}, segment, batch, context, scan, true, discontinuity);
    for (const auto& packet : packets_)
    {
        batch.phy.interrupted_ppdus += discontinuity;
        auto reason = wifi::Reason::DataInsufficient;
        if (packet.stage == PacketStage::IdentifyFormat)
            reason = wifi::Reason::FormatInsufficient;
        else if (packet.stage == PacketStage::HtSignal)
            reason = wifi::Reason::HtInsufficient;
        diagnose(packet, reason, discontinuity ? "IQ discontinuity interrupted the packet"
                                               : "Acquisition ended before the packet was complete",
                 batch, discontinuity);
    }
    packets_.clear();
}

void WiFiDemodulator::processPart(std::span<const wifi::Sc16> samples, uint64_t segment, Snapshot& batch,
                                  const rx::SegmentContext& context, ScanDwell* scan, bool final,
                                  bool discontinuity)
{
    synchronizer_.append(samples);
    for (auto event : detector_.process(samples))
    {
        synchronizer_.candidate(event);
        event.segment = segment;
        batch.recent.push_back(event);
        ++batch.phy.lstf_candidates;
        if (scan)
            scan->decode.occupied.push_back({event.sample_index, event.sample_index + 160});
    }

    std::vector<LLTFRejection> rejected;
    auto synced = synchronizer_.process(segment, rejected, final);
    batch.rejected_candidates += rejected.size();
    for (const auto& failure : rejected)
    {
        using wifi::Reason;
        const bool incomplete = failure.reason == Reason::LltfInsufficient;
        const auto message = incomplete ? "Insufficient continuous samples to confirm L-LTF"
            : failure.reason == Reason::LltfDuplicate ? "Candidate matched an already confirmed L-LTF"
            : "L-LTF correlation check failed";
        auto event = wifi::diagnostic(segment, failure.candidate.sample_index, context, failure.reason, message,
            incomplete && discontinuity);
        event.lstf_correlation = failure.candidate.correlation;
        event.lltf_correlation = failure.correlation;
        event.cfo_hz = failure.candidate.cfo_hz;
        event.power = failure.candidate.power;
        batch.phy.add(failure.reason);
        wifi::remember(batch.recent_diagnostics, std::move(event));
    }
    for (const auto& event : synced)
    {
        const auto rate = event.lsig_result.rate_mbps;
        const auto length = event.lsig_result.length_bytes;
        const WifiDataParameters legacy{WifiPhyFormat::LegacyOfdm, rate, length};
        const bool could_be_ht = rate == 6 && length >= 9 && length % 3 == 0;
        const auto training = synchronizer_.samplesFrom(event.ltf_first_index).first(2 * wifi::fft_size);
        double power = 0;
        for (const auto x : training)
            power += std::norm(x);
        power /= training.size();

        ++batch.phy.lltf_confirmed;
        batch.phy.addCfo(event.total_cfo_hz);
        if (scan)
        {
            size_t duration = wifi::legacy_data_start;
            if (event.lsig_result.valid)
                duration = WifiDataDecoder::sampleCount(legacy).value_or(duration);
            scan->decode.occupied.push_back({event.packet_start_index, event.ltf_first_index + duration});
            scan->decode.packet_powers.push_back(power);
        }
        else if (const auto snr = wifi::packetSnr(power, context.noise_power.value_or(0)))
            batch.phy.snr.add(*snr);

        PendingPacket packet{event.segment, event.packet_start_index, event.ltf_first_index,
            event.total_cfo_hz, length, legacy, could_be_ht ? PacketStage::IdentifyFormat : PacketStage::Data,
            false, power, event.lstf_correlation, event.correlation, context, {}};
        if (!event.lsig_result.valid)
        {
            const auto reason = event.lsig_result.reason;
            const bool interrupted = discontinuity && reason == wifi::Reason::LsigInsufficient;
            batch.phy.interrupted_ppdus += interrupted;
            diagnose(packet, reason, event.lsig_result.error, batch, interrupted);
            continue;
        }
        ++batch.phy.valid_lsig;
        // The common legacy preamble alone does not classify a 6 Mb/s PPDU.
        if (rate != 6)
        {
            ++batch.phy.legacy_ppdus;
            packet.format = WifiPhyFormat::LegacyOfdm;
        }
        packets_.push_back(std::move(packet));
    }
    batch.recent_sync.insert(batch.recent_sync.end(), std::make_move_iterator(synced.begin()),
                             std::make_move_iterator(synced.end()));

    auto earliest = synchronizer_.endIndex();
    for (auto packet = packets_.begin(); packet != packets_.end();)
    {
        if (advancePacket(*packet, batch, scan))
            packet = packets_.erase(packet);
        else
        {
            earliest = (std::min)(earliest, packet->ltf_first_index);
            ++packet;
        }
    }
    synchronizer_.discardBefore(earliest);
}

bool WiFiDemodulator::advancePacket(PendingPacket& packet, Snapshot& batch, ScanDwell* scan)
{
    using wifi::Reason;
    const auto iq = synchronizer_.samplesFrom(packet.ltf_first_index);
    if (packet.stage == PacketStage::IdentifyFormat)
    {
        if (iq.size() < wifi::legacy_data_start + wifi::symbol_samples)
            return false;
        const auto axis = htsig_decoder_.firstSymbolAxis(iq, packet.cfo);
        if (axis == OfdmSignalAxis::Unclear)
        {
            diagnose(packet, Reason::UnknownFormat, "Cannot classify OFDM format from the first symbol after L-SIG", batch);
            return true;
        }
        packet.stage = axis == OfdmSignalAxis::Quadrature ? PacketStage::HtSignal : PacketStage::Data;
    }

    if (packet.stage == PacketStage::HtSignal)
    {
        if (iq.size() < wifi::ht_stf_start)
            return false;
        auto sig = htsig_decoder_.decode(iq, packet.cfo);
        if (sig.valid)
        {
            ++batch.decoded_ht_sig;
            packet.format = WifiPhyFormat::HtMixed;
            ++batch.phy.ht_ppdus;
            if (!sig.supported_siso_ht20)
            {
                ++batch.phy.unsupported_ht;
                const auto countAdditional = [&](bool present, Reason code) {
                    if (present && code != sig.reason)
                        batch.phy.add(code);
                };
                countAdditional(sig.cbw40, Reason::HtBandwidth);
                countAdditional(sig.mcs > 7, Reason::HtUnsupportedMcs);
                countAdditional(sig.extension_streams || (sig.mcs > 7 && sig.mcs != 32), Reason::HtStreams);
                countAdditional(sig.ldpc, Reason::HtCoding);
                countAdditional(sig.stbc != 0, Reason::HtStbc);
            }
        }
        batch.recent_ht.push_back({packet.segment, packet.ltf_first_index, sig});
        if (!sig.supported_siso_ht20)
        {
            diagnose(packet, sig.reason, sig.error, batch);
            return true;
        }
        packet.data = {WifiPhyFormat::HtMixed, sig.mcs, sig.length_bytes, sig.short_gi};
        packet.aggregated = sig.aggregation;
        packet.stage = PacketStage::Data;
    }

    const auto samples_needed = WifiDataDecoder::sampleCount(packet.data);
    if (!samples_needed)
    {
        diagnose(packet, Reason::DataParameters, "Invalid OFDM PSDU length or DATA parameters", batch);
        return true;
    }
    if (packet.data.format == WifiPhyFormat::HtMixed)
    {
        // HT duration from the end of L-SIG is rounded up to 4 us. Checking
        // it against L-SIG also bounds how long the packet can retain IQ.
        const auto duration = *samples_needed - wifi::legacy_data_start;
        const auto symbols = (duration + wifi::symbol_samples - 1) / wifi::symbol_samples;
        if (packet.lsig_length != 3 * (symbols - 1))
        {
            diagnose(packet, Reason::DataDuration, "HT-SIG DATA duration disagrees with L-SIG length", batch);
            return true;
        }
    }
    if (iq.size() < *samples_needed)
        return false;

    ++batch.phy.data_attempts;
    const auto decoded = data_decoder_.decode(iq.first(*samples_needed), packet.cfo, packet.data);
    if (decoded.reason != Reason::None)
    {
        diagnose(packet, decoded.reason, decoded.error, batch);
        return true;
    }

    ++batch.phy.psdus;
    if (!packet.aggregated)
        parseMpdu(packet, decoded.psdu, 0, batch, scan);
    else
    {
        const auto ampdu = splitHtAmpdu(decoded.psdu);
        for (size_t i = 0; i < ampdu.mpdus.size(); ++i)
            parseMpdu(packet, ampdu.mpdus[i], i, batch, scan);
        if (ampdu.reason != Reason::None)
            diagnose(packet, ampdu.reason, ampdu.error, batch);
        else if (ampdu.mpdus.empty())
            diagnose(packet, Reason::AmpduEmpty, "HT A-MPDU contains no MPDUs", batch);
    }

    return true;
}

void WiFiDemodulator::parseMpdu(const PendingPacket& packet, std::span<const uint8_t> mpdu,
                                size_t subframe, Snapshot& batch, ScanDwell* scan)
{
    auto parsed = MacFrameParser::parse(mpdu);
    batch.phy.fcs_passed += parsed.fcs == FcsStatus::Passed;
    batch.phy.fcs_failed += parsed.fcs == FcsStatus::Failed;
    if (!parsed.frame)
    {
        diagnose(packet, parsed.reason, parsed.error, batch);
        return;
    }

    auto& frame = *parsed.frame;
    if (packet.data.format == WifiPhyFormat::LegacyOfdm)
    {
        ++batch.phy.legacy_mpdus;
        if (packet.data.rate_or_mcs == 6)
            ++batch.phy.legacy_ppdus;
    }
    else
        ++batch.phy.ht_mpdus;

    std::optional<wifi::Channel> channel;
    if (scan)
    {
        channel = scan->context.channel;
        scan->decode.mpdus.push_back({packet.sample_index, subframe, packet.data.format, frame.type,
                                      frame.subtype, frame.transmitter, frame.receiver, packet.lltf_power});
    }
    ++batch.verified_frames;
    batch.phy.add(wifi::Reason::MpduVerified);
    auto event = packetDiagnostic(packet, wifi::Reason::MpduVerified, "MAC frame verified");
    event.phy = packet.data.format;
    batch.recent_frames.push_back({packet.segment, packet.sample_index, packet.data.format,
                                   packet.data.rate_or_mcs, std::move(frame), channel, std::move(event)});
}

void WiFiDemodulator::publish(Snapshot& batch, bool scanning)
{
    state_.processed_samples += batch.processed_samples;
    state_.resets += batch.resets;
    state_.candidates += batch.recent.size();
    state_.synchronized_packets += batch.recent_sync.size();
    state_.rejected_candidates += batch.rejected_candidates;
    state_.decoded_ht_sig += batch.decoded_ht_sig;
    state_.verified_frames += batch.verified_frames;
    appendHistory(state_.recent, batch.recent);
    appendHistory(state_.recent_sync, batch.recent_sync);
    appendHistory(state_.recent_ht, batch.recent_ht);
    appendHistory(state_.recent_frames, batch.recent_frames, frame_history_limit);
    if (!scanning)
    {
        state_.phy += batch.phy;
        appendHistory(state_.recent_diagnostics, batch.recent_diagnostics, wifi::diagnostic_history_limit);
    }
}

wifi::PacketDiagnostic WiFiDemodulator::packetDiagnostic(const PendingPacket& packet, wifi::Reason reason,
                                                         std::string_view message, bool discontinuity)
{
    auto event = wifi::diagnostic(packet.segment, packet.sample_index, packet.context, reason, message, discontinuity);
    event.phy = packet.format;
    event.cfo_hz = packet.cfo;
    event.lstf_correlation = packet.lstf_correlation;
    event.lltf_correlation = packet.lltf_correlation;
    event.power = packet.lltf_power;
    event.snr_db = wifi::packetSnr(packet.lltf_power, packet.context.noise_power.value_or(0));
    return event;
}

void WiFiDemodulator::diagnose(const PendingPacket& packet, wifi::Reason reason, std::string_view message,
                               Snapshot& batch, bool discontinuity)
{
    batch.phy.add(reason);
    wifi::remember(batch.recent_diagnostics, packetDiagnostic(packet, reason, message, discontinuity));
}
