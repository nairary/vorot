# Vorot

## Receive Wi-Fi frames

With spectrum monitoring off, tune to the center of the Wi-Fi channel and set the actual RX rate to **20 MS/s**. Select **Enable Wi-Fi detection** and **Start Wi-Fi reception**. **Stop Wi-Fi reception** releases the radio. Continuous Wi-Fi uses `GetWiFiData()`. **Monitor spectrum** starts the separate `GetUSRPData()` and FFTW path.

The Wi-Fi table keeps the 64 most recent verified MPDUs. Each row shows the RX segment and inferred PPDU start sample, PHY, legacy rate or HT MCS, MAC addresses, frame type and subtype, MPDU length including FCS, and FCS status. The receiver and transmitter columns show RA and TA when present. SA and DA describe end-to-end addresses where the MAC header identifies them. The UI also reports the latest decode diagnostic. FCS validates the received frame bytes. The addresses come from the transmitted header.

| PHY | Supported configurations |
|---|---|
| Legacy OFDM | 20 MHz at 6, 9, 12, 18, 24, 36, 48 and 54 Mb/s |
| HT-mixed | HT20 MCS 0–7, one spatial stream, BCC, normal and short guard intervals, single MPDUs and HT A-MPDUs |

After a valid L-SIG, the decoder looks for the rotated HT-SIG constellation only when L-SIG can describe HT-mixed duration. It checks both HT-SIG symbols, CRC-8, reserved fields, and the advertised duration before decoding HT DATA. DSSS/CCK, HT greenfield, HT40, multiple spatial streams, STBC, LDPC, and newer PHY formats are outside the supported set. Bandwidth, coding, and stream limitations are reported when identified in HT-SIG. A gap resets in-flight reception.

MAC parsing covers management and data headers, four-address data, QoS and HT Control, ACK, CTS, RTS, PS-Poll, CF-End variants, basic/compressed/Multi-TID Block Ack and Block Ack Request, and Control Wrapper for supported carried frames. In an HT A-MPDU, each subframe has its own FCS check. An invalid delimiter ends extraction at that boundary. A bad FCS rejects that MPDU. The parser exposes the outer MAC header for A-MSDU and protected frames, with A-MSDU payload addresses and decryption outside its scope.

## Scan Wi-Fi channels

With the USRP connected, select **Scan Wi-Fi 2.4 GHz** or **Scan Wi-Fi 5 GHz**. A scan can start from idle or during spectrum monitoring. Stop continuous Wi-Fi reception first if it owns the radio. The scanner uses one RX streamer for its channel plan at 20 MS/s. **Stop Scan** ends acquisition and keeps the observations received so far. **Clear Results** clears the scan tables between scans. **Export CSV** writes `mac_inventory.csv` and `channel_statistics.csv` into a new timestamped subdirectory of `wifi_scans` in the application's working directory.

The default sweep uses channels 1–13 at 2412–2472 MHz and these 5 GHz channels at centers of `5000 + 5 × channel` MHz.

```text
36 40 44 48 52 56 60 64 100 104 108 112 116 120 124 128 132 136 140 144 149 153 157 161 165
```

To override either band, create `wifi_scan_channels.txt` in the application's working directory. Each line starts with `2.4` or `5`, followed by space-separated channel numbers in acquisition order. Use `#` for comments. An omitted band uses its defaults.

```text
2.4 1 6 11
5 36 40 44 48
```

These are selectable 20 MHz center channels for passive reception. Regional channel allocations vary. The 52–64 and 100–144 ranges commonly have DFS restrictions, and 2.4 GHz channels 12–13 and upper 5 GHz channels vary by region. Channel 14 and its 802.11b PHY are outside the OFDM scan. Configure the list for the location and radio.

### Acquisition and measurements

- UHD retunes with reception stopped and drains transition samples before each timed burst. The LO lock sensor is given up to 500 ms, followed by 20 ms of settling. Hardware without a lock sensor uses an 80 ms settling wait. The dwell itself is a finite 500 ms acquisition of 10,000,000 IQ samples at 20 MS/s, independent of the tuning, settling and decode time.
- Hardware timestamps index the burst. Samples outside its interval and repeated sample positions are discarded. The UI reports receiver overruns, estimated missing samples, decoder queue drops, and timeouts. The decoder drains its accepted data before moving to the next channel. A partial dwell preserves usable results, and the device reports lock and receive failures.
- Noise uses successive full 256-sample windows of `(I/32768)² + (Q/32768)²` mean power. Windows crossing gaps or overlapping detected transmissions are excluded where identifiable. At least 32 eligible windows and a positive estimate are needed. The 10th-percentile rank is `0.1 × (n − 1)` with linear interpolation between the adjacent sorted powers. Noise floor is `10 × log10(Pnoise)` in dBFS, with normalized complex reference power 1. This is a background-power estimate that can include interference.
- The power of a PPDU is the mean normalized power of its 128 useful L-LTF samples. The SNR estimate is `10 × log10((Ptotal − Pnoise) / Pnoise)` when both the noise and the remainder are positive. The noise and power are paired within the same dwell and use its gain. Peak measurements retain their RX gain and segment. Signal levels are digital and uncalibrated.
- Only FCS-verified MPDUs populate the inventory. Entries are keyed by MAC and channel. TA and RA occurrences count independently, and an MPDU contributes once to an entry's frame count. An A-MPDU can contain multiple verified MPDUs but provides at most one SNR measurement to its confirmed TA. ACK/CTS without a TA and PPDUs with ambiguous transmitters contribute to the channel's unattributed SNR statistics. RA-only records have no transmitter SNR. Filter individual or group addresses using **Address scope**. An RA may be the destination of an overheard transmission and may not itself have been heard on the channel.
- Channel PHY counters accumulate across completed and partial dwells. Legacy rates above 6 Mb/s are distinguished by valid L-SIG. At 6 Mb/s, a legacy MPDU must verify before its PPDU is counted as Legacy. HT-mixed identification uses validated HT-SIG, with unsupported HT configurations counted separately. Other L-LTF-confirmed PPDUs without sufficient PHY evidence are Unknown. VHT, HE and EHT DATA decoding is outside the scan. The MAC CSV PHY counts are verified-transmitter PPDUs. Channel statistics include detected PPDUs and verified MPDUs by format.
- Last-seen times are approximate UTC times derived from host burst start plus the sample offset. Results are held in memory with a limit of 8,192 MAC/channel entries. Existing entries continue updating at the limit. A short passive scan observes only transmissions available during the dwell.

## Wi-Fi RX Diagnostics

Open **Wi-Fi RX Diagnostics** in **Wi-Fi reception**. In continuous mode the counters cover the current Wi-Fi session. Signal measurements update about every 500 ms and keep the final partial interval on stop. During a scan, select a completed channel report to see that channel's cumulative counters, its latest dwell, and its recent events. The scan progress above the section shows counts as the current burst arrives.

### IQ integrity and measurement validity

| Metric | Definition |
|---|---|
| Received IQ | Complex samples accepted by acquisition, including samples that later overflow the decoder queue. The timed scan accepts only unique timestamped positions inside the dwell. |
| Expected IQ | Continuous received samples plus known missing samples. For scan, the scheduled burst size after a full dwell, early end of burst, or receive stall. A cancelled dwell uses the observed timestamp span through its last accepted sample. A tuning failure has no scheduled burst. |
| Known missing IQ | Positive holes between reliable hardware sample indices, including an unseen prefix of a scheduled scan. An explicit early end of burst also identifies the undelivered planned tail. |
| Unknown loss events | Confirmed continuity breaks without a reliable missing-sample count. A timestamp that moves backwards invalidates the previous anchor. An ordinary timeout sets a timeout flag and may leave the acquisition partial. A timeout alone supplies no sample-loss count. |
| Overflows and sequence errors | UHD signals both with its overflow code. The sequence flag identifies the transport sequence case. Each report counts in one column. A later timestamp jump can quantify the same discontinuity. |
| Blocks and short blocks | Positive receive results and the subset smaller than the requested buffer. Scan totals can include reads rejected by the timestamp filter. A valid short block contributes its payload. |
| Untimestamped IQ | Samples delivered without a usable hardware timestamp. Continuous mode can still process the payload. Scan lacks a safe dwell position for these samples. |
| Queue drops | Samples discarded because the application decoder FIFO was full, and how many submissions overflowed it. These samples contribute to signal quality. The next accepted block or a terminal marker prevents the decoder from completing a packet across the loss. |

Acquisition is complete in a scan when the whole scheduled interval arrived and acquisition finished without an error. For continuous RX, it means the host monitoring window elapsed with usable samples and no identified receiver gap or stall at the boundary. The flags preserve partial acquisition, IQ discontinuity, queue loss, possible clipping, insufficient noise, unsupported PHY, timeouts, settings changes, and untimestamped IQ. A complete raw capture may still have a decoder-side queue loss. Manual frequency, rate, or gain changes split measurements at the first receive with the new settings revision. Pending UHD buffers and analog settling can affect this interval. Scanning waits for settling and uses a new hardware-timed burst for each channel.

All acquired intervals contribute observations to the RX and PHY totals. Per-flag counts show how often each limit applied. An interval can have multiple flags. Noise is unavailable with an insufficient or zero eligible estimate. The SNR group counts synchronized PPDUs without estimates separately. Those PPDUs still contribute to the PHY and CFO totals.

### Signal quality

- I and Q are signed sc16 as delivered by UHD. Peak I/Q, RMS I/Q, and signed DC means use component values normalized by 32768. The complex peak is the maximum of `sqrt(I² + Q²) / 32768` for one sample, and mean complex power is the mean of `(I² + Q²) / 32768²`. A normalized complex power of 1 is the reference for `10 × log10(power)`. The peak magnitude can exceed 1 when both components are large.
- A sample is near full scale when either component magnitude reaches the configured fraction of 32767, initially 95%. A sample at either rail, −32768 or +32767, is counted once as saturated. The near-full-scale percentage uses all measured IQ samples as its denominator. The warning triggers on any saturated sample or when the near-full-scale percentage reaches its warning fraction, initially 0.1%. Controls apply at the next continuous monitoring interval or scan startup.
- These are digital clipping indicators. UHD may scale samples before the host receives them. A clean sc16 histogram gives no guarantee of linear analog front-end operation. The digital levels and P10 are uncalibrated and carry no input-power value in dBm.
- The activity indicator compares the largest observed complete 256-sample window to −60 dBFS-like. A scan dwell with activity and no L-STF candidates is distinguishable from a dwell with L-STF candidates and failed L-LTF confirmation. Activity can include interference, noise, or DC. Missing intervals and short bursts limit that observation.
- Scan P10 masks identifiable packet windows in that dwell. Continuous P10 uses the observed windows without a packet mask and can include transmission energy. Packet SNR uses the mean useful L-LTF power and, in continuous mode, a positive P10 from the preceding continuous interval under compatible settings. A receiver break or settings change invalidates that reference. SNR is unavailable without an eligible noise estimate or when the total packet power is at or below it.

### PHY counters, events, and CSV

An L-STF candidate can be rejected for a failed or incomplete L-LTF search, or match an already confirmed synchronization. Confirmed PPDUs count distinct L-LTF synchronizations. CFO statistics show a count, min, mean, max, and a histogram for these synchronizations. The histogram uses boundaries of −200, −100, −25, 0, 25, 100, and 200 kHz, with each bin inclusive of its lower bound. L-SIG failures distinguish RATE, reserved bit, parity, missing samples, and other decoder errors. Classification counts valid Legacy and HT-mixed evidence separately. Unclassified PPDUs include those with insufficient or invalid header evidence.

Valid HT-SIG can confirm an HT PPDU with unsupported bandwidth, MCS, spatial streams, coding, or STBC. Such a PPDU is counted once as unsupported and can increment multiple configuration reasons. HT-SIG CRC, constellation, validity, and continuity failures are separate. A DATA attempt counts one call to the DATA decoder for a PPDU. Header-derived parameter or duration errors and missing continuous DATA samples may stop a PPDU before that call. A recovered PSDU can contain multiple A-MPDU subframes. Each complete subframe gets its own FCS check. Delimiter and truncation failures have dedicated counts. Other DATA reasons reflect observable channel estimation, pilot tracking, training, or descrambling failures.

An FCS pass is counted even when subsequent MAC header validation fails. A verified MPDU requires both checks. The displayed FCS pass percentage is passed checks divided by all completed FCS checks. Estimating wireless link PDR requires independently identifying transmitted test packets and their receptions. RX gaps, acquisition coverage, and unsupported formats affect the counts seen by this receiver.

The failure history is bounded to 64 PHY events and 64 RX events for continuous reception, or 64 combined events in the latest dwell of each scanned channel. Event tooltips show available correlations, CFO, power, SNR, and the human-readable reason. Segment and sample offsets come from the acquisition. Displayed UTC times are approximate host-time estimates. The existing verified-frame rows retain their own packet details. A discontinuity closes the previous segment so no demodulation can use IQ from both sides. At a segment boundary the L-LTF search can use a full training pair even if L-SIG is truncated, allowing that condition to be reported separately. The normal synchronization search, PHY decode, and MAC validation keep their existing algorithms.

`channel_statistics.csv` retains its existing columns and adds the most recent `dwell_*` measurements, cumulative integrity and PHY counters, per-flag interval counts, and the CFO histogram. `dwell_observed_seconds` is the elapsed sample-index span from the scheduled start through the last accepted sample. Validity bit positions 0 through 8 are partial, discontinuity, queue loss, possible clipping, insufficient noise, unsupported PHY, timeout, settings change, and untimestamped IQ. Unavailable measurements export as empty numeric fields. The MAC inventory CSV retains its schema.

## Switching between Wi-Fi and spectrum

Enable **Monitor spectrum** to keep the Spectrum Plot open and updating. Frequency, sample rate, gain and FFT size can be changed during monitoring. On a scan request the plot holds its last displayed bins, averaging history and RF axes. It shows **Spectrum paused — Wi-Fi scanning** while the scanner owns the receiver. Completion, cancellation and channel errors that permit cleanup restore the manual RF settings and start a fresh spectrum session. **Spectrum live** requires a complete FFT from that session. Turning monitoring off during a scan cancels automatic resume. On a terminal failure the last frame and error remain visible. **Retry spectrum** starts a new bounded attempt.

### Why a clean stop could lead to zero IQ

In the reported X310 trace the scan received 250 million samples. The next continuous session returned seven timeouts and three overruns before receiving any IQ. On the previous main revision, the constructor created one streamer for the lifetime of the device. Each continuous start reused it. Ten empty reads ended reception regardless of elapsed time, and two quiet drain reads allowed the controller to return to Idle. Replaying that sequence on the old code reproduces the zero-sample termination. The trace cannot identify which event inside the radio, transport or host triggered the first overrun. [Previous streamer creation and start](https://github.com/nairary/vorot/blob/a5b940a62fd115fbb13214fb8f96d64c0977161f/Source/USRPDevice.cpp#L183-L220) · [Previous drain and failure threshold](https://github.com/nairary/vorot/blob/a5b940a62fd115fbb13214fb8f96d64c0977161f/Source/RxStream.h#L154-L182) · [Previous Idle transition](https://github.com/nairary/vorot/blob/a5b940a62fd115fbb13214fb8f96d64c0977161f/Source/RxLifecycle.h#L90-L125)

UHD 4.10 can return cached metadata on a later read. RFNoC can stop producers following an overrun and schedule a continuous restart 50 ms into the future. The old drain could finish after two 20 ms timeouts. Those reads established only that the host buffer was quiet at that point. The previous code also issued STOP after each finite burst and again at session cleanup. On the X310 radio core a completed finite burst stops at its sample count, and an immediate STOP clears queued commands when a burst is interrupted. [UHD metadata cache](https://github.com/EttusResearch/uhd/blob/2af4ddb96219a99d2300804830e0971f79557b23/host/lib/include/uhdlib/transport/rx_streamer_impl.hpp#L145-L193) · [RFNoC overrun handling](https://github.com/EttusResearch/uhd/blob/2af4ddb96219a99d2300804830e0971f79557b23/host/lib/rfnoc/rfnoc_rx_streamer.cpp#L299-L334) · [Timed radio restart](https://github.com/EttusResearch/uhd/blob/2af4ddb96219a99d2300804830e0971f79557b23/host/lib/rfnoc/radio_control_impl.cpp#L105-L124) · [X310 radio command handling](https://github.com/EttusResearch/uhd/blob/2af4ddb96219a99d2300804830e0971f79557b23/fpga/usrp3/lib/rfnoc/blocks/rfnoc_block_radio/radio_rx_core.v#L171-L184)

One worker finishes the current session, drains residual data and metadata, releases the streamer's RFNoC graph connections, restores scan settings and then starts the next owner. A timestamped finite EOB completes its command. An unfinished finite burst or a continuous session receives one immediate STOP. Each new session gets its own streamer generation. A timed continuous start sets a hardware timestamp boundary. Only samples at or after that boundary can start the new FFT or Wi-Fi segment. [UHD RX streamer creation and disconnect callback](https://github.com/EttusResearch/uhd/blob/2af4ddb96219a99d2300804830e0971f79557b23/host/lib/usrp/multi_usrp_rfnoc.cpp#L325-L408)

The receive watchdog allows 750 ms for the first usable IQ, including the 50 ms timed-start lead, and 500 ms without progress once IQ has arrived. Recovery first recreates the streamer on the same device. A second failure releases the device and reopens the original motherboard by serial, reapplies RF settings and creates another streamer. Both repairs share one budget for a continuous session or an entire scan. A stalled scan retains the partial dwell and retries the affected channel on a new segment. Fatal metadata ends the affected session with the UHD error. Exhaustion or failed final cleanup leaves the controller Faulted. A new explicit start can retry after the radio is reachable.

### X310 validation on Windows

The cloud tests use a scripted transport. Validation of RFNoC timing, link recovery and sustained throughput requires a physical X310 and UBX-160 with UHD 4.10.

1. Build the Visual Studio 2026 x64 Release project. Record the motherboard serial, UHD version, FPGA image and Ethernet link rate with `uhd_usrp_probe`. Capture the application's console log. Use the default full channel plans and a known receive signal visible at the chosen manual center frequency.
2. Set a manual rate different from 20 MS/s, select a gain and FFT size, enable averaging and **Monitor spectrum**. Record the actual RF settings, the first IQ count and latency, and the first new FFT generation. Change frequency, gain, rate and FFT size during live reception and verify the expected peak and bin count.
3. Run 20 full **Scan Wi-Fi 2.4 GHz** scans, each followed by an automatic spectrum resume. Repeat with 20 full **Scan Wi-Fi 5 GHz** scans. Then alternate bands for at least ten more transitions. At each scan record the frozen peak, axes and paused label. On each resume require a new generation, positive first IQ, a first new FFT in that generation and movement of the live plot. Record any repair attempts. Check that the manual RF readbacks and display settings match.
4. Press **Stop Scan** during tuning and during early, middle and last channels. Repeat both bands. Verify that reception resumes, that completed and partial observations remain in the inventory and that CSV export agrees with the displayed results. Repeat once with monitoring disabled during the scan and verify that the radio stays idle. Rapidly repeat the scan and stop buttons during a handoff and check that only one owner issues commands.
5. On an isolated test link, interrupt the host RX data path long enough to observe a no-IQ deadline and restore it during a repair. Record streamer generations, first IQ latency and the recovered FFT. For a persistent interruption, verify a bounded failure, the frozen plot and the explicit error. Restore connectivity and use **Retry spectrum** in the same application process. Stop the final run and retain the per-session sample, FFT, timeout, overrun and sequence-error totals.

## Protection Test

Open **Protection Test** with the USRP connected. Choose a band and **Channel scan** for the same ordered plan as the Wi-Fi scanner, including any `wifi_scan_channels.txt` override. It records 500 ms per channel. Choose **Fixed channel** for a single timed 5, 10 or 30 second acquisition, with power and decoding shown in roughly half-second bins. **Record Baseline** and **Record Protection Active** each ask for confirmation of the manually set condition. Confirm a new recording to replace an existing condition. If it ends before a dwell is recorded, the prior data stays available. **New Experiment** starts a new pair with editable acquisition settings.

The first recording fixes the plan, requested RX gain, clipping thresholds and sc16 reference for the experiment. Each recording reads the actual frequency, sample rate, gain, RX channel, antenna, subdevice and serials from UHD. Profiles and per-channel readbacks must match for deltas. The capture uses the existing Wi-Fi acquisition and decoder with the same RX owner as the normal scan. Spectrum monitoring freezes during recording and resumes after cleanup if enabled. The ordinary scan inventory stays available alongside the independent experiment results.

### Reading the results

**Compare Results** shows raw measurements and active-minus-baseline deltas by channel, including channels with no verified MAC frames. Select a channel for integrity, validity and individual attempt reports. A retry keeps both attempts. The table and plots select the attempt with the most accepted IQ, preferring the newest on a tie. Channels without a recorded dwell are shown as unavailable.

- **All-window Power P10/P50/P90** use all complete valid 256-sample windows, including recognizable packets. Windows interrupted by a gap are excluded. Percentiles interpolate in linear power. Mean window power averages the same distribution. Mean IQ power also includes accepted samples outside complete windows. The digital reference is `(I² + Q²) / 32768²` for sc16. A value of one corresponds to 0 dBFS-like. Linear zero remains available in JSON, with its log-scale display shown as N/A.
- **Quiet-window Noise P10** uses the existing packet-masked estimator and requires at least 32 eligible windows. It is a received background estimate in the selected band. Amplitude metrics use the same digital reference across conditions.
- **Energy activity** is the fraction of valid windows strictly above the displayed threshold. Choose a shared threshold from −115 to +3.5 dBFS-like in 0.5 dB steps, or use a Baseline reference channel's all-window P10 plus an offset rounded to that grid. Stored bucket counts let both conditions be recalculated at exactly the same supported threshold. It measures digital energy occupancy at the SDR.
- **Rates** use accepted IQ samples divided by actual sample rate. The FCS pass percentage uses the decoder's FCS-checked MPDUs. Verified MPDU rates use the deduplicated MAC results. The PHY funnel uses observed rates at each stage, and one PPDU can contribute multiple MPDUs. The fixed-channel series assigns decoder events to the receive block that completed their processing. No accepted IQ means unavailable rates. A capture with accepted IQ and zero verified MPDUs has a verified rate of zero. SNR is available only for eligible packet and noise measurements. Unique TA and RA counts are separate and are lower bounds if the inventory limit is reached.
- **Validity** reports partial acquisition, clipped IQ pairs, known timestamp loss, unknown loss events, sequence errors, timeouts and decoder queue drops. Flags remain attached to the raw values. Clipping and incomplete acquisitions reduce comparison reliability. The results describe observations made by this SDR, and the external client observations are recorded separately.

**Save Experiment** writes a new directory under `protection_tests`. Its `experiment.json` holds the schema and measurement software version, settings, timestamps, both captures, individual attempts, linear power summaries, threshold counts, time series, validity and optional observations. It also writes `comparison.csv` and `measurements.csv`. The former has one row per channel and metric. The latter includes every acquisition attempt with the selected primary marked. Empty CSV cells represent unavailable values. Enter the experiment directory or JSON path and choose **Load Experiment** to recalculate the views. **Export CSV** creates a new pair of tables at the current shared threshold. The vendored JSON parser is PicoJSON at revision [111c9be](https://github.com/kazuho/picojson/tree/111c9be5188f7350c2eac9ddaedd8cca3d7bf394), with the BSD license in the header.

### Hardware check

On the X310/UBX-160 with UHD 4.10, use a known stationary source and keep antenna placement and RX settings fixed. With monitoring enabled, record Baseline and Active for each band. Confirm matching UHD readbacks, channel order, spectrum freeze and a fresh FFT after each condition. Compare two recordings taken under one stable condition to characterize repeatability before changing protection state. Repeat the fixed-channel run at 5, 10 and 30 seconds and inspect accepted IQ time, overflows, decoder queue drops and clipping. Cancel a recording and verify the partial attempt, the other condition and automatic spectrum resume. Save, reload and export at a Baseline-derived threshold, then verify both columns use that threshold. The offline fixtures exercise the capture and reporting code with mock UHD. The hardware check is required for claims about real received power and timing.

## Run offline tests

Build the receiver tests with CMake 3.20 or newer, a C++20 compiler, and the FFTW single-precision development files. The test target runs without UHD, SDR hardware, and the GUI.

```sh
cmake -S tests -B build/wifi-tests -DCMAKE_BUILD_TYPE=Release
cmake --build build/wifi-tests --config Release
ctest --test-dir build/wifi-tests -C Release --output-on-failure
```

If CMake needs explicit FFTW paths, pass `-DFFTW3_INCLUDE_DIR=<directory containing fftw3.h>` and `-DFFTW3F_LIBRARY=<FFTW single-precision library>` at configuration. On Windows with a DLL build of FFTW, add the directory containing `libfftw3f-3.dll` to `PATH` before running CTest.

The receiver suites exercise BCC and descrambling, MAC address roles and FCS, byte-for-byte DATA recovery, and the threaded receive worker. The worker tests add CFO, AWGN, multipath, and timing offsets to the reference IQ, deliver it across uneven blocks, and verify typed failure counts, gap handling, and bounded histories. Scan and continuous diagnostics tests cover a full 500 ms timed capture, retuning, clipping and DC, noise and SNR, timestamped loss, FCS and PPDU/MPDU counts, MAC deduplication, and CSV contents. RX lifecycle and continuity tests use mocked UHD metadata and real FFTW spectrum output. They include Wi-Fi → Spectrum → Wi-Fi switching with diagnostics active, short reads, receiver overruns, sequence errors, timestamps, and unsettled or missing data.

The `rx_device_handoffs`, `rx_device_transport` and `rx_device_cancellation` tests compile the production `USRPDevice.cpp`, scanner, PHY decoder and FFTW path against a scripted UHD interface. The handoff test runs 40 alternating band scans, preserves a decoded MAC inventory and compares raw and averaged FFTs during the scan and resume. A short timed fixture with a timestamp gap keeps the repeated test fast. The transport tests inject cached errors, old IQ, starvation, construction errors and a device-open failure. Cancellation tests hold the worker inside a UHD command while UI requests continue.

For an offline power-monitor benchmark, run the Release `wifi_scan_tests benchmark tests/vectors` executable with the working directory at the repository root. It reports the median of 11 passes over 10 million synthetic sc16 samples, including P10 calculation. On the cloud AMD EPYC 7763 with GCC 14.2, P10 took 8.9 ms, and P10 with all IQ quality metrics took 21.8 ms. The added 12.9 ms is about 2.6% of the 500 ms capture duration at 20 MS/s. This benchmark measures CPU cost on memory-resident input. Sustained UHD throughput and hardware overflow behavior require separate X310 measurements.

### Reference vectors

The checked-in vectors are deterministic, offline sc16 samples from an independent IEEE 802.11 waveform generator. `tests/vectors/packets.txt` records each packet's sample offset and length in `wifi20.sc16`, its declared format and rate, any deliberate fault, and the expected PSDU and individual MPDU bytes. FCS values for the synthetic MPDUs come from Python's `zlib.crc32`. The generator adjusts the upstream DATA cyclic prefixes for short-GI fixtures while preserving the generated signaling and useful symbols. [Waveform generator at the pinned revision](https://github.com/cloud9477/gr-ieee80211/tree/add75653e8de63361b9d3d34606eb8dc5b6029c5/tools)

Regeneration requires Python, NumPy and Matplotlib. Run from the repository root with `tests/generate_reference.py <path-to-pinned-gr-ieee80211/tools>` using Python. Normal test runs use the checked-in vectors.
