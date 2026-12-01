# Vorot

## Receive Wi-Fi frames

Choose **Turn on Wi-Fi detection** before starting the USRP stream, tune to the center of the Wi-Fi channel, and set the actual RX rate to **20 MS/s**. Select **Enable Wi-Fi detection**, then start the stream. The Wi-Fi worker consumes the sc16 samples from `GetWiFiData()`. Select the spectrum mode before starting a spectrum stream with `GetUSRPData()`.

The Wi-Fi table keeps the 64 most recent verified MPDUs. Each row shows the RX segment and inferred PPDU start sample, PHY, legacy rate or HT MCS, MAC addresses, frame type and subtype, MPDU length including FCS, and FCS status. The receiver and transmitter columns show RA and TA when present. SA and DA describe end-to-end addresses where the MAC header identifies them. The UI also reports the latest decode diagnostic. FCS validates the received frame bytes. The addresses come from the transmitted header.

| PHY | Supported configurations |
|---|---|
| Legacy OFDM | 20 MHz at 6, 9, 12, 18, 24, 36, 48 and 54 Mb/s |
| HT-mixed | HT20 MCS 0–7, one spatial stream, BCC, normal and short guard intervals, single MPDUs and HT A-MPDUs |

After a valid L-SIG, the decoder looks for the rotated HT-SIG constellation only when L-SIG can describe HT-mixed duration. It checks both HT-SIG symbols, CRC-8, reserved fields, and the advertised duration before decoding HT DATA. DSSS/CCK, HT greenfield, HT40, multiple spatial streams, STBC, LDPC, and newer PHY formats are outside the supported set. Bandwidth, coding, and stream limitations are reported when identified in HT-SIG. A gap resets in-flight reception.

MAC parsing covers management and data headers, four-address data, QoS and HT Control, ACK, CTS, RTS, PS-Poll, CF-End variants, basic/compressed/Multi-TID Block Ack and Block Ack Request, and Control Wrapper for supported carried frames. In an HT A-MPDU, each subframe has its own FCS check. An invalid delimiter ends extraction at that boundary. A bad FCS rejects that MPDU. The parser exposes the outer MAC header for A-MSDU and protected frames, with A-MSDU payload addresses and decryption outside its scope.

## Scan Wi-Fi channels

With the USRP connected and the manual stream stopped, select **Scan Wi-Fi 2.4 GHz** or **Scan Wi-Fi 5 GHz** in the Wi-Fi reception section. The scan uses the existing Wi-Fi receive path and one UHD RX streamer. It sets the actual rate to 20 MS/s and restores the manual rate and tuning afterward. **Stop Scan** ends acquisition and keeps the observations already received. **Clear Results** clears the scan tables while idle. **Export CSV** writes `mac_inventory.csv` and `channel_statistics.csv` into a new timestamped subdirectory of `wifi_scans` under the application's working directory.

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

Stop the manual stream or the scan before selecting the next RX mode. One USRP worker owns reads and stream commands. It leaves `Stopping` after the reader has finished, UHD has accepted `STOP_CONTINUOUS`, residual IQ and metadata have been drained, and any scan settings have been restored. The next start joins the previous worker. A failed stop or drain leaves the controller in `Faulted`. The next start retries cleanup before sending a start command.

The old manual Wi-Fi stop left the shared streamer's receive buffers undrained. The scan drained individual bursts to the first timeout and had no final cleanup gate after a failed burst stop or settings restore. UHD can hold both residual payload and cached errors across API calls. The old spectrum loop also dropped every short read, so successive valid fragments could leave the display without a new FFT frame. [UHD 4.10 receive and metadata cache implementation](https://github.com/EttusResearch/uhd/blob/2af4ddb96219a99d2300804830e0971f79557b23/host/lib/include/uhdlib/transport/rx_streamer_impl.hpp)

The stop path consumes residual payload and cached metadata until two reads time out without data. For early scan cancellation it orders STOP after the scheduled burst start, then drains before restoring frequency, rate and gain. The spectrum path starts with an empty `IqAccumulator` and display, combines short reads, and clears its pending IQ on an overflow, sequence error or burst boundary. Transition logs record the UHD commands, cleanup result, actual settings and receive totals. The driver streamer is reused across sessions.

## Run offline tests

Build the receiver tests with CMake 3.20 or newer, a C++20 compiler, and the FFTW single-precision development files. The test target runs without UHD, SDR hardware, and the GUI.

```sh
cmake -S tests -B build/wifi-tests -DCMAKE_BUILD_TYPE=Release
cmake --build build/wifi-tests --config Release
ctest --test-dir build/wifi-tests -C Release --output-on-failure
```

If CMake needs explicit FFTW paths, pass `-DFFTW3_INCLUDE_DIR=<directory containing fftw3.h>` and `-DFFTW3F_LIBRARY=<FFTW single-precision library>` at configuration. On Windows with a DLL build of FFTW, add the directory containing `libfftw3f-3.dll` to `PATH` before running CTest.

The receiver suites exercise BCC and descrambling, MAC address roles and FCS, byte-for-byte DATA recovery, and the threaded receive worker. The worker tests add CFO, AWGN, multipath, and timing offsets to the reference IQ, deliver it across uneven blocks, and verify typed failure counts, gap handling, and bounded histories. Scan and continuous diagnostics tests cover a full 500 ms timed capture, retuning, clipping and DC, noise and SNR, timestamped loss, FCS and PPDU/MPDU counts, MAC deduplication, and CSV contents. RX lifecycle and continuity tests use mocked UHD metadata and real FFTW spectrum output. They include Wi-Fi → Spectrum → Wi-Fi switching with diagnostics active, short reads, receiver overruns, sequence errors, timestamps, and unsettled or missing data.

For an offline power-monitor benchmark, run the Release `wifi_scan_tests benchmark tests/vectors` executable with the working directory at the repository root. It reports the median of 11 passes over 10 million synthetic sc16 samples, including P10 calculation. On the cloud AMD EPYC 7763 with GCC 14.2, P10 took 8.9 ms, and P10 with all IQ quality metrics took 21.8 ms. The added 12.9 ms is about 2.6% of the 500 ms capture duration at 20 MS/s. This benchmark measures CPU cost on memory-resident input. Sustained UHD throughput and hardware overflow behavior require separate X310 measurements.

### Reference vectors

The checked-in vectors are deterministic, offline sc16 samples from an independent IEEE 802.11 waveform generator. `tests/vectors/packets.txt` records each packet's sample offset and length in `wifi20.sc16`, its declared format and rate, any deliberate fault, and the expected PSDU and individual MPDU bytes. FCS values for the synthetic MPDUs come from Python's `zlib.crc32`. The generator adjusts the upstream DATA cyclic prefixes for short-GI fixtures while preserving the generated signaling and useful symbols. [Waveform generator at the pinned revision](https://github.com/cloud9477/gr-ieee80211/tree/add75653e8de63361b9d3d34606eb8dc5b6029c5/tools)

Regeneration requires Python, NumPy and Matplotlib. Run from the repository root with `tests/generate_reference.py <path-to-pinned-gr-ieee80211/tools>` using Python. Normal test runs use the checked-in vectors.
