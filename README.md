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

The receiver suites exercise BCC and descrambling, MAC address roles and FCS, byte-for-byte DATA recovery, and the threaded receive worker. The worker tests add CFO, AWGN, multipath and timing offsets to the reference IQ, deliver it across uneven blocks, and verify gap handling and the bounded frame history. Invalid L-SIG and HT-SIG, unsupported HT configurations, and corrupt FCS have dedicated vectors. The five scan suites cover channel plans, a full 500 ms timed capture with a mock radio, interruptions and loss, channel association and final-packet draining, PHY counters, noise and SNR, MAC deduplication, and CSV contents. Three RX lifecycle suites exercise repeated manual and scan transitions with a mock streamer, delayed residual IQ and metadata, interruption and receive failures, rapid start and stop, and real FFTW output from new samples.

### Reference vectors

The checked-in vectors are deterministic, offline sc16 samples from an independent IEEE 802.11 waveform generator. `tests/vectors/packets.txt` records each packet's sample offset and length in `wifi20.sc16`, its declared format and rate, any deliberate fault, and the expected PSDU and individual MPDU bytes. FCS values for the synthetic MPDUs come from Python's `zlib.crc32`. The generator adjusts the upstream DATA cyclic prefixes for short-GI fixtures while preserving the generated signaling and useful symbols. [Waveform generator at the pinned revision](https://github.com/cloud9477/gr-ieee80211/tree/add75653e8de63361b9d3d34606eb8dc5b6029c5/tools)

Regeneration requires Python, NumPy and Matplotlib. Run from the repository root with `tests/generate_reference.py <path-to-pinned-gr-ieee80211/tools>` using Python. Normal test runs use the checked-in vectors.
