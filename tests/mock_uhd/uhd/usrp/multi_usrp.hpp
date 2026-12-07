#pragma once

// The subset of UHD used by USRPDevice. Only rx_device_tests includes this path.
#include <cmath>
#include <complex>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace uhd {
class time_spec_t
{
public:
    time_spec_t(double seconds = 0) : seconds_(seconds) {}
    double get_real_secs() const { return seconds_; }
    int64_t to_ticks(double rate) const { return std::llround(seconds_ * rate); }
    static time_spec_t from_ticks(int64_t tick, double rate) { return tick / rate; }
    time_spec_t operator+(time_spec_t other) const { return seconds_ + other.seconds_; }
    time_spec_t operator-(time_spec_t other) const { return seconds_ - other.seconds_; }
private:
    double seconds_;
};

struct stream_cmd_t
{
    enum stream_mode_t { STREAM_MODE_START_CONTINUOUS, STREAM_MODE_STOP_CONTINUOUS, STREAM_MODE_NUM_SAMPS_AND_DONE };
    explicit stream_cmd_t(stream_mode_t mode) : stream_mode(mode) {}
    stream_mode_t stream_mode;
    size_t num_samps = 0;
    bool stream_now = true;
    time_spec_t time_spec;
};

struct rx_metadata_t
{
    enum code { ERROR_CODE_NONE, ERROR_CODE_TIMEOUT, ERROR_CODE_OVERFLOW, ERROR_CODE_BROKEN_CHAIN };
    code error_code = ERROR_CODE_NONE;
    bool out_of_sequence = false, end_of_burst = false, has_time_spec = false;
    time_spec_t time_spec;
    std::string strerror() const;
};

struct device_addr_t : std::map<std::string, std::string>
{
    explicit device_addr_t(const std::string& args = "") { (*this)["args"] = args; }
    std::string get(const std::string& key, const std::string& fallback) const
    {
        const auto it = find(key);
        return it == end() ? fallback : it->second;
    }
};
struct stream_args_t { stream_args_t(const char*, const char*) {} };

class rx_streamer
{
public:
    using sptr = std::shared_ptr<rx_streamer>;
    rx_streamer();
    ~rx_streamer();
    void issue_stream_cmd(const stream_cmd_t& cmd);
    size_t recv(std::complex<int16_t>* dst, size_t size, rx_metadata_t& md, double timeout);
private:
    const std::thread::id owner_ = std::this_thread::get_id();
    stream_cmd_t cmd_{stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS};
    int sequence_ = 0, residual_ = 0, tone_bin_ = 0;
    size_t offset_ = 0;
    bool starved_ = false;
};

namespace usrp {
class multi_usrp
{
public:
    using sptr = std::shared_ptr<multi_usrp>;
    static sptr make(const device_addr_t& address);
    ~multi_usrp();
    device_addr_t get_usrp_rx_info() const;
    void set_rx_freq(double hz);
    void set_rx_rate(double hz);
    void set_rx_gain(double db);
    double get_rx_freq() const;
    double get_rx_rate() const;
    double get_rx_gain() const;
    double get_master_clock_rate() const { return 200e6; }
    time_spec_t get_time_now() const;
    std::vector<std::string> get_rx_sensor_names() const { return {"lo_locked"}; }
    struct sensor { bool to_bool() const { return true; } };
    sensor get_rx_sensor(const char*) const { return {}; }
    rx_streamer::sptr get_rx_stream(const stream_args_t&);
};
}
}
