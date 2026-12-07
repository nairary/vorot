#pragma once

#include <iostream>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <syncstream>

namespace rx {

// The RX owner tracks commands separately from UI/lifecycle state. A finite
// burst that delivered its own EOB needs a drain, but no further STOP command.
class StreamCommands
{
public:
    enum class Mode { Idle, Continuous, Finite, Draining };

    void begin(Mode mode)
    {
        if (mode_ != Mode::Idle)
            throw std::logic_error("Previous UHD command has not finished");
        mode_ = mode;
    }

    void finiteEnd()
    {
        if (mode_ == Mode::Finite)
            mode_ = Mode::Draining;
    }

    template<class Stop, class Drain>
    void quiesce(Stop stop, Drain drain)
    {
        if (mode_ == Mode::Idle)
            return;
        if (mode_ != Mode::Draining)
        {
            stop();
            mode_ = Mode::Draining;
        }
        drain();
        mode_ = Mode::Idle;
    }

private:
    Mode mode_ = Mode::Idle;
};

struct TransportError : std::runtime_error { using std::runtime_error::runtime_error; };
struct NoProgress : TransportError { using TransportError::TransportError; };
struct FatalMetadata : std::runtime_error { using std::runtime_error::runtime_error; };
struct RecoveryFailed : std::runtime_error { using std::runtime_error::runtime_error; };
enum class Repair { Streamer, Device };

// One budget per requested continuous session or whole scan, including time
// after the first successful read. Never reset it on a short-lived success.
class RecoveryBudget
{
public:
    template<class Reopen>
    void recover(std::stop_token stop, std::string issue, Reopen reopen)
    {
        while (!stop.stop_requested() && attempts_ < 2)
        {
            const auto step = ++attempts_ == 1 ? Repair::Streamer : Repair::Device;
            std::osyncstream(std::clog) << "[RX] Recovery attempt " << attempts_ << "/2 | "
                << (step == Repair::Streamer ? "recreate RX streamer" : "reopen USRP and RX streamer")
                << " | " << issue << '\n';
            try
            {
                reopen(step);
                return; // The next acquisition must still prove readiness with new IQ.
            }
            catch (const std::exception& e)
            {
                issue = e.what();
                std::osyncstream(std::clog) << "[RX] Recovery attempt " << attempts_ << " failed | " << issue << '\n';
            }
        }
        if (!stop.stop_requested())
            throw RecoveryFailed("UHD RX recovery exhausted after 2 attempts: " + issue);
    }

private:
    unsigned attempts_ = 0;
};

}
