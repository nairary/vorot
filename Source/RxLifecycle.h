#pragma once

#include <atomic>
#include <exception>
#include <functional>
#include <iostream>
#include <mutex>
#include <string>
#include <syncstream>
#include <thread>

namespace rx {

enum class State { Idle, WiFiReceiving, WiFiScanning, SpectrumReceiving, Stopping, Faulted };

inline const char* name(State state)
{
    switch (state)
    {
    case State::Idle: return "Idle";
    case State::WiFiReceiving: return "Wi-Fi reception";
    case State::WiFiScanning: return "Wi-Fi scan";
    case State::SpectrumReceiving: return "Spectrum";
    case State::Stopping: return "Stopping";
    case State::Faulted: return "Faulted";
    }
    return "Unknown";
}

inline bool canStart(State state)
{
    return state == State::Idle || state == State::Faulted;
}

// One owner for the receive thread, including stream commands and final
// cleanup. The worker never takes thread_mutex_, including during shutdown.
class Lifecycle
{
public:
    using Work = std::function<void(std::stop_token)>;
    using Quiesce = std::function<void()>;
    using Finish = std::function<void(bool, const std::string&)>;

    ~Lifecycle() { stopAndJoin(); }

    State state() const { return state_.load(); }

    std::string error() const
    {
        std::lock_guard lock(error_mutex_);
        return error_;
    }

    bool start(State requested, Work work, Quiesce quiesce, Finish finish = {})
    {
        std::lock_guard lock(thread_mutex_);
        const auto previous = state();
        std::osyncstream(std::clog) << "[RX] Requested " << name(requested)
                                   << " | current " << name(previous) << '\n';
        if (!canStart(previous))
            return false;
        join();

        setError({});
        state_.store(requested);
        try
        {
            thread_ = std::jthread([this, requested, previous, work = std::move(work),
                                    quiesce = std::move(quiesce), finish = std::move(finish)](std::stop_token stop) {
                std::osyncstream(std::clog) << "[RX] " << name(requested) << " worker started\n";
                std::string issue;
                bool prepared = true;
                try
                {
                    if (previous == State::Faulted)
                    {
                        prepared = false;
                        quiesce();
                        prepared = true;
                    }
                    work(stop);
                }
                catch (const std::exception& e)
                {
                    issue = e.what();
                }

                state_.store(State::Stopping);
                std::osyncstream(std::clog) << "[RX] " << name(requested) << " stopping\n";
                bool clean = prepared;
                if (prepared)
                {
                    try
                    {
                        quiesce();
                    }
                    catch (const std::exception& e)
                    {
                        clean = false;
                        if (!issue.empty())
                            issue += ". ";
                        issue += std::string("RX cleanup: ") + e.what();
                    }
                }

                try
                {
                    if (finish)
                        finish(stop.stop_requested(), issue);
                }
                catch (const std::exception& e)
                {
                    if (!issue.empty())
                        issue += ". ";
                    issue += e.what();
                }
                setError(issue);
                const auto completed = clean ? State::Idle : State::Faulted;
                std::osyncstream(std::clog) << "[RX] " << name(requested) << " worker stopped | "
                    << name(completed) << (issue.empty() ? "" : " | ") << issue << '\n';
                state_.store(completed);
            });
            return true;
        }
        catch (const std::exception& e)
        {
            setError(e.what());
            state_.store(previous);
            return false;
        }
    }

    void requestStop(State session)
    {
        std::lock_guard lock(thread_mutex_);
        if (state_.compare_exchange_strong(session, State::Stopping))
            thread_.request_stop();
    }

    void stopAndJoin()
    {
        std::lock_guard lock(thread_mutex_);
        auto expected = state();
        if (!canStart(expected) && expected != State::Stopping)
            state_.compare_exchange_strong(expected, State::Stopping);
        thread_.request_stop();
        join();
    }

private:
    void setError(std::string message)
    {
        std::lock_guard lock(error_mutex_);
        error_ = std::move(message);
    }

    void join()
    {
        if (thread_.joinable())
        {
            thread_.join();
            std::osyncstream(std::clog) << "[RX] Previous worker joined\n";
        }
    }

    std::atomic<State> state_ = State::Idle;
    std::mutex thread_mutex_;
    std::jthread thread_;
    mutable std::mutex error_mutex_;
    std::string error_;
};

}
