#pragma once

#include "RxTransport.h"

#include <atomic>
#include <cstdint>
#include <exception>
#include <functional>
#include <iostream>
#include <mutex>
#include <optional>
#include <utility>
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

enum class SpectrumState { Off, WaitingForFrame, Live, PausedForScan, Failed };

// Mode changes requested from the UI never wait for UHD. The owner finishes
// work, cleanup and result publication before entering the next session.
class Lifecycle
{
public:
    using Work = std::function<void(std::stop_token)>;
    using Quiesce = std::function<void()>;
    using Finish = std::function<void(bool, const std::string&)>;

    ~Lifecycle() { stopAndJoin(); }

    State state() const { return state_.load(); }
    SpectrumState spectrum() const { return spectrum_state_.load(); }

    std::string error() const
    {
        std::lock_guard lock(mutex_);
        return error_;
    }

    bool scanRequested() const
    {
        std::lock_guard lock(mutex_);
        return pending_scan_.has_value() || active_ == State::WiFiScanning;
    }

    bool start(State mode, Work work, Quiesce quiesce, Finish finish = {})
    {
        Session job{mode, std::move(work), std::move(quiesce), std::move(finish)};
        std::lock_guard thread_lock(thread_mutex_);
        std::lock_guard lock(mutex_);
        const auto previous = state();
        std::osyncstream(std::clog) << "[RX] Requested " << name(mode) << " | current " << name(previous) << '\n';
        if (mode == State::WiFiScanning && previous == State::SpectrumReceiving && spectrum_job_)
        {
            pending_scan_ = std::move(job);
            spectrum_state_ = SpectrumState::PausedForScan;
            std::osyncstream(std::clog) << "[RX] Spectrum paused for Wi-Fi scan\n";
            cancelActive();
            return true;
        }
        if (!canStart(previous))
            return false;
        // A terminal state is published under mutex_ only after all callbacks
        // have returned. The previous thread has no more work that needs it.
        if (thread_.joinable())
            thread_.join();
        if (mode == State::SpectrumReceiving)
            spectrum_job_ = job;
        else if (mode == State::WiFiScanning && spectrum_job_)
            spectrum_state_ = SpectrumState::PausedForScan;
        else if (spectrum_state_ == SpectrumState::Failed)
            disableSpectrum();
        enter(mode);
        try
        {
            thread_ = std::jthread([this, job = std::move(job), previous]() mutable {
                run(std::move(job), previous == State::Faulted);
            });
            return true;
        }
        catch (const std::exception& e)
        {
            error_ = e.what();
            active_ = State::Idle;
            state_ = previous;
            if (spectrum_job_)
                spectrum_state_ = SpectrumState::Failed;
            return false;
        }
    }

    void requestStop(State mode)
    {
        std::lock_guard lock(mutex_);
        if (mode == State::SpectrumReceiving)
            disableSpectrum(); // Also disables automatic resume during a scan.
        if (mode == State::WiFiScanning && pending_scan_)
        {
            pending_scan_.reset();
            if (spectrum_job_)
                spectrum_state_ = SpectrumState::WaitingForFrame;
            return;
        }
        if (active_ == mode)
            cancelActive();
    }

    // Replan FFTW off the UI thread with the radio stopped.
    void restartSpectrum()
    {
        std::lock_guard lock(mutex_);
        if (spectrum_job_ && state() == State::SpectrumReceiving)
        {
            spectrum_state_ = SpectrumState::WaitingForFrame;
            cancelActive();
        }
    }

    void spectrumRecovering()
    {
        auto live = SpectrumState::Live;
        spectrum_state_.compare_exchange_strong(live, SpectrumState::WaitingForFrame);
    }

    void spectrumFrameReady(uint64_t generation)
    {
        if (spectrum() != SpectrumState::WaitingForFrame)
            return;
        std::lock_guard lock(mutex_);
        if (state() != State::SpectrumReceiving)
            return;
        auto waiting = SpectrumState::WaitingForFrame;
        if (spectrum_state_.compare_exchange_strong(waiting, SpectrumState::Live))
            std::osyncstream(std::clog) << "[RX] Spectrum gen " << generation << " | first new FFT, display live\n";
    }

    // Blocking shutdown is reserved for destruction or an explicit join.
    void stopAndJoin()
    {
        std::lock_guard thread_lock(thread_mutex_);
        {
            std::lock_guard lock(mutex_);
            disableSpectrum();
            pending_scan_.reset();
            if (active_ != State::Idle)
                cancelActive();
        }
        if (thread_.joinable())
            thread_.join();
    }

private:
    struct Session
    {
        State mode;
        Work work;
        Quiesce quiesce;
        Finish finish;
    };

    // All calls to these three operations hold mutex_.
    void disableSpectrum()
    {
        spectrum_job_.reset();
        spectrum_state_ = SpectrumState::Off;
    }

    void cancelActive()
    {
        state_ = State::Stopping;
        stop_.request_stop();
    }

    void enter(State mode)
    {
        stop_ = std::stop_source{};
        error_.clear();
        active_ = mode;
        state_ = mode;
        if (mode == State::SpectrumReceiving)
            spectrum_state_ = SpectrumState::WaitingForFrame;
    }

    void run(Session job, bool retry_cleanup)
    {
        for (;;)
        {
            // Only this worker replaces stop_ while running. Requests can
            // concurrently call request_stop() on the same stop state.
            const auto stop = stop_.get_token();
            std::osyncstream(std::clog) << "[RX] " << name(job.mode) << " worker started\n";
            std::string issue;
            bool prepared = !retry_cleanup;
            bool hardware_fault = false;
            try
            {
                if (retry_cleanup)
                {
                    job.quiesce();
                    prepared = true;
                }
                job.work(stop);
            }
            catch (const RecoveryFailed& e)
            {
                issue = e.what();
                hardware_fault = true;
            }
            catch (const std::exception& e)
            {
                issue = e.what();
            }

            state_ = State::Stopping;
            if (prepared)
            {
                try { job.quiesce(); }
                catch (const std::exception& e)
                {
                    hardware_fault = true;
                    if (!issue.empty()) issue += ". ";
                    issue += std::string("RX cleanup: ") + e.what();
                }
            }
            try
            {
                if (job.finish)
                    job.finish(stop.stop_requested(), issue);
            }
            catch (const std::exception& e)
            {
                if (!issue.empty()) issue += ". ";
                issue += e.what();
            }

            std::lock_guard lock(mutex_);
            const auto completed = prepared && !hardware_fault ? State::Idle : State::Faulted;
            std::osyncstream(std::clog) << "[RX] " << name(job.mode) << " session finished | " << name(completed)
                                       << (issue.empty() ? "" : " | ") << issue << '\n';
            if (completed == State::Idle && pending_scan_)
            {
                job = std::move(*pending_scan_);
                pending_scan_.reset();
            }
            else if (completed == State::Idle && spectrum_job_ &&
                     (job.mode == State::WiFiScanning || (stop.stop_requested() && issue.empty())))
            {
                job = *spectrum_job_;
                std::osyncstream(std::clog) << "[RX] Restarting spectrum monitoring; waiting for fresh IQ and FFT\n";
            }
            else
            {
                pending_scan_.reset();
                active_ = State::Idle;
                error_ = std::move(issue);
                state_ = completed;
                if (spectrum_job_)
                    spectrum_state_ = SpectrumState::Failed;
                return;
            }
            retry_cleanup = false;
            enter(job.mode);
        }
    }

    std::atomic<State> state_{State::Idle};
    std::atomic<SpectrumState> spectrum_state_{SpectrumState::Off};
    mutable std::mutex mutex_;
    State active_ = State::Idle;
    std::optional<Session> spectrum_job_, pending_scan_;
    std::stop_source stop_;
    std::string error_;
    std::mutex thread_mutex_; // Only external start/join callers acquire this.
    std::jthread thread_;
};

}
