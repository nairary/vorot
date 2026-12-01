#pragma once
#include "RxDiagnostics.h"
#include <cstddef>
#include <complex>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <span>
#include <stdexcept>
#include <vector>

struct IqBlock {
    std::vector<std::complex<int16_t>> samples; // сохранённые данные
    uint64_t first = 0, // номер первого сэмпла блока. Нужен для проверки непрерывности обработки данных
        segment = 0,    // порядковый номер сегмента, если в usrp было переполнение
        token = 0;      // счётчик включения и выключения потока с usrp
    bool discontinuity = false;
    bool end_of_dwell = false;
    rx::SegmentContext context{};
};
// Single producer, single consumer. Drop newest, never wait for free space.
// The next accepted block carries the gap marker, even if no more data arrives yet.
class IqQueue {
public:
    struct Stats { uint64_t dropped_samples = 0, overflows = 0; size_t queued = 0; };

    explicit IqQueue(size_t capacity = 32) : capacity_(capacity) {
        if (!capacity) throw std::invalid_argument("zero queue capacity");
    }

    bool push(std::span<const std::complex<int16_t>> samples, uint64_t first, uint64_t segment, bool gap = false, uint64_t token = 0,
              const rx::SegmentContext& context = {}) {
        std::lock_guard lock(mutex_);
        if (closed_) return false;
        if (payloads_ >= capacity_) {
            dropped_ += samples.size(); ++overflows_; gap_ = true; return false;
        }
        queue_.push_back({{samples.begin(),samples.end()},first,segment,token,gap || gap_,false,context});
        ++payloads_;
        gap_ = false; cv_.notify_one(); return true;
    }

    // The receive owner submits one terminal marker after the last dwell block.
    // It must reach the consumer even if the last data block was dropped.
    void endDwell(uint64_t segment, uint64_t token, bool discontinuity = false) {
        std::lock_guard lock(mutex_);
        IqBlock marker;
        marker.segment = segment;
        marker.token = token;
        marker.end_of_dwell = true;
        marker.discontinuity = discontinuity || gap_;
        queue_.push_back(std::move(marker));
        gap_ = false;
        cv_.notify_one();
    }

    // At most one break marker between payloads. Control markers do not
    // consume IQ capacity, and consecutive ones coalesce.
    void breakSegment(uint64_t segment, uint64_t token) {
        std::lock_guard lock(mutex_);
        if (closed_ || (!queue_.empty() && queue_.back().end_of_dwell))
            return;
        IqBlock marker;
        marker.segment = segment;
        marker.token = token;
        marker.end_of_dwell = true;
        marker.discontinuity = true;
        queue_.push_back(std::move(marker));
        cv_.notify_one();
    }

    bool pop(IqBlock& block) {
        std::unique_lock lock(mutex_);
        cv_.wait(lock,[&]{return closed_ || !queue_.empty();});
        if (queue_.empty()) return false;
        block = std::move(queue_.front()); queue_.pop_front();
        payloads_ -= !block.end_of_dwell;
        return true;
    }

    void discardPending() { std::lock_guard lock(mutex_); queue_.clear(); payloads_ = 0; gap_ = false; }

    void close() { std::lock_guard lock(mutex_); closed_ = true; cv_.notify_all(); }

    Stats stats() const { std::lock_guard lock(mutex_); return {dropped_,overflows_,payloads_}; }

private:
    const size_t capacity_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<IqBlock> queue_;
    size_t payloads_ = 0;
    bool closed_ = false, gap_ = false;
    uint64_t dropped_ = 0, overflows_ = 0;
};
