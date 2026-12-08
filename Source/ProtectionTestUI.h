#pragma once

#include "ProtectionTest.h"
#include <future>

class USRPDevice;

class ProtectionTestUI
{
public:
    void show(USRPDevice* device);

private:
    struct FileResult
    {
        std::filesystem::path path;
        std::optional<protection::Experiment> loaded;
        std::string message;
    };

    void poll();
    void showResults();
    void record(USRPDevice& device, protection::Condition condition);

    protection::Experiment experiment_;
    std::future<protection::Capture> capture_;
    std::future<FileResult> file_job_;
    std::optional<protection::Condition> recording_;
    protection::Condition confirmation_ = protection::Condition::Baseline;
    int band_ = 0, mode_ = 0, fixed_channel_ = 0, duration_ = 0, result_channel_ = 0;
    float baseline_offset_db_ = 6;
    bool show_results_ = false;
    std::string location_, capture_status_, file_status_;
};
