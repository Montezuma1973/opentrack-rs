#pragma once

#include "options/options.hpp"

namespace realsense_d455_ns {

using namespace options;

enum class StreamMode : int
{
    LeftIR_90FPS = 0,
    RGBColor_60FPS = 1,
};

struct D455Settings : opts
{
    value<int> stream_mode { b, "stream-mode", static_cast<int>(StreamMode::LeftIR_90FPS) };
    value<bool> ir_emitter_enabled { b, "ir-emitter-enabled", true };
    value<int> laser_power_mw { b, "laser-power-mw", 150 };
    value<double> neck_offset_cm { b, "neck-offset-cm", 10.0 };
    value<bool> imu_leveling_enabled { b, "imu-leveling-enabled", true };
    value<int> num_threads { b, "onnx-threads", 2 };
    value<bool> show_landmarks { b, "show-landmarks", true };
    value<bool> adaptive_filter_enabled { b, "adaptive-filter-enabled", true };
    value<int> smoothing_strength { b, "smoothing-strength", 60 }; // 0..100 (maps to 1-Euro min_cutoff)

    D455Settings() : opts("realsense-d455-tracker") {}
};

} // namespace realsense_d455_ns
