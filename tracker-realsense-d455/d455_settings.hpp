#pragma once

#include "options/options.hpp"

namespace realsense_d455_ns {

using namespace options;

enum class TrackingMode : int
{
    FaceMesh = 0,
    TrackClipPro = 1,
};

enum class StreamMode : int
{
    LeftIR_90FPS = 0,
    RGBColor_60FPS = 1,
};

struct D455Settings : opts
{
    // Mode selector: Face Tracking (Depth + AI) OR TrackClip Pro LED Tracking (90 FPS Stereo IR)
    value<int> tracking_mode { b, "tracking-mode", static_cast<int>(TrackingMode::TrackClipPro) };

    // Face Tracking (Depth + AI FaceMesh) settings
    value<int> stream_mode { b, "stream-mode", static_cast<int>(StreamMode::LeftIR_90FPS) };
    value<bool> ir_emitter_enabled { b, "ir-emitter-enabled", true };
    value<int> laser_power_mw { b, "laser-power-mw", 150 };
    value<double> neck_offset_cm { b, "neck-offset-cm", 10.0 };
    value<int> num_threads { b, "onnx-threads", 2 };

    // TrackClip Pro LED Tracking (90 FPS Stereo IR) settings
    value<int> clip_ir_exposure_us { b, "clip-ir-exposure-us", 2000 };
    value<int> clip_ir_gain { b, "clip-ir-gain", 16 };
    value<int> clip_led_threshold { b, "clip-led-threshold", 180 };
    value<double> clip_offset_x_cm { b, "clip-offset-x-cm", -9.0 };
    value<double> clip_offset_y_cm { b, "clip-offset-y-cm", 0.0 };
    value<double> clip_offset_z_cm { b, "clip-offset-z-cm", -4.0 };

    // Shared settings
    value<bool> imu_leveling_enabled { b, "imu-leveling-enabled", true };
    value<bool> show_landmarks { b, "show-landmarks", true };
    value<bool> adaptive_filter_enabled { b, "adaptive-filter-enabled", true };
    value<int> smoothing_strength { b, "smoothing-strength", 60 }; // 0..100 (maps to 1-Euro min_cutoff)

    D455Settings() : opts("realsense-d455-tracker") {}
};

} // namespace realsense_d455_ns
