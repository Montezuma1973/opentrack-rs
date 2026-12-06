#pragma once

#include "d455_settings.hpp"

#include <librealsense2/rs.hpp>
#include <librealsense2/rsutil.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <memory>
#include <optional>
#include <string>

namespace realsense_d455_ns {

struct D455FrameBundle
{
    cv::Mat visual_bgr;      // 848x480 BGR image (converted from Left Y8 IR or RGB BGR8)
    cv::Mat depth_u16;       // 848x480 Z16 depth aligned to visual frame
    float depth_scale = 0.001f;
    rs2_intrinsics intrinsics {};
    double timestamp_ms = 0.0;
};

struct ImuLevelResult
{
    cv::Matx33f R_level = cv::Matx33f::eye(); // Maps camera-frame coords -> world-horizontal camera frame
    float mount_pitch_deg = 0.0f;
    float mount_roll_deg = 0.0f;
    bool valid = false;
};

// Deterministic RAII wrapper around rs2::pipeline and optional rs2::align.
// Ensures pipe.stop() always executes on destruction or explicit stop()
// without leaving the D455 USB interface locked.
class D455Pipeline
{
public:
    static constexpr int kStreamWidth = 848;
    static constexpr int kStreamHeight = 480;
    static constexpr int kIrFps = 90;
    static constexpr int kRgbFps = 60;

    D455Pipeline() = default;
    ~D455Pipeline() noexcept { stop(); }

    D455Pipeline(const D455Pipeline&) = delete;
    D455Pipeline& operator=(const D455Pipeline&) = delete;

    // Sample BMI055 accelerometer at 100 Hz to compute camera mounting pitch/roll
    // and world-horizontal leveling rotation matrix. Safe to call before start().
    static ImuLevelResult sample_imu_gravity(std::string& out_info);

    // Start streaming in requested mode. Strictly locked to 848x480 (Min-Z safety).
    bool start(StreamMode mode,
               bool ir_emitter_enabled,
               int laser_power_mw,
               std::string& out_error);

    // Stop streaming deterministically and release D455 USB handles.
    void stop() noexcept;

    bool is_running() const noexcept { return running_; }
    StreamMode active_mode() const noexcept { return mode_; }
    int active_fps() const noexcept { return active_fps_; }
    std::string device_name() const { return device_name_; }

    // Live-update IR emitter and laser power (0..360 mW) while streaming.
    void apply_ir_emitter_options(bool enabled, int laser_power_mw) noexcept;

    // Poll next frame bundle (timeout in ms). Returns std::nullopt on timeout.
    std::optional<D455FrameBundle> poll_frame(unsigned int timeout_ms = 1000);

private:
    rs2::pipeline pipe_;
    rs2::pipeline_profile profile_;
    std::unique_ptr<rs2::align> align_to_color_;
    rs2_intrinsics intrinsics_ {};
    float depth_scale_ = 0.001f;
    StreamMode mode_ = StreamMode::LeftIR_90FPS;
    int active_fps_ = kIrFps;
    std::string device_name_;
    bool running_ = false;
    bool alternating_emitter_active_ = false;
    cv::Mat cached_laser_depth_;
    cv::Mat ir_enhanced_;
    cv::Ptr<cv::CLAHE> ir_clahe_;
};

} // namespace realsense_d455_ns
