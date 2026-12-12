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

struct D455StartConfig
{
    TrackingMode tracking_mode = TrackingMode::FaceMesh;
    StreamMode stream_mode = StreamMode::LeftIR_90FPS;
    bool ir_emitter_enabled = true;
    int laser_power_mw = 150;
    int clip_ir_exposure_us = 2000;
    int clip_ir_gain = 16;
};

struct D455FrameBundle
{
    cv::Mat visual_bgr;                  // 848x480 BGR image for solver/preview
    cv::Mat depth_u16;                   // 848x480 Z16 depth aligned to visual frame (FaceMesh mode)
    cv::Mat ir_left_u8;                  // 848x480 raw Y8 Left IR (TrackClipPro mode)
    cv::Mat ir_right_u8;                 // 848x480 raw Y8 Right IR (TrackClipPro mode)
    float depth_scale = 0.001f;
    rs2_intrinsics intrinsics {};        // Left IR or Color intrinsics
    rs2_intrinsics right_intrinsics {};  // Right IR intrinsics (TrackClipPro mode)
    rs2_extrinsics extrinsics_r_to_l {}; // Factory Right IR -> Left IR extrinsics
    double timestamp_ms = 0.0;
    bool is_stereo_ir = false;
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

    // Start streaming in requested tracking & stream mode. Locked to 848x480.
    bool start(const D455StartConfig& cfg, std::string& out_error);

    // Stop streaming deterministically and release D455 USB handles.
    void stop() noexcept;

    bool is_running() const noexcept { return running_; }
    TrackingMode active_tracking_mode() const noexcept { return tracking_mode_; }
    StreamMode active_mode() const noexcept { return mode_; }
    int active_fps() const noexcept { return active_fps_; }
    std::string device_name() const { return device_name_; }

    // Live-update IR emitter and laser power (0..360 mW) while streaming in FaceMesh mode.
    void apply_ir_emitter_options(bool enabled, int laser_power_mw) noexcept;

    // Live-update manual IR exposure (us) and gain while streaming in TrackClipPro mode.
    void apply_clip_ir_options(int exposure_us, int gain) noexcept;

    // Poll next frame bundle (timeout in ms). Returns std::nullopt on timeout.
    std::optional<D455FrameBundle> poll_frame(unsigned int timeout_ms = 1000);

private:
    rs2::pipeline pipe_;
    rs2::pipeline_profile profile_;
    std::unique_ptr<rs2::align> align_to_color_;
    rs2_intrinsics intrinsics_ {};
    rs2_intrinsics right_intrinsics_ {};
    rs2_extrinsics extrinsics_r_to_l_ {};
    float depth_scale_ = 0.001f;
    TrackingMode tracking_mode_ = TrackingMode::FaceMesh;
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
