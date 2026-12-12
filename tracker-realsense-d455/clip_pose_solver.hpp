#pragma once

#include "d455_pipeline.hpp"
#include "pose_solver.hpp"

#include <opencv2/core.hpp>

#include <array>
#include <chrono>
#include <vector>

namespace realsense_d455_ns {

// Dedicated 90 FPS Stereo IR 3-LED TrackClip Pro 6DOF pose solver.
// Uses sub-pixel intensity-weighted blob detection on Left + Right IR frames,
// exact factory-calibrated two-ray stereo 3D triangulation, invariant 3D triangle
// matching, Kabsch SVD rigid registration, and 3D clip-to-head pivot compensation.
class ClipPoseSolver
{
public:
    static constexpr float kMinDepthM = 0.25f;
    static constexpr float kMaxDepthM = 2.00f;
    static constexpr float kPilotAwayCm = 165.0f;
    static constexpr double kMaxPosJumpCm = 18.0;
    static constexpr double kMaxAngJumpDeg = 30.0;
    static constexpr double kHoldDurationSec = 1.5;

    ClipPoseSolver() = default;
    ~ClipPoseSolver() = default;

    void reset();
    void set_imu_level_matrix(const cv::Matx33f& R_level);
    void set_led_threshold(int threshold_0_255);
    void set_clip_offset_cm(double x_cm, double y_cm, double z_cm);
    void set_adaptive_filter(bool enabled, int strength_0_100);

    // Trigger neutral 3D triangle calibration (20 frames on start, 10 frames on Center)
    void request_recalibrate(int target_frames = 20);

    PoseSolveResult process(const D455FrameBundle& frame);

private:
    struct IrBlob
    {
        cv::Point2f uv { 0.0f, 0.0f };
        double flux = 0.0;
        int area = 0;
        uint8_t peak = 0;
    };

    struct StereoLedCandidate
    {
        cv::Vec3d p_pilot_cm { 0.0, 0.0, 0.0 };
        cv::Point2f uv_left { 0.0f, 0.0f };
        cv::Point2f uv_right { 0.0f, 0.0f };
        double ray_err_mm = 0.0;
        double flux = 0.0;
    };

    struct OneEuroAxis
    {
        bool initialized = false;
        double x_prev = 0.0;
        double dx_prev = 0.0;

        void reset() noexcept
        {
            initialized = false;
            x_prev = 0.0;
            dx_prev = 0.0;
        }

        double filter(double x, double dt, double min_cutoff, double beta, double d_cutoff = 1.5) noexcept;
    };

    void extract_blobs(const cv::Mat& ir_u8, std::vector<IrBlob>& out_blobs);
    bool triangulate_pair(const IrBlob& left,
                          const IrBlob& right,
                          const rs2_intrinsics& intr_l,
                          const rs2_intrinsics& intr_r,
                          const rs2_extrinsics& ext_r_to_l,
                          StereoLedCandidate& out_cand) const;
    void match_stereo_blobs(const std::vector<IrBlob>& left_blobs,
                            const std::vector<IrBlob>& right_blobs,
                            const D455FrameBundle& frame,
                            std::vector<StereoLedCandidate>& out_candidates) const;
    bool try_single_eye_p3p_fallback(const std::vector<IrBlob>& left_blobs,
                                     const D455FrameBundle& frame,
                                     std::array<cv::Vec3d, 3>& out_pts_pilot,
                                     std::array<cv::Point2f, 3>& out_uv_left) const;

    // Reusable OpenCV scratch buffers (zero per-frame allocations after first frame)
    cv::Mat mask_buf_;
    cv::Mat labels_buf_;
    cv::Mat stats_buf_;
    cv::Mat centroids_buf_;

    // Configuration
    cv::Matx33f R_level_ = cv::Matx33f::eye();
    int led_threshold_ = 180;
    cv::Vec3d clip_offset_cm_ { -9.0, 0.0, -4.0 };
    bool adaptive_filter_enabled_ = true;
    int smoothing_strength_ = 60;

    // Neutral 3D 3-LED template (0 = Top, 1 = Middle, 2 = Bottom)
    bool calibrated_ = false;
    int calib_target_ = 20;
    int calib_count_ = 0;
    std::array<cv::Vec3d, 3> calib_sum_ {};
    std::array<cv::Vec3d, 3> template_p0_ {};
    std::array<double, 3> template_edge_len_cm_ { 0.0, 0.0, 0.0 }; // L01, L12, L02

    // Temporal continuity & filtering state
    bool has_last_pts_ = false;
    std::array<cv::Vec3d, 3> last_pts_pilot_ {};
    cv::Vec3d last_clip_centroid_ { 0.0, 0.0, 0.0 };

    std::array<OneEuroAxis, 6> one_euro_ {};
    bool has_last_pose_ = false;
    std::array<double, 6> last_valid_pose_ { 0, 0, 0, 0, 0, 0 };
    std::array<double, 6> current_output_pose_ { 0, 0, 0, 0, 0, 0 };
    int consecutive_spike_rejects_ = 0;
    std::array<double, 6> spike_candidate_pose_ { 0, 0, 0, 0, 0, 0 };

    bool in_loss_ = false;
    std::chrono::steady_clock::time_point loss_start_time_ {};
    std::chrono::steady_clock::time_point last_process_time_ {};
};

} // namespace realsense_d455_ns
