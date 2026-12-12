#pragma once

#include "d455_pipeline.hpp"

#include <onnxruntime_cxx_api.h>
#include <opencv2/core.hpp>
#include <opencv2/objdetect.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace realsense_d455_ns {

// Strictly rigid upper-face / craniofacial MediaPipe FaceMesh 468-pt indices.
// Excludes all jaw, chin, and mouth landmarks so speech and smiling do not
// perturb head pose.
inline constexpr std::array<int, 18> kRigidLandmarkIndices = {
    1,   // Nose tip
    4,   // Nose apex
    2,   // Subnasale (rigid nasal septum base)
    6,   // Nasion (upper nose bridge)
    197, // Mid nose bridge
    195, // Lower nose bridge
    168, // Glabella
    98,  // Left alar crease
    327, // Right alar crease
    33,  // Left outer eye corner
    133, // Left inner eye corner
    263, // Right outer eye corner
    362, // Right inner eye corner
    70,  // Left upper orbital rim
    300, // Right upper orbital rim
    127, // Left upper temple / zygomatic arch
    356, // Right upper temple / zygomatic arch
    10   // Upper forehead midline
};

enum class TrackingState
{
    Initializing,
    Calibrating,
    Tracking,
    HoldLoss,
    PilotAway,
    DecayingNeutral
};

struct LandmarkVisual
{
    cv::Point2f uv { 0.0f, 0.0f };
    float depth_cm = 0.0f;
    bool valid = false;
};

struct PoseSolveResult
{
    // OpenTrack 6DOF pose: [TX, TY, TZ (cm), Yaw, Pitch, Roll (deg)]
    std::array<double, 6> pose { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    TrackingState state = TrackingState::Initializing;
    bool is_clip_mode = false;
    int valid_landmarks = 0;
    int total_landmarks = static_cast<int>(kRigidLandmarkIndices.size());
    int calib_progress = 0;
    int calib_target = 30;
    float median_depth_cm = 0.0f;
    double inference_ms = 0.0;
    cv::Rect2f face_roi {};
    bool has_face_roi = false;
    std::array<LandmarkVisual, kRigidLandmarkIndices.size()> landmarks {};
    std::array<LandmarkVisual, 3> clip_leds {};
    std::vector<cv::Point2f> clip_candidate_blobs {};
};

class MetricPoseSolver
{
public:
    static constexpr int kMeshInputSize = 192;
    static constexpr int kNumMeshLandmarks = 468;
    static constexpr int kMeshOutputFloats = kNumMeshLandmarks * 3; // 1404
    static constexpr float kMinDepthM = 0.25f;
    static constexpr float kMaxDepthM = 1.50f;
    static constexpr float kPilotAwayCm = 120.0f;
    static constexpr int kMinValidLandmarks = 6;
    static constexpr double kMaxPosJumpCm = 15.0;
    static constexpr double kMaxAngJumpDeg = 25.0;
    static constexpr double kHoldDurationSec = 1.5;

    MetricPoseSolver() = default;
    ~MetricPoseSolver() = default;

    bool initialize(const std::string& landmark_model_path,
                    const std::string& yunet_model_path,
                    int num_threads,
                    std::string& out_error);

    void set_imu_level_matrix(const cv::Matx33f& R_level);
    void set_neck_offset_cm(double neck_offset_cm);
    void set_adaptive_filter(bool enabled, int strength_0_100);

    // Trigger neutral 3D landmark template recalibration (30 frames on start,
    // 10 frames on Center hotkey for instant response).
    void request_recalibrate(int target_frames = 30);

    PoseSolveResult process(const D455FrameBundle& frame);

private:
    bool detect_face_yunet(const cv::Mat& bgr, cv::Rect2f& out_roi);
    bool run_facemesh(const cv::Mat& bgr,
                      const cv::Rect2f& roi,
                      std::array<cv::Point2f, kRigidLandmarkIndices.size()>& out_rigid_uv,
                      cv::Rect2f& out_next_roi);
    float sample_median_depth_m(const cv::Mat& depth_u16,
                                float depth_scale,
                                float u,
                                float v) const;

    // ONNX Runtime resources (declaration order ensures env outlives session)
    Ort::Env env_ { nullptr };
    Ort::MemoryInfo mem_info_ { nullptr };
    std::unique_ptr<Ort::Session> mesh_session_;
    Ort::RunOptions run_opts_ { nullptr };

    std::string mesh_input_name_;
    std::string mesh_output_name_;
    std::array<const char*, 1> input_names_ { nullptr };
    std::array<const char*, 1> output_names_ { nullptr };

    // Pre-allocated zero-heap-allocation inference buffers
    std::vector<float> input_buf_;
    std::vector<float> output_buf_;
    Ort::Value input_tensor_ { nullptr };
    Ort::Value output_tensor_ { nullptr };

    // Pre-allocated OpenCV scratch buffers
    cv::Mat detect_small_;
    cv::Mat crop_resized_;

    // YuNet face detector (OpenCV objdetect)
    cv::Ptr<cv::FaceDetectorYN> yunet_;
    cv::Size yunet_input_size_ { 424, 240 };

    // Geometry & calibration state
    cv::Matx33f R_level_ = cv::Matx33f::eye();
    double neck_offset_cm_ = 10.0;

    bool has_roi_ = false;
    cv::Rect2f tracked_roi_ {};
    int consecutive_mesh_failures_ = 0;

    // Neutral 3D template P_0 in right-handed Pilot Frame (cm)
    bool calibrated_ = false;
    int calib_target_ = 30;
    int calib_count_ = 0;
    std::array<cv::Vec3d, kRigidLandmarkIndices.size()> calib_sum_ {};
    std::array<int, kRigidLandmarkIndices.size()> calib_obs_ {};
    std::array<cv::Vec3d, kRigidLandmarkIndices.size()> template_p0_ {};
    std::array<bool, kRigidLandmarkIndices.size()> template_valid_ {};

    // Spike, adaptive 1-Euro filter & loss-hold state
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

        double filter(double x, double dt, double min_cutoff, double beta, double d_cutoff = 1.0) noexcept;
    };

    bool adaptive_filter_enabled_ = true;
    int smoothing_strength_ = 60;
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
