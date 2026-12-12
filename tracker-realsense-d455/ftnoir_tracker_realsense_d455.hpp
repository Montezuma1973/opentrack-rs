#pragma once

#include "clip_pose_solver.hpp"
#include "d455_pipeline.hpp"
#include "d455_settings.hpp"
#include "pose_solver.hpp"
#include "ui_d455_dialog.h"

#include "api/plugin-api.hpp"
#include "cv/video-widget.hpp"

#include <QHBoxLayout>
#include <QMutex>
#include <QThread>
#include <QTimer>

#include <array>
#include <atomic>
#include <future>
#include <memory>
#include <string>

namespace realsense_d455_ns {

struct D455Stats
{
    bool running = false;
    double fps = 0.0;
    double inference_ms = 0.0;
    int valid_landmarks = 0;
    int total_landmarks = 18;
    float depth_cm = 0.0f;
    float mount_pitch_deg = 0.0f;
    float mount_roll_deg = 0.0f;
    bool imu_valid = false;
    TrackingMode tracking_mode = TrackingMode::FaceMesh;
    StreamMode mode = StreamMode::LeftIR_90FPS;
    TrackingState state = TrackingState::Initializing;
    QString device_name;
};

class RealSenseD455Tracker final : protected QThread, public ITracker
{
    Q_OBJECT
public:
    RealSenseD455Tracker();
    ~RealSenseD455Tracker() override;

    module_status start_tracker(QFrame* frame) override;
    void data(double* data) override;
    bool center() override;

    D455Stats stats() const;
    void trigger_recalibration(int frames = 30);
    void update_live_options(bool emitter_enabled,
                             int laser_power_mw,
                             double neck_offset_cm,
                             int clip_exposure_us,
                             int clip_gain,
                             int clip_threshold,
                             double clip_offset_x_cm,
                             double clip_offset_y_cm,
                             double clip_offset_z_cm,
                             bool show_landmarks,
                             bool adaptive_filter_enabled,
                             int smoothing_strength);

protected:
    void run() override;

private:
    QString resolve_model_path(const QString& filename) const;
    void draw_preview_overlay(cv::Mat& bgr,
                              const PoseSolveResult& result,
                              double fps,
                              TrackingMode tracking_mode,
                              StreamMode mode,
                              int target_fps);

    D455Settings settings_;
    MetricPoseSolver face_solver_;
    ClipPoseSolver clip_solver_;

    std::unique_ptr<cv_video_widget> video_widget_;
    std::unique_ptr<QHBoxLayout> layout_;

    // Startup synchronization with worker thread (guarantees rs2::pipeline RAII lives on worker thread)
    std::unique_ptr<std::promise<std::string>> startup_promise_;
    TrackingMode requested_tracking_mode_ = TrackingMode::FaceMesh;
    StreamMode requested_mode_ = StreamMode::LeftIR_90FPS;
    bool requested_imu_leveling_ = true;

    // Live-updatable atomic controls (Face Tracking)
    std::atomic<bool> live_emitter_ { true };
    std::atomic<int> live_laser_power_ { 150 };
    std::atomic<double> live_neck_offset_cm_ { 10.0 };
    std::atomic<bool> emitter_dirty_ { false };

    // Live-updatable atomic controls (TrackClip Pro)
    std::atomic<int> live_clip_exposure_us_ { 2000 };
    std::atomic<int> live_clip_gain_ { 16 };
    std::atomic<int> live_clip_threshold_ { 180 };
    std::atomic<double> live_clip_offset_x_cm_ { -9.0 };
    std::atomic<double> live_clip_offset_y_cm_ { 0.0 };
    std::atomic<double> live_clip_offset_z_cm_ { -4.0 };
    std::atomic<bool> clip_ir_dirty_ { false };

    // Live-updatable atomic controls (Shared)
    std::atomic<bool> live_show_landmarks_ { true };
    std::atomic<bool> live_adaptive_filter_ { true };
    std::atomic<int> live_smoothing_strength_ { 60 };
    std::atomic<int> recalibrate_frames_ { 0 };

    mutable QMutex pose_mtx_;
    std::array<double, 6> latest_pose_ { 0, 0, 0, 0, 0, 0 };

    mutable QMutex stats_mtx_;
    D455Stats stats_ {};

    cv::Mat preview_buf_;
};

class RealSenseD455Dialog final : public ITrackerDialog
{
    Q_OBJECT

public:
    RealSenseD455Dialog();
    ~RealSenseD455Dialog() override = default;

    void register_tracker(ITracker* tracker) override;
    void unregister_tracker() override;

    void save() override;
    void reload() override;
    bool embeddable() noexcept override { return true; }
    void set_buttons_visible(bool x) override;

private slots:
    void doOK();
    void doCancel();
    void onRecalibrate();
    void pollStatus();
    void syncLiveControls();
    void updateModeVisibility();

private:
    Ui::D455Dialog ui_;
    D455Settings settings_;
    RealSenseD455Tracker* tracker_ = nullptr;
    QTimer status_timer_;
};

class RealSenseD455Metadata final : public Metadata
{
    Q_OBJECT

public:
    QString name() override { return tr("Intel RealSense D455"); }
    QIcon icon() override { return QIcon(":/icons/realsense-d455.svg"); }
};

} // namespace realsense_d455_ns
