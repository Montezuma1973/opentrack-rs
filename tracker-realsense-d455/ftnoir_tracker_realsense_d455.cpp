#include "ftnoir_tracker_realsense_d455.hpp"

#include "compat/check-visible.hpp"
#include "compat/library-path.hpp"

#include <QDebug>
#include <QDir>
#include <QFileInfo>
#include <QMutexLocker>

#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>

namespace realsense_d455_ns {

namespace {

const char* state_label(TrackingState s)
{
    switch (s)
    {
    case TrackingState::Initializing: return "SEARCHING";
    case TrackingState::Calibrating: return "CALIBRATING";
    case TrackingState::Tracking: return "TRACKING";
    case TrackingState::HoldLoss: return "HOLD";
    case TrackingState::PilotAway: return "PILOT AWAY";
    case TrackingState::DecayingNeutral: return "DECAYING";
    }
    return "IDLE";
}

cv::Scalar state_color_bgr(TrackingState s)
{
    switch (s)
    {
    case TrackingState::Tracking: return cv::Scalar(129, 185, 16);        // Emerald
    case TrackingState::Calibrating: return cv::Scalar(212, 182, 6);     // Cyan
    case TrackingState::HoldLoss: return cv::Scalar(11, 158, 245);       // Amber
    case TrackingState::PilotAway:
    case TrackingState::DecayingNeutral: return cv::Scalar(68, 68, 239); // Crimson
    case TrackingState::Initializing: return cv::Scalar(148, 163, 184);  // Slate
    }
    return cv::Scalar(200, 200, 200);
}

} // namespace

RealSenseD455Tracker::RealSenseD455Tracker() = default;

RealSenseD455Tracker::~RealSenseD455Tracker()
{
    requestInterruption();
    wait();
}

QString RealSenseD455Tracker::resolve_model_path(const QString& filename) const
{
    const QString candidates[] = {
        OPENTRACK_BASE_PATH + "/" + OPENTRACK_LIBRARY_PATH + "models/realsense-d455/" + filename,
        OPENTRACK_BASE_PATH + OPENTRACK_CONTRIB_PATH + "realsense-d455/" + filename,
        OPENTRACK_BASE_PATH + "/contrib/realsense-d455/" + filename,
    };

    for (const QString& p : candidates)
    {
        if (QFileInfo::exists(p))
            return QDir::toNativeSeparators(p);
    }
    return {};
}

module_status RealSenseD455Tracker::start_tracker(QFrame* frame)
{
    requested_tracking_mode_ = static_cast<TrackingMode>(static_cast<int>(settings_.tracking_mode));
    requested_mode_ = static_cast<StreamMode>(static_cast<int>(settings_.stream_mode));
    requested_imu_leveling_ = settings_.imu_leveling_enabled;

    live_emitter_.store(settings_.ir_emitter_enabled);
    live_laser_power_.store(settings_.laser_power_mw);
    live_neck_offset_cm_.store(settings_.neck_offset_cm);

    live_clip_exposure_us_.store(settings_.clip_ir_exposure_us);
    live_clip_gain_.store(settings_.clip_ir_gain);
    live_clip_threshold_.store(settings_.clip_led_threshold);
    live_clip_offset_x_cm_.store(settings_.clip_offset_x_cm);
    live_clip_offset_y_cm_.store(settings_.clip_offset_y_cm);
    live_clip_offset_z_cm_.store(settings_.clip_offset_z_cm);

    live_show_landmarks_.store(settings_.show_landmarks);
    live_adaptive_filter_.store(settings_.adaptive_filter_enabled);
    live_smoothing_strength_.store(settings_.smoothing_strength);

    if (requested_tracking_mode_ == TrackingMode::FaceMesh)
    {
        const QString mesh_path = resolve_model_path(QStringLiteral("face_landmark.onnx"));
        if (mesh_path.isEmpty())
            return error(tr("Missing facial landmark ONNX model (face_landmark.onnx)."));

        const QString yunet_path = resolve_model_path(QStringLiteral("face_detection_yunet_2023mar.onnx"));
        if (yunet_path.isEmpty())
            return error(tr("Missing face detector ONNX model (face_detection_yunet_2023mar.onnx)."));

        std::string init_err;
        if (!face_solver_.initialize(mesh_path.toStdString(),
                                     yunet_path.toStdString(),
                                     settings_.num_threads,
                                     init_err))
        {
            return error(QString::fromStdString(init_err));
        }

        face_solver_.set_neck_offset_cm(settings_.neck_offset_cm);
        face_solver_.set_adaptive_filter(settings_.adaptive_filter_enabled, settings_.smoothing_strength);
    }
    else
    {
        // TrackClip Pro Stereo IR mode: zero AI / ONNX initialization needed
        clip_solver_.reset();
        clip_solver_.set_led_threshold(settings_.clip_led_threshold);
        clip_solver_.set_clip_offset_cm(
            settings_.clip_offset_x_cm,
            settings_.clip_offset_y_cm,
            settings_.clip_offset_z_cm);
        clip_solver_.set_adaptive_filter(settings_.adaptive_filter_enabled, settings_.smoothing_strength);
    }

    if (frame)
    {
        frame->show();
        video_widget_ = std::make_unique<cv_video_widget>(frame);
        layout_ = std::make_unique<QHBoxLayout>();
        layout_->setContentsMargins(0, 0, 0, 0);
        layout_->addWidget(video_widget_.get());
        frame->setLayout(layout_.get());
        video_widget_->show();
    }

    startup_promise_ = std::make_unique<std::promise<std::string>>();
    auto startup_future = startup_promise_->get_future();

    start(QThread::HighPriority);

    const std::string err = startup_future.get();
    if (!err.empty())
    {
        requestInterruption();
        wait();
        return error(QString::fromStdString(err));
    }

    return status_ok();
}

void RealSenseD455Tracker::run()
{
    // Step 1: Optional BMI055 IMU gravity auto-leveling on worker thread before video start
    ImuLevelResult imu;
    if (requested_imu_leveling_)
    {
        std::string imu_info;
        imu = D455Pipeline::sample_imu_gravity(imu_info);
        qDebug() << "tracker-realsense-d455:" << QString::fromStdString(imu_info)
                 << "pitch:" << imu.mount_pitch_deg << "roll:" << imu.mount_roll_deg;
    }

    if (requested_tracking_mode_ == TrackingMode::FaceMesh)
        face_solver_.set_imu_level_matrix(imu.R_level);
    else
        clip_solver_.set_imu_level_matrix(imu.R_level);

    // Step 2: Deterministic RAII D455 pipeline owned exclusively by this worker thread
    D455Pipeline pipeline;
    D455StartConfig start_cfg;
    start_cfg.tracking_mode = requested_tracking_mode_;
    start_cfg.stream_mode = requested_mode_;
    start_cfg.ir_emitter_enabled = live_emitter_.load();
    start_cfg.laser_power_mw = live_laser_power_.load();
    start_cfg.clip_ir_exposure_us = live_clip_exposure_us_.load();
    start_cfg.clip_ir_gain = live_clip_gain_.load();

    std::string start_err;
    const bool started = pipeline.start(start_cfg, start_err);

    {
        QMutexLocker l(&stats_mtx_);
        stats_.running = started;
        stats_.tracking_mode = requested_tracking_mode_;
        stats_.total_landmarks = (requested_tracking_mode_ == TrackingMode::TrackClipPro) ? 3 : 18;
        stats_.mode = requested_mode_;
        stats_.imu_valid = imu.valid;
        stats_.mount_pitch_deg = imu.mount_pitch_deg;
        stats_.mount_roll_deg = imu.mount_roll_deg;
        stats_.device_name = QString::fromStdString(pipeline.device_name());
    }

    if (startup_promise_)
    {
        startup_promise_->set_value(started ? std::string {} : start_err);
    }

    if (!started)
        return;

    using Clock = std::chrono::steady_clock;
    auto prev_frame_time = Clock::now();
    double smoothed_fps = static_cast<double>(pipeline.active_fps());

    while (!isInterruptionRequested())
    {
        try
        {
            if (requested_tracking_mode_ == TrackingMode::FaceMesh)
            {
                if (emitter_dirty_.exchange(false))
                {
                    pipeline.apply_ir_emitter_options(live_emitter_.load(), live_laser_power_.load());
                }

                const int recalib = recalibrate_frames_.exchange(0);
                if (recalib > 0)
                {
                    face_solver_.request_recalibrate(recalib);
                }

                face_solver_.set_neck_offset_cm(live_neck_offset_cm_.load());
                face_solver_.set_adaptive_filter(live_adaptive_filter_.load(), live_smoothing_strength_.load());
            }
            else
            {
                if (clip_ir_dirty_.exchange(false))
                {
                    pipeline.apply_clip_ir_options(live_clip_exposure_us_.load(), live_clip_gain_.load());
                }

                const int recalib = recalibrate_frames_.exchange(0);
                if (recalib > 0)
                {
                    clip_solver_.request_recalibrate(recalib);
                }

                clip_solver_.set_led_threshold(live_clip_threshold_.load());
                clip_solver_.set_clip_offset_cm(
                    live_clip_offset_x_cm_.load(),
                    live_clip_offset_y_cm_.load(),
                    live_clip_offset_z_cm_.load());
                clip_solver_.set_adaptive_filter(live_adaptive_filter_.load(), live_smoothing_strength_.load());
            }

            auto bundle = pipeline.poll_frame(250);
            if (!bundle)
                continue;

            const auto now = Clock::now();
            const double frame_dt = std::chrono::duration<double>(now - prev_frame_time).count();
            prev_frame_time = now;
            if (frame_dt > 1e-4 && frame_dt < 1.0)
            {
                const double inst_fps = 1.0 / frame_dt;
                smoothed_fps = 0.85 * smoothed_fps + 0.15 * inst_fps;
            }

            const PoseSolveResult solved = (requested_tracking_mode_ == TrackingMode::FaceMesh)
                ? face_solver_.process(*bundle)
                : clip_solver_.process(*bundle);

            {
                QMutexLocker l(&pose_mtx_);
                latest_pose_ = solved.pose;
            }

            {
                QMutexLocker l(&stats_mtx_);
                stats_.fps = smoothed_fps;
                stats_.inference_ms = solved.inference_ms;
                stats_.valid_landmarks = solved.valid_landmarks;
                stats_.total_landmarks = solved.total_landmarks;
                stats_.depth_cm = solved.median_depth_cm;
                stats_.state = solved.state;
            }

            if (video_widget_ && check_is_visible())
            {
                draw_preview_overlay(bundle->visual_bgr,
                                     solved,
                                     smoothed_fps,
                                     pipeline.active_tracking_mode(),
                                     pipeline.active_mode(),
                                     pipeline.active_fps());
                cv::resize(bundle->visual_bgr, preview_buf_, cv::Size(320, 240), 0.0, 0.0, cv::INTER_AREA);
                video_widget_->update_image(preview_buf_);
            }
        }
        catch (const std::exception& e)
        {
            qDebug() << "tracker-realsense-d455 frame error:" << e.what();
        }
    }

    // D455Pipeline RAII destructor executes pipe.stop() right here on worker thread
    pipeline.stop();

    {
        QMutexLocker l(&stats_mtx_);
        stats_.running = false;
    }
}

void RealSenseD455Tracker::draw_preview_overlay(cv::Mat& bgr,
                                                const PoseSolveResult& result,
                                                double fps,
                                                TrackingMode tracking_mode,
                                                StreamMode mode,
                                                int target_fps)
{
    if (live_show_landmarks_.load())
    {
        if (tracking_mode == TrackingMode::TrackClipPro)
        {
            // Draw raw thresholded Left IR candidates (amber rings) to help tune exposure/threshold
            for (const auto& blob_uv : result.clip_candidate_blobs)
            {
                const cv::Point pt(static_cast<int>(std::lround(blob_uv.x)),
                                   static_cast<int>(std::lround(blob_uv.y)));
                cv::circle(bgr, pt, 7, cv::Scalar(11, 158, 245), 1, cv::LINE_AA);
            }

            // Draw locked 3-LED TrackClip Pro triangle wireframe & T/M/B markers
            const bool all_valid = result.clip_leds[0].valid &&
                                   result.clip_leds[1].valid &&
                                   result.clip_leds[2].valid;
            if (all_valid)
            {
                cv::Point pts[3];
                for (int i = 0; i < 3; ++i)
                {
                    pts[i] = cv::Point(static_cast<int>(std::lround(result.clip_leds[i].uv.x)),
                                       static_cast<int>(std::lround(result.clip_leds[i].uv.y)));
                }
                cv::line(bgr, pts[0], pts[1], cv::Scalar(212, 182, 6), 2, cv::LINE_AA);
                cv::line(bgr, pts[1], pts[2], cv::Scalar(212, 182, 6), 2, cv::LINE_AA);
                cv::line(bgr, pts[2], pts[0], cv::Scalar(246, 130, 59), 1, cv::LINE_AA);

                static constexpr const char* kLedLabels[3] = { "T", "M", "B" };
                for (int i = 0; i < 3; ++i)
                {
                    cv::circle(bgr, pts[i], 6, cv::Scalar(129, 185, 16), cv::FILLED, cv::LINE_AA);
                    cv::circle(bgr, pts[i], 10, cv::Scalar(212, 182, 6), 2, cv::LINE_AA);
                    cv::putText(bgr, kLedLabels[i],
                                cv::Point(pts[i].x + 12, pts[i].y + 5),
                                cv::FONT_HERSHEY_SIMPLEX, 0.55,
                                cv::Scalar(249, 245, 241), 2, cv::LINE_AA);
                }
            }
        }
        else
        {
            if (result.has_face_roi)
            {
                cv::rectangle(bgr,
                              result.face_roi,
                              cv::Scalar(246, 130, 59), // Blue accent
                              2,
                              cv::LINE_AA);
            }

            for (const auto& lm : result.landmarks)
            {
                if (lm.uv.x <= 0.0f && lm.uv.y <= 0.0f)
                    continue;
                const cv::Point pt(static_cast<int>(std::lround(lm.uv.x)),
                                   static_cast<int>(std::lround(lm.uv.y)));
                const cv::Scalar color = lm.valid
                    ? cv::Scalar(212, 182, 6)   // Cyan valid 3D landmark
                    : cv::Scalar(68, 68, 239);  // Red rejected/missing depth
                cv::circle(bgr, pt, 4, color, cv::FILLED, cv::LINE_AA);
                cv::circle(bgr, pt, 5, cv::Scalar(15, 17, 23), 1, cv::LINE_AA);
            }
        }
    }

    // Translucent top telemetry strip
    cv::Mat overlay = bgr(cv::Rect(0, 0, bgr.cols, 44));
    cv::Mat dark_bar(overlay.size(), overlay.type(), cv::Scalar(23, 17, 15));
    cv::addWeighted(dark_bar, 0.72, overlay, 0.28, 0.0, overlay);

    const char* mode_tag = (tracking_mode == TrackingMode::TrackClipPro)
        ? "CLIP"
        : ((mode == StreamMode::LeftIR_90FPS) ? "IR" : "RGB");
    const char* unit_tag = (tracking_mode == TrackingMode::TrackClipPro) ? "LEDs" : "pts";

    char hud[160];
    if (result.state == TrackingState::Calibrating)
    {
        std::snprintf(hud, sizeof(hud),
                      "D455 %s %dHz | %.0f FPS | CALIB %d/%d | Z: %.0f cm",
                      mode_tag, target_fps, fps,
                      result.calib_progress, result.calib_target,
                      result.median_depth_cm);
    }
    else
    {
        std::snprintf(hud, sizeof(hud),
                      "D455 %s %dHz | %.0f FPS | %s | %d/%d %s | Z: %.0f cm",
                      mode_tag, target_fps, fps,
                      state_label(result.state),
                      result.valid_landmarks,
                      result.total_landmarks,
                      unit_tag,
                      result.median_depth_cm);
    }

    cv::circle(bgr, cv::Point(20, 22), 7, state_color_bgr(result.state), cv::FILLED, cv::LINE_AA);
    cv::putText(bgr, hud, cv::Point(38, 29),
                cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(249, 245, 241), 2, cv::LINE_AA);
}

void RealSenseD455Tracker::data(double* out)
{
    QMutexLocker l(&pose_mtx_);
    for (int i = 0; i < 6; ++i)
        out[i] = latest_pose_[i];
}

bool RealSenseD455Tracker::center()
{
    // Re-capture neutral 3D template rapidly (10 frames ~110ms at 90Hz)
    recalibrate_frames_.store(10);
    return true;
}

D455Stats RealSenseD455Tracker::stats() const
{
    QMutexLocker l(&stats_mtx_);
    return stats_;
}

void RealSenseD455Tracker::trigger_recalibration(int frames)
{
    recalibrate_frames_.store(std::max(1, frames));
}

void RealSenseD455Tracker::update_live_options(bool emitter_enabled,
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
                                               int smoothing_strength)
{
    live_emitter_.store(emitter_enabled);
    live_laser_power_.store(laser_power_mw);
    live_neck_offset_cm_.store(neck_offset_cm);
    emitter_dirty_.store(true);

    live_clip_exposure_us_.store(clip_exposure_us);
    live_clip_gain_.store(clip_gain);
    live_clip_threshold_.store(clip_threshold);
    live_clip_offset_x_cm_.store(clip_offset_x_cm);
    live_clip_offset_y_cm_.store(clip_offset_y_cm);
    live_clip_offset_z_cm_.store(clip_offset_z_cm);
    clip_ir_dirty_.store(true);

    live_show_landmarks_.store(show_landmarks);
    live_adaptive_filter_.store(adaptive_filter_enabled);
    live_smoothing_strength_.store(smoothing_strength);
}

// -----------------------------------------------------------------------------
// Plugin Settings Dialog
// -----------------------------------------------------------------------------

RealSenseD455Dialog::RealSenseD455Dialog()
{
    ui_.setupUi(this);

    tie_setting(settings_.tracking_mode, ui_.comboTrackingMode);
    tie_setting(settings_.stream_mode, ui_.comboStreamMode);
    tie_setting(settings_.ir_emitter_enabled, ui_.chkIrEmitter);
    tie_setting(settings_.neck_offset_cm, ui_.spinNeckOffset);
    tie_setting(settings_.num_threads, ui_.spinThreads);

    tie_setting(settings_.clip_offset_x_cm, ui_.spinClipOffsetX);
    tie_setting(settings_.clip_offset_y_cm, ui_.spinClipOffsetY);
    tie_setting(settings_.clip_offset_z_cm, ui_.spinClipOffsetZ);

    tie_setting(settings_.imu_leveling_enabled, ui_.chkImuLeveling);
    tie_setting(settings_.show_landmarks, ui_.chkShowLandmarks);
    tie_setting(settings_.adaptive_filter_enabled, ui_.chkAdaptiveFilter);

    auto sync_sliders_from_settings = [this]() {
        ui_.sliderLaserPower->setValue(static_cast<int>(settings_.laser_power_mw));
        ui_.lblLaserValue->setText(QStringLiteral("%1 mW").arg(static_cast<int>(settings_.laser_power_mw)));
        ui_.sliderLaserPower->setEnabled(settings_.ir_emitter_enabled);

        ui_.sliderClipExposure->setValue(static_cast<int>(settings_.clip_ir_exposure_us));
        ui_.lblClipExposureValue->setText(QStringLiteral("%1 µs").arg(static_cast<int>(settings_.clip_ir_exposure_us)));

        ui_.sliderClipGain->setValue(static_cast<int>(settings_.clip_ir_gain));
        ui_.lblClipGainValue->setText(QString::number(static_cast<int>(settings_.clip_ir_gain)));

        ui_.sliderClipThreshold->setValue(static_cast<int>(settings_.clip_led_threshold));
        ui_.lblClipThresholdValue->setText(QString::number(static_cast<int>(settings_.clip_led_threshold)));

        ui_.sliderSmoothing->setValue(static_cast<int>(settings_.smoothing_strength));
        ui_.lblSmoothingValue->setText(QStringLiteral("%1%").arg(static_cast<int>(settings_.smoothing_strength)));
        ui_.sliderSmoothing->setEnabled(settings_.adaptive_filter_enabled);
    };
    sync_sliders_from_settings();

    connect(ui_.comboTrackingMode, qOverload<int>(&QComboBox::currentIndexChanged),
            this, [this](int) { updateModeVisibility(); });

    connect(ui_.sliderLaserPower, &QSlider::valueChanged, this, [this](int val) {
        settings_.laser_power_mw = val;
        ui_.lblLaserValue->setText(QStringLiteral("%1 mW").arg(val));
        syncLiveControls();
    });
    connect(ui_.chkIrEmitter, &QCheckBox::toggled, this, [this](bool on) {
        ui_.sliderLaserPower->setEnabled(on);
        syncLiveControls();
    });
    connect(ui_.spinNeckOffset, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { syncLiveControls(); });

    connect(ui_.sliderClipExposure, &QSlider::valueChanged, this, [this](int val) {
        settings_.clip_ir_exposure_us = val;
        ui_.lblClipExposureValue->setText(QStringLiteral("%1 µs").arg(val));
        syncLiveControls();
    });
    connect(ui_.sliderClipGain, &QSlider::valueChanged, this, [this](int val) {
        settings_.clip_ir_gain = val;
        ui_.lblClipGainValue->setText(QString::number(val));
        syncLiveControls();
    });
    connect(ui_.sliderClipThreshold, &QSlider::valueChanged, this, [this](int val) {
        settings_.clip_led_threshold = val;
        ui_.lblClipThresholdValue->setText(QString::number(val));
        syncLiveControls();
    });
    connect(ui_.spinClipOffsetX, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { syncLiveControls(); });
    connect(ui_.spinClipOffsetY, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { syncLiveControls(); });
    connect(ui_.spinClipOffsetZ, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { syncLiveControls(); });

    connect(ui_.sliderSmoothing, &QSlider::valueChanged, this, [this](int val) {
        settings_.smoothing_strength = val;
        ui_.lblSmoothingValue->setText(QStringLiteral("%1%").arg(val));
        syncLiveControls();
    });
    connect(ui_.chkAdaptiveFilter, &QCheckBox::toggled, this, [this](bool on) {
        ui_.sliderSmoothing->setEnabled(on);
        syncLiveControls();
    });
    connect(ui_.chkShowLandmarks, &QCheckBox::toggled,
            this, [this](bool) { syncLiveControls(); });

    connect(ui_.btnRecalibrate, &QPushButton::clicked, this, &RealSenseD455Dialog::onRecalibrate);
    connect(ui_.buttonBox, &QDialogButtonBox::accepted, this, &RealSenseD455Dialog::doOK);
    connect(ui_.buttonBox, &QDialogButtonBox::rejected, this, &RealSenseD455Dialog::doCancel);

    updateModeVisibility();

    connect(&status_timer_, &QTimer::timeout, this, &RealSenseD455Dialog::pollStatus);
    status_timer_.start(250);
}

void RealSenseD455Dialog::updateModeVisibility()
{
    const bool is_clip = (ui_.comboTrackingMode->currentIndex() == static_cast<int>(TrackingMode::TrackClipPro));
    ui_.groupFaceSettings->setVisible(!is_clip);
    ui_.groupClipSettings->setVisible(is_clip);
    ui_.btnRecalibrate->setText(is_clip
        ? tr("Recalibrate Neutral 3-LED Clip Template")
        : tr("Recalibrate Neutral 3D Face Template"));
    adjustSize();
}

void RealSenseD455Dialog::register_tracker(ITracker* tracker)
{
    tracker_ = static_cast<RealSenseD455Tracker*>(tracker);
    ui_.btnRecalibrate->setEnabled(tracker_ != nullptr);
    pollStatus();
}

void RealSenseD455Dialog::unregister_tracker()
{
    tracker_ = nullptr;
    ui_.btnRecalibrate->setEnabled(false);
    pollStatus();
}

void RealSenseD455Dialog::save()
{
    settings_.b->save();
    syncLiveControls();
}

void RealSenseD455Dialog::reload()
{
    settings_.b->reload();
    ui_.sliderLaserPower->setValue(static_cast<int>(settings_.laser_power_mw));
    ui_.lblLaserValue->setText(QStringLiteral("%1 mW").arg(static_cast<int>(settings_.laser_power_mw)));
    ui_.sliderLaserPower->setEnabled(settings_.ir_emitter_enabled);

    ui_.sliderClipExposure->setValue(static_cast<int>(settings_.clip_ir_exposure_us));
    ui_.lblClipExposureValue->setText(QStringLiteral("%1 µs").arg(static_cast<int>(settings_.clip_ir_exposure_us)));

    ui_.sliderClipGain->setValue(static_cast<int>(settings_.clip_ir_gain));
    ui_.lblClipGainValue->setText(QString::number(static_cast<int>(settings_.clip_ir_gain)));

    ui_.sliderClipThreshold->setValue(static_cast<int>(settings_.clip_led_threshold));
    ui_.lblClipThresholdValue->setText(QString::number(static_cast<int>(settings_.clip_led_threshold)));

    ui_.sliderSmoothing->setValue(static_cast<int>(settings_.smoothing_strength));
    ui_.lblSmoothingValue->setText(QStringLiteral("%1%").arg(static_cast<int>(settings_.smoothing_strength)));
    ui_.sliderSmoothing->setEnabled(settings_.adaptive_filter_enabled);

    updateModeVisibility();
}

void RealSenseD455Dialog::set_buttons_visible(bool x)
{
    ui_.buttonBox->setVisible(x);
}

void RealSenseD455Dialog::doOK()
{
    save();
    close();
}

void RealSenseD455Dialog::doCancel()
{
    reload();
    close();
}

void RealSenseD455Dialog::onRecalibrate()
{
    if (tracker_)
    {
        const bool is_clip = (ui_.comboTrackingMode->currentIndex() == static_cast<int>(TrackingMode::TrackClipPro));
        tracker_->trigger_recalibration(is_clip ? 20 : 30);
    }
}

void RealSenseD455Dialog::syncLiveControls()
{
    if (tracker_)
    {
        tracker_->update_live_options(
            ui_.chkIrEmitter->isChecked(),
            ui_.sliderLaserPower->value(),
            ui_.spinNeckOffset->value(),
            ui_.sliderClipExposure->value(),
            ui_.sliderClipGain->value(),
            ui_.sliderClipThreshold->value(),
            ui_.spinClipOffsetX->value(),
            ui_.spinClipOffsetY->value(),
            ui_.spinClipOffsetZ->value(),
            ui_.chkShowLandmarks->isChecked(),
            ui_.chkAdaptiveFilter->isChecked(),
            ui_.sliderSmoothing->value()
        );
    }
}

void RealSenseD455Dialog::pollStatus()
{
    if (!tracker_)
    {
        ui_.lblStatus->setText(tr("Status: Tracker Offline"));
        ui_.lblImuReadout->setText(tr("IMU Leveling: Waiting for start"));
        return;
    }

    const D455Stats st = tracker_->stats();
    if (!st.running)
    {
        ui_.lblStatus->setText(tr("Status: Starting sensor..."));
        return;
    }

    const QString mode_str = (st.tracking_mode == TrackingMode::TrackClipPro)
        ? QStringLiteral("TrackClip Pro Stereo IR 848×480")
        : ((st.mode == StreamMode::LeftIR_90FPS)
            ? QStringLiteral("Face Left IR 848×480")
            : QStringLiteral("Face RGB 848×480"));
    const QString unit_str = (st.tracking_mode == TrackingMode::TrackClipPro)
        ? QStringLiteral("LEDs")
        : QStringLiteral("pts");

    QString restart_hint;
    if (ui_.comboTrackingMode->currentIndex() != static_cast<int>(st.tracking_mode))
    {
        restart_hint = tr("  (Restart tracking to switch mode)");
    }

    ui_.lblStatus->setText(
        tr("%1 | %2 | %3 FPS | %4 ms | %5/%6 %7 | Z: %8 cm%9")
            .arg(st.device_name.isEmpty() ? QStringLiteral("RealSense D455") : st.device_name)
            .arg(mode_str)
            .arg(st.fps, 0, 'f', 1)
            .arg(st.inference_ms, 0, 'f', 1)
            .arg(st.valid_landmarks)
            .arg(st.total_landmarks)
            .arg(unit_str)
            .arg(st.depth_cm, 0, 'f', 1)
            .arg(restart_hint)
    );

    if (st.imu_valid)
    {
        ui_.lblImuReadout->setText(
            tr("BMI055 IMU Leveling: Active (Mount Pitch %1°, Roll %2°)")
                .arg(st.mount_pitch_deg, 0, 'f', 1)
                .arg(st.mount_roll_deg, 0, 'f', 1)
        );
    }
    else
    {
        ui_.lblImuReadout->setText(tr("BMI055 IMU Leveling: Disabled or Unavailable"));
    }
}

} // namespace realsense_d455_ns

OPENTRACK_DECLARE_TRACKER(
    realsense_d455_ns::RealSenseD455Tracker,
    realsense_d455_ns::RealSenseD455Dialog,
    realsense_d455_ns::RealSenseD455Metadata
)
