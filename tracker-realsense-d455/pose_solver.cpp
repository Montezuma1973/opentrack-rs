#include "pose_solver.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

#ifdef _WIN32
#include <windows.h>
#endif

namespace realsense_d455_ns {

namespace {

constexpr double kRadToDeg = 180.0 / std::numbers::pi;

#ifdef _WIN32
std::wstring to_ort_path(const std::string& utf8)
{
    if (utf8.empty())
        return {};
    const int len = MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(), -1, nullptr, 0);
    if (len <= 0)
        return {};
    std::wstring out(static_cast<size_t>(len - 1), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, utf8.c_str(), -1, out.data(), len);
    return out;
}
#endif

cv::Rect2f make_square_roi(const cv::Rect2f& box, float scale, int img_w, int img_h)
{
    const float cx = box.x + 0.5f * box.width;
    const float cy = box.y + 0.5f * box.height;
    float side = std::max(box.width, box.height) * scale;
    side = std::clamp(side, 96.0f, static_cast<float>(std::min(img_w, img_h)));
    float x = cx - 0.5f * side;
    float y = cy - 0.5f * side;
    x = std::clamp(x, 0.0f, std::max(0.0f, static_cast<float>(img_w) - side));
    y = std::clamp(y, 0.0f, std::max(0.0f, static_cast<float>(img_h) - side));
    return cv::Rect2f(x, y, side, side);
}

bool pose_jump_exceeds(const std::array<double, 6>& a,
                       const std::array<double, 6>& b,
                       double max_cm,
                       double max_deg)
{
    const double dx = a[0] - b[0];
    const double dy = a[1] - b[1];
    const double dz = a[2] - b[2];
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist > max_cm)
        return true;

    const double dyaw = std::fabs(a[3] - b[3]);
    const double dpitch = std::fabs(a[4] - b[4]);
    const double droll = std::fabs(a[5] - b[5]);
    return (dyaw > max_deg || dpitch > max_deg || droll > max_deg);
}

} // namespace

bool MetricPoseSolver::initialize(const std::string& landmark_model_path,
                                  const std::string& yunet_model_path,
                                  int num_threads,
                                  std::string& out_error)
{
    try
    {
        env_ = Ort::Env(ORT_LOGGING_LEVEL_ERROR, "tracker-realsense-d455");
        mem_info_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

        Ort::SessionOptions opts;
        opts.SetIntraOpNumThreads(std::clamp(num_threads, 1, 8));
        opts.SetInterOpNumThreads(1);
        opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        opts.AddConfigEntry("session.intra_op.allow_spinning", "0");
        opts.AddConfigEntry("session.inter_op.allow_spinning", "0");

#ifdef _WIN32
        const std::wstring wpath = to_ort_path(landmark_model_path);
        mesh_session_ = std::make_unique<Ort::Session>(env_, wpath.c_str(), opts);
#else
        mesh_session_ = std::make_unique<Ort::Session>(env_, landmark_model_path.c_str(), opts);
#endif

        Ort::AllocatorWithDefaultOptions allocator;
        {
            auto in_name = mesh_session_->GetInputNameAllocated(0, allocator);
            auto out_name = mesh_session_->GetOutputNameAllocated(0, allocator);
            mesh_input_name_ = in_name.get();
            mesh_output_name_ = out_name.get();
            input_names_[0] = mesh_input_name_.c_str();
            output_names_[0] = mesh_output_name_.c_str();
        }

        // Pre-allocate fixed-size tensors (zero per-frame heap allocations)
        input_buf_.assign(static_cast<size_t>(kMeshInputSize * kMeshInputSize * 3), 0.0f);
        output_buf_.assign(static_cast<size_t>(kMeshOutputFloats), 0.0f);

        const std::array<int64_t, 4> in_shape { 1, kMeshInputSize, kMeshInputSize, 3 };
        const std::array<int64_t, 4> out_shape { 1, 1, 1, kMeshOutputFloats };

        input_tensor_ = Ort::Value::CreateTensor<float>(
            mem_info_, input_buf_.data(), input_buf_.size(), in_shape.data(), in_shape.size());
        output_tensor_ = Ort::Value::CreateTensor<float>(
            mem_info_, output_buf_.data(), output_buf_.size(), out_shape.data(), out_shape.size());

        run_opts_ = Ort::RunOptions {};

        // Initialize OpenCV YuNet face detector
        yunet_ = cv::FaceDetectorYN::create(
            yunet_model_path,
            "",
            yunet_input_size_,
            0.35f, // score threshold (tolerant of IR lighting, glasses & side angles)
            0.30f, // NMS threshold
            5      // top K
        );

        if (yunet_.empty())
        {
            out_error = "Failed to initialize YuNet face detector from: " + yunet_model_path;
            return false;
        }

        detect_small_.create(yunet_input_size_.height, yunet_input_size_.width, CV_8UC3);
        crop_resized_.create(kMeshInputSize, kMeshInputSize, CV_8UC3);

        request_recalibrate(30);
        has_roi_ = false;
        has_last_pose_ = false;
        in_loss_ = false;
        last_process_time_ = std::chrono::steady_clock::now();
        return true;
    }
    catch (const Ort::Exception& e)
    {
        out_error = std::string("ONNX Runtime init error: ") + e.what();
        return false;
    }
    catch (const cv::Exception& e)
    {
        out_error = std::string("OpenCV init error: ") + e.what();
        return false;
    }
    catch (const std::exception& e)
    {
        out_error = std::string("PoseSolver init error: ") + e.what();
        return false;
    }
}

void MetricPoseSolver::set_imu_level_matrix(const cv::Matx33f& R_level)
{
    R_level_ = R_level;
}

void MetricPoseSolver::set_neck_offset_cm(double neck_offset_cm)
{
    neck_offset_cm_ = std::clamp(neck_offset_cm, 6.0, 15.0);
}

void MetricPoseSolver::set_adaptive_filter(bool enabled, int strength_0_100)
{
    adaptive_filter_enabled_ = enabled;
    smoothing_strength_ = std::clamp(strength_0_100, 0, 100);
}

double MetricPoseSolver::OneEuroAxis::filter(
    double x, double dt, double min_cutoff, double beta, double d_cutoff) noexcept
{
    if (!initialized || dt <= 1e-5)
    {
        initialized = true;
        x_prev = x;
        dx_prev = 0.0;
        return x;
    }

    auto alpha = [](double cutoff, double dt_s) {
        const double tau = 1.0 / (2.0 * std::numbers::pi * std::max(cutoff, 1e-3));
        return 1.0 / (1.0 + tau / dt_s);
    };

    const double dx = (x - x_prev) / dt;
    const double a_d = alpha(d_cutoff, dt);
    const double dx_hat = a_d * dx + (1.0 - a_d) * dx_prev;

    const double cutoff = min_cutoff + beta * std::fabs(dx_hat);
    const double a_x = alpha(cutoff, dt);
    const double x_hat = a_x * x + (1.0 - a_x) * x_prev;

    x_prev = x_hat;
    dx_prev = dx_hat;
    return x_hat;
}

void MetricPoseSolver::request_recalibrate(int target_frames)
{
    calibrated_ = false;
    calib_target_ = std::max(1, target_frames);
    calib_count_ = 0;
    calib_sum_.fill(cv::Vec3d(0.0, 0.0, 0.0));
    calib_obs_.fill(0);
    template_valid_.fill(false);
    has_last_pose_ = false;
    consecutive_spike_rejects_ = 0;
    in_loss_ = false;
    last_valid_pose_ = { 0, 0, 0, 0, 0, 0 };
    current_output_pose_ = { 0, 0, 0, 0, 0, 0 };
    for (auto& axis : one_euro_)
        axis.reset();
}

bool MetricPoseSolver::detect_face_yunet(const cv::Mat& bgr, cv::Rect2f& out_roi)
{
    if (yunet_.empty() || bgr.empty())
        return false;

    cv::resize(bgr, detect_small_, yunet_input_size_, 0.0, 0.0, cv::INTER_LINEAR);

    cv::Mat faces;
    yunet_->detect(detect_small_, faces);
    if (faces.empty() || faces.rows <= 0)
        return false;

    const float sx = static_cast<float>(bgr.cols) / static_cast<float>(yunet_input_size_.width);
    const float sy = static_cast<float>(bgr.rows) / static_cast<float>(yunet_input_size_.height);

    // Choose largest / highest-confidence central face
    int best_idx = -1;
    float best_score = -1.0f;
    for (int r = 0; r < faces.rows; ++r)
    {
        const float w = faces.at<float>(r, 2) * sx;
        const float h = faces.at<float>(r, 3) * sy;
        const float conf = faces.at<float>(r, 14);
        if (w < 30.0f || h < 30.0f || conf < 0.35f)
            continue;
        const float area_score = conf * std::sqrt(w * h);
        if (area_score > best_score)
        {
            best_score = area_score;
            best_idx = r;
        }
    }

    if (best_idx < 0)
        return false;

    const float x = faces.at<float>(best_idx, 0) * sx;
    const float y = faces.at<float>(best_idx, 1) * sy;
    const float w = faces.at<float>(best_idx, 2) * sx;
    const float h = faces.at<float>(best_idx, 3) * sy;

    out_roi = make_square_roi(cv::Rect2f(x, y, w, h), 1.45f, bgr.cols, bgr.rows);
    return true;
}

bool MetricPoseSolver::run_facemesh(
    const cv::Mat& bgr,
    const cv::Rect2f& roi,
    std::array<cv::Point2f, kRigidLandmarkIndices.size()>& out_rigid_uv,
    cv::Rect2f& out_next_roi)
{
    const int x0 = std::clamp(static_cast<int>(std::floor(roi.x)), 0, bgr.cols - 2);
    const int y0 = std::clamp(static_cast<int>(std::floor(roi.y)), 0, bgr.rows - 2);
    const int x1 = std::clamp(static_cast<int>(std::ceil(roi.x + roi.width)), x0 + 2, bgr.cols);
    const int y1 = std::clamp(static_cast<int>(std::ceil(roi.y + roi.height)), y0 + 2, bgr.rows);
    const cv::Rect crop_rect(x0, y0, x1 - x0, y1 - y0);
    if (crop_rect.width < 16 || crop_rect.height < 16)
        return false;

    cv::resize(bgr(crop_rect), crop_resized_, cv::Size(kMeshInputSize, kMeshInputSize), 0.0, 0.0, cv::INTER_LINEAR);

    // Fill pre-allocated NHWC RGB [0, 1] float32 buffer without allocations
    constexpr float kInv255 = 1.0f / 255.0f;
    float* dst = input_buf_.data();
    for (int r = 0; r < kMeshInputSize; ++r)
    {
        const uint8_t* src = crop_resized_.ptr<uint8_t>(r);
        for (int c = 0; c < kMeshInputSize; ++c)
        {
            // BGR -> RGB
            dst[0] = static_cast<float>(src[2]) * kInv255;
            dst[1] = static_cast<float>(src[1]) * kInv255;
            dst[2] = static_cast<float>(src[0]) * kInv255;
            src += 3;
            dst += 3;
        }
    }

    mesh_session_->Run(run_opts_,
                       input_names_.data(), &input_tensor_, 1,
                       output_names_.data(), &output_tensor_, 1);

    const float scale_x = static_cast<float>(crop_rect.width) / static_cast<float>(kMeshInputSize);
    const float scale_y = static_cast<float>(crop_rect.height) / static_cast<float>(kMeshInputSize);

    // Compute full-face bounding box across all 468 landmarks for next-frame ROI tracking
    float min_x = 1e9f, min_y = 1e9f, max_x = -1e9f, max_y = -1e9f;
    for (int i = 0; i < kNumMeshLandmarks; ++i)
    {
        const float lx = static_cast<float>(crop_rect.x) + output_buf_[i * 3 + 0] * scale_x;
        const float ly = static_cast<float>(crop_rect.y) + output_buf_[i * 3 + 1] * scale_y;
        min_x = std::min(min_x, lx);
        min_y = std::min(min_y, ly);
        max_x = std::max(max_x, lx);
        max_y = std::max(max_y, ly);
    }

    // Extract the 18 strictly rigid craniofacial landmarks
    for (size_t k = 0; k < kRigidLandmarkIndices.size(); ++k)
    {
        const int idx = kRigidLandmarkIndices[k];
        const float u = static_cast<float>(crop_rect.x) + output_buf_[idx * 3 + 0] * scale_x;
        const float v = static_cast<float>(crop_rect.y) + output_buf_[idx * 3 + 1] * scale_y;
        out_rigid_uv[k] = cv::Point2f(u, v);
    }

    // Geometric sanity checks using outer eye corners (indices 9 & 11 in kRigidLandmarkIndices) and nose tip (index 0)
    const cv::Point2f eye_l = out_rigid_uv[9];  // landmark 33
    const cv::Point2f eye_r = out_rigid_uv[11]; // landmark 263
    const cv::Point2f nose = out_rigid_uv[0];   // landmark 1
    const float iod = static_cast<float>(cv::norm(eye_r - eye_l));
    const float eye_mid_y = 0.5f * (eye_l.y + eye_r.y);

    if (iod < 18.0f || iod > 420.0f)
        return false;
    if (nose.y < eye_mid_y - 12.0f)
        return false;
    if (max_x - min_x < 24.0f || max_y - min_y < 24.0f)
        return false;

    out_next_roi = make_square_roi(
        cv::Rect2f(min_x, min_y, max_x - min_x, max_y - min_y),
        1.35f,
        bgr.cols,
        bgr.rows
    );
    return true;
}

float MetricPoseSolver::sample_median_depth_m(const cv::Mat& depth_u16,
                                              float depth_scale,
                                              float u,
                                              float v) const
{
    const int cx = static_cast<int>(std::lround(u));
    const int cy = static_cast<int>(std::lround(v));
    if (cx < 2 || cy < 2 || cx >= depth_u16.cols - 2 || cy >= depth_u16.rows - 2)
        return 0.0f;

    float samples[25];
    int n = 0;

    for (int dy = -2; dy <= 2; ++dy)
    {
        const uint16_t* row = depth_u16.ptr<uint16_t>(cy + dy);
        for (int dx = -2; dx <= 2; ++dx)
        {
            const uint16_t raw = row[cx + dx];
            if (raw == 0)
                continue;
            const float d = static_cast<float>(raw) * depth_scale;
            if (d >= kMinDepthM && d <= kMaxDepthM)
            {
                samples[n++] = d;
            }
        }
    }

    if (n == 0)
        return 0.0f;

    const int mid = n / 2;
    std::nth_element(samples, samples + mid, samples + n);
    return samples[mid];
}

PoseSolveResult MetricPoseSolver::process(const D455FrameBundle& frame)
{
    const auto t_start = std::chrono::steady_clock::now();
    const double dt = std::clamp(
        std::chrono::duration<double>(t_start - last_process_time_).count(),
        0.001, 0.25);
    last_process_time_ = t_start;

    PoseSolveResult res;
    res.calib_progress = calib_count_;
    res.calib_target = calib_target_;

    auto handle_tracking_loss = [&](bool pilot_away) -> PoseSolveResult
    {
        const auto now = std::chrono::steady_clock::now();
        res.inference_ms = std::chrono::duration<double, std::milli>(now - t_start).count();

        if (!in_loss_)
        {
            in_loss_ = true;
            loss_start_time_ = now;
        }

        const double loss_sec = std::chrono::duration<double>(now - loss_start_time_).count();

        if (!calibrated_ || !has_last_pose_)
        {
            res.state = pilot_away ? TrackingState::PilotAway : TrackingState::Initializing;
            res.pose = { 0, 0, 0, 0, 0, 0 };
            return res;
        }

        if (loss_sec < kHoldDurationSec)
        {
            // Hold last valid pose smoothly across brief occlusions / extreme check-six turns
            current_output_pose_ = last_valid_pose_;
            res.state = pilot_away ? TrackingState::PilotAway : TrackingState::HoldLoss;
        }
        else
        {
            // Smooth exponential decay back toward neutral after 1.5s continuous loss or pilot away
            const double decay = std::exp(-dt / 0.45);
            for (int i = 0; i < 6; ++i)
                current_output_pose_[i] *= decay;
            res.state = pilot_away ? TrackingState::PilotAway : TrackingState::DecayingNeutral;
        }

        res.pose = current_output_pose_;
        return res;
    };

    // Stage 1: Acquire or track face ROI
    if (!has_roi_)
    {
        cv::Rect2f det_roi;
        if (!detect_face_yunet(frame.visual_bgr, det_roi))
        {
            return handle_tracking_loss(false);
        }
        tracked_roi_ = det_roi;
        has_roi_ = true;
    }

    // Stage 2: Run pre-allocated ONNX MediaPipe FaceMesh
    std::array<cv::Point2f, kRigidLandmarkIndices.size()> rigid_uv {};
    cv::Rect2f next_roi {};
    if (!run_facemesh(frame.visual_bgr, tracked_roi_, rigid_uv, next_roi))
    {
        if (++consecutive_mesh_failures_ >= 3)
        {
            has_roi_ = false;
            consecutive_mesh_failures_ = 0;
        }
        return handle_tracking_loss(false);
    }

    // Hysteresis deadband + EWA on tracked ROI:
    // freezes the 192x192 FaceMesh crop when stationary to eliminate sub-pixel resampling shimmer
    const float prev_cx = tracked_roi_.x + 0.5f * tracked_roi_.width;
    const float prev_cy = tracked_roi_.y + 0.5f * tracked_roi_.height;
    const float next_cx = next_roi.x + 0.5f * next_roi.width;
    const float next_cy = next_roi.y + 0.5f * next_roi.height;
    const float center_shift = std::hypot(next_cx - prev_cx, next_cy - prev_cy);
    const float size_ratio = std::fabs(next_roi.width - tracked_roi_.width) / std::max(tracked_roi_.width, 1.0f);

    if (center_shift > 2.5f || size_ratio > 0.03f)
    {
        constexpr float kRoiAlpha = 0.40f;
        tracked_roi_.x = tracked_roi_.x + kRoiAlpha * (next_roi.x - tracked_roi_.x);
        tracked_roi_.y = tracked_roi_.y + kRoiAlpha * (next_roi.y - tracked_roi_.y);
        tracked_roi_.width = tracked_roi_.width + kRoiAlpha * (next_roi.width - tracked_roi_.width);
        tracked_roi_.height = tracked_roi_.height + kRoiAlpha * (next_roi.height - tracked_roi_.height);
    }
    consecutive_mesh_failures_ = 0;

    res.face_roi = tracked_roi_;
    res.has_face_roi = true;

    // Stage 3: 5x5 median stereo depth sampling & 3D metric deprojection + IMU leveling
    constexpr size_t kN = kRigidLandmarkIndices.size();
    std::array<cv::Vec3d, kN> pts_pilot {};
    std::array<bool, kN> pt_valid {};
    std::array<float, kN> depths_cm {};
    int depth_count = 0;

    for (size_t i = 0; i < kN; ++i)
    {
        res.landmarks[i].uv = rigid_uv[i];
        res.landmarks[i].valid = false;

        const float d_m = sample_median_depth_m(frame.depth_u16, frame.depth_scale,
                                                rigid_uv[i].x, rigid_uv[i].y);
        if (d_m <= 0.0f)
            continue;

        float pixel[2] { rigid_uv[i].x, rigid_uv[i].y };
        float pt_m[3] { 0.0f, 0.0f, 0.0f };
        rs2_deproject_pixel_to_point(pt_m, &frame.intrinsics, pixel, d_m);

        // Convert to cm and rotate into world-horizontal camera frame via BMI055 leveling matrix
        const cv::Vec3f p_cam_cm(pt_m[0] * 100.0f, pt_m[1] * 100.0f, pt_m[2] * 100.0f);
        const cv::Vec3f p_world = R_level_ * p_cam_cm;

        // Map to right-handed Pilot Frame:
        // +X = pilot right (-X_cam), +Y = world up (-Y_cam), +Z = backward/away from screen (+Z_cam)
        pts_pilot[i] = cv::Vec3d(-p_world[0], -p_world[1], p_world[2]);
        pt_valid[i] = true;
        depths_cm[depth_count++] = p_world[2];
        res.landmarks[i].depth_cm = p_world[2];
    }

    if (depth_count < kMinValidLandmarks)
    {
        if (++consecutive_mesh_failures_ >= 3)
        {
            has_roi_ = false;
            consecutive_mesh_failures_ = 0;
        }
        return handle_tracking_loss(false);
    }

    // Inter-landmark depth consistency outlier filter (reject background bleed > 12 cm from face median)
    std::nth_element(depths_cm.begin(), depths_cm.begin() + depth_count / 2, depths_cm.begin() + depth_count);
    const float median_z_cm = depths_cm[depth_count / 2];
    res.median_depth_cm = median_z_cm;

    // Pilot-away check: Z > 120 cm (standing up from desk)
    if (median_z_cm > kPilotAwayCm)
    {
        return handle_tracking_loss(true);
    }

    int valid_count = 0;
    for (size_t i = 0; i < kN; ++i)
    {
        if (!pt_valid[i])
            continue;
        if (std::fabs(pts_pilot[i][2] - static_cast<double>(median_z_cm)) > 12.0)
        {
            pt_valid[i] = false;
            continue;
        }
        res.landmarks[i].valid = true;
        ++valid_count;
    }

    res.valid_landmarks = valid_count;
    if (valid_count < kMinValidLandmarks)
    {
        return handle_tracking_loss(false);
    }

    // Stage 4: Neutral 3D Template P_0 Calibration (30 frames on Start, 10 on Center)
    if (!calibrated_)
    {
        for (size_t i = 0; i < kN; ++i)
        {
            if (pt_valid[i])
            {
                calib_sum_[i] += pts_pilot[i];
                calib_obs_[i] += 1;
            }
        }
        ++calib_count_;
        res.calib_progress = calib_count_;
        res.state = TrackingState::Calibrating;

        if (calib_count_ >= calib_target_)
        {
            int template_ok = 0;
            const int min_obs = std::max(1, calib_target_ / 2);
            for (size_t i = 0; i < kN; ++i)
            {
                if (calib_obs_[i] >= min_obs)
                {
                    template_p0_[i] = calib_sum_[i] * (1.0 / static_cast<double>(calib_obs_[i]));
                    template_valid_[i] = true;
                    ++template_ok;
                }
                else
                {
                    template_valid_[i] = false;
                }
            }
            if (template_ok >= kMinValidLandmarks)
            {
                calibrated_ = true;
                has_last_pose_ = true;
                last_valid_pose_ = { 0, 0, 0, 0, 0, 0 };
                current_output_pose_ = { 0, 0, 0, 0, 0, 0 };
            }
            else
            {
                request_recalibrate(calib_target_);
            }
        }

        res.pose = { 0, 0, 0, 0, 0, 0 };
        res.inference_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t_start).count();
        return res;
    }

    // Stage 5: 3D-to-3D Rigid Registration (Kabsch / cv::SVD) + Neck-Pivot Compensation
    cv::Vec3d c0(0.0, 0.0, 0.0);
    cv::Vec3d ct(0.0, 0.0, 0.0);
    int matched = 0;

    for (size_t i = 0; i < kN; ++i)
    {
        if (template_valid_[i] && pt_valid[i])
        {
            c0 += template_p0_[i];
            ct += pts_pilot[i];
            ++matched;
        }
    }

    if (matched < kMinValidLandmarks)
    {
        return handle_tracking_loss(false);
    }

    const double inv_m = 1.0 / static_cast<double>(matched);
    c0 *= inv_m;
    ct *= inv_m;

    // Cross-covariance H = sum (p0_i - c0) * (pt_i - ct)^T
    cv::Mat H = cv::Mat::zeros(3, 3, CV_64F);
    for (size_t i = 0; i < kN; ++i)
    {
        if (!(template_valid_[i] && pt_valid[i]))
            continue;
        const cv::Vec3d q0 = template_p0_[i] - c0;
        const cv::Vec3d qt = pts_pilot[i] - ct;
        for (int r = 0; r < 3; ++r)
        {
            double* row = H.ptr<double>(r);
            row[0] += q0[r] * qt[0];
            row[1] += q0[r] * qt[1];
            row[2] += q0[r] * qt[2];
        }
    }

    cv::Mat W, U, Vt;
    cv::SVD::compute(H, W, U, Vt, cv::SVD::FULL_UV);

    cv::Mat R = Vt.t() * U.t();
    if (cv::determinant(R) < 0.0)
    {
        Vt.row(2) *= -1.0;
        R = Vt.t() * U.t();
    }

    // Extract right-handed Pilot Frame Tait-Bryan angles (Y_yaw * X_pitch * Z_roll)
    const double r02 = R.at<double>(0, 2);
    const double r10 = R.at<double>(1, 0);
    const double r11 = R.at<double>(1, 1);
    const double r12 = R.at<double>(1, 2);
    const double r22 = R.at<double>(2, 2);

    const double pitch_deg = std::atan2(-r12, std::sqrt(r02 * r02 + r22 * r22)) * kRadToDeg;
    const double yaw_deg = std::atan2(-r02, r22) * kRadToDeg;
    const double roll_deg = std::atan2(-r10, r11) * kRadToDeg;

    // Cervical neck-pivot arc compensation:
    // Face lies neck_offset_cm forward (-Z in Pilot Frame) from cervical spine pivot.
    // t_cm = (c_t - c_0) - (R * p_neck - p_neck)
    const cv::Vec3d p_neck(0.0, 0.0, -neck_offset_cm_);
    const cv::Vec3d R_p_neck(
        R.at<double>(0, 2) * p_neck[2],
        R.at<double>(1, 2) * p_neck[2],
        R.at<double>(2, 2) * p_neck[2]
    );
    const cv::Vec3d t_cm = (ct - c0) - (R_p_neck - p_neck);

    std::array<double, 6> candidate {
        t_cm[0], t_cm[1], t_cm[2],
        yaw_deg, pitch_deg, roll_deg
    };

    // Guard against NaNs
    for (double v : candidate)
    {
        if (!std::isfinite(v))
            return handle_tracking_loss(false);
    }

    // Stage 6: Single-frame spike guard (> 15 cm or > 25 deg)
    if (has_last_pose_ && pose_jump_exceeds(candidate, last_valid_pose_, kMaxPosJumpCm, kMaxAngJumpDeg))
    {
        if (consecutive_spike_rejects_ > 0 &&
            !pose_jump_exceeds(candidate, spike_candidate_pose_, kMaxPosJumpCm, kMaxAngJumpDeg))
        {
            ++consecutive_spike_rejects_;
        }
        else
        {
            consecutive_spike_rejects_ = 1;
        }
        spike_candidate_pose_ = candidate;

        if (consecutive_spike_rejects_ < 5)
        {
            // Reject transient spike, hold last valid pose
            res.pose = current_output_pose_;
            res.state = TrackingState::HoldLoss;
            res.inference_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_start).count();
            return res;
        }
        // 5 consistent frames confirm genuine rapid movement; accept
        consecutive_spike_rejects_ = 0;
    }
    else
    {
        consecutive_spike_rejects_ = 0;
    }

    in_loss_ = false;
    has_last_pose_ = true;
    last_valid_pose_ = candidate;

    // Velocity-adaptive 1-Euro filter: heavy low-pass when head is stationary,
    // high bandwidth (near-zero lag) the moment head velocity increases.
    std::array<double, 6> filtered = candidate;
    if (adaptive_filter_enabled_ && smoothing_strength_ > 0)
    {
        // strength 0..100 -> s in [0, 1]
        // s=0.60 (default): min_cutoff ~ 0.65 Hz (pos) / 0.85 Hz (rot), beta ~ 0.14 (pos) / 0.10 (rot)
        const double s = static_cast<double>(smoothing_strength_) / 100.0;
        const double pos_min_cutoff = 2.2 - 1.95 * s; // 2.2 Hz (light) -> 0.25 Hz (rock-solid)
        const double rot_min_cutoff = 2.8 - 2.45 * s; // 2.8 Hz (light) -> 0.35 Hz (rock-solid)
        const double pos_beta = 0.22 - 0.14 * s;      // rapid responsiveness on real head lean
        const double rot_beta = 0.14 - 0.08 * s;      // rapid responsiveness on real head turns

        for (int i = 0; i < 3; ++i)
            filtered[i] = one_euro_[i].filter(candidate[i], dt, pos_min_cutoff, pos_beta, 1.5);
        for (int i = 3; i < 6; ++i)
            filtered[i] = one_euro_[i].filter(candidate[i], dt, rot_min_cutoff, rot_beta, 1.5);
    }

    current_output_pose_ = filtered;

    res.pose = filtered;
    res.state = TrackingState::Tracking;
    res.inference_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_start).count();
    return res;
}

} // namespace realsense_d455_ns
