#include "clip_pose_solver.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>

namespace realsense_d455_ns {

namespace {

constexpr double kRadToDeg = 180.0 / std::numbers::pi;

bool pose_jump_exceeds(const std::array<double, 6>& a,
                       const std::array<double, 6>& b,
                       double max_cm,
                       double max_deg)
{
    const double dx = a[0] - b[0];
    const double dy = a[1] - b[1];
    const double dz = a[2] - b[2];
    if (std::sqrt(dx * dx + dy * dy + dz * dz) > max_cm)
        return true;

    return (std::fabs(a[3] - b[3]) > max_deg ||
            std::fabs(a[4] - b[4]) > max_deg ||
            std::fabs(a[5] - b[5]) > max_deg);
}

bool solve_kabsch_3pt(const std::array<cv::Vec3d, 3>& p0,
                      const std::array<cv::Vec3d, 3>& pt,
                      cv::Matx33d& out_R,
                      cv::Vec3d& out_c0,
                      cv::Vec3d& out_ct,
                      double& out_rms_err_cm)
{
    out_c0 = (p0[0] + p0[1] + p0[2]) * (1.0 / 3.0);
    out_ct = (pt[0] + pt[1] + pt[2]) * (1.0 / 3.0);

    cv::Mat H = cv::Mat::zeros(3, 3, CV_64F);
    for (int i = 0; i < 3; ++i)
    {
        const cv::Vec3d q0 = p0[i] - out_c0;
        const cv::Vec3d qt = pt[i] - out_ct;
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

    // Require non-degenerate triangle (at least 2 strong singular values)
    if (W.at<double>(1) < 1e-4)
        return false;

    cv::Mat R = Vt.t() * U.t();
    if (cv::determinant(R) < 0.0)
    {
        Vt.row(2) *= -1.0;
        R = Vt.t() * U.t();
    }

    out_R = cv::Matx33d(
        R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
        R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
        R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2)
    );

    double sq_err = 0.0;
    for (int i = 0; i < 3; ++i)
    {
        const cv::Vec3d pred = out_R * (p0[i] - out_c0);
        const cv::Vec3d diff = pred - (pt[i] - out_ct);
        sq_err += diff.dot(diff);
    }
    out_rms_err_cm = std::sqrt(sq_err / 3.0);
    return std::isfinite(out_rms_err_cm);
}

double triangle_area_cm2(const cv::Vec3d& a, const cv::Vec3d& b, const cv::Vec3d& c)
{
    return 0.5 * cv::norm((b - a).cross(c - a));
}

} // namespace

void ClipPoseSolver::reset()
{
    request_recalibrate(20);
    last_process_time_ = std::chrono::steady_clock::now();
}

void ClipPoseSolver::set_imu_level_matrix(const cv::Matx33f& R_level)
{
    R_level_ = R_level;
}

void ClipPoseSolver::set_led_threshold(int threshold_0_255)
{
    led_threshold_ = std::clamp(threshold_0_255, 40, 250);
}

void ClipPoseSolver::set_clip_offset_cm(double x_cm, double y_cm, double z_cm)
{
    clip_offset_cm_ = cv::Vec3d(
        std::clamp(x_cm, -25.0, 25.0),
        std::clamp(y_cm, -20.0, 20.0),
        std::clamp(z_cm, -25.0, 25.0)
    );
}

void ClipPoseSolver::set_adaptive_filter(bool enabled, int strength_0_100)
{
    adaptive_filter_enabled_ = enabled;
    smoothing_strength_ = std::clamp(strength_0_100, 0, 100);
}

double ClipPoseSolver::OneEuroAxis::filter(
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

void ClipPoseSolver::request_recalibrate(int target_frames)
{
    calibrated_ = false;
    calib_target_ = std::max(1, target_frames);
    calib_count_ = 0;
    calib_sum_.fill(cv::Vec3d(0.0, 0.0, 0.0));
    template_p0_.fill(cv::Vec3d(0.0, 0.0, 0.0));
    template_edge_len_cm_.fill(0.0);
    has_last_pts_ = false;
    has_last_pose_ = false;
    consecutive_spike_rejects_ = 0;
    in_loss_ = false;
    last_valid_pose_ = { 0, 0, 0, 0, 0, 0 };
    current_output_pose_ = { 0, 0, 0, 0, 0, 0 };
    for (auto& axis : one_euro_)
        axis.reset();
}

void ClipPoseSolver::extract_blobs(const cv::Mat& ir_u8, std::vector<IrBlob>& out_blobs)
{
    out_blobs.clear();
    if (ir_u8.empty() || ir_u8.type() != CV_8UC1)
        return;

    cv::threshold(ir_u8, mask_buf_, static_cast<double>(led_threshold_), 255.0, cv::THRESH_BINARY);

    const int num_labels = cv::connectedComponentsWithStats(
        mask_buf_, labels_buf_, stats_buf_, centroids_buf_, 8, CV_32S);

    out_blobs.reserve(static_cast<size_t>(std::min(num_labels, 32)));

    for (int label = 1; label < num_labels; ++label)
    {
        const int area = stats_buf_.at<int>(label, cv::CC_STAT_AREA);
        if (area < 2 || area > 1500)
            continue;

        const int bx = stats_buf_.at<int>(label, cv::CC_STAT_LEFT);
        const int by = stats_buf_.at<int>(label, cv::CC_STAT_TOP);
        const int bw = stats_buf_.at<int>(label, cv::CC_STAT_WIDTH);
        const int bh = stats_buf_.at<int>(label, cv::CC_STAT_HEIGHT);

        if (area >= 12)
        {
            const int long_side = std::max(bw, bh);
            const int short_side = std::max(1, std::min(bw, bh));
            if (static_cast<double>(long_side) / static_cast<double>(short_side) > 3.5)
                continue;
        }

        // Expand 1 px around component bbox to include smooth Gaussian skirt pixels
        // above half-threshold, avoiding discrete boundary jumps in sub-pixel centroids.
        const int rx0 = std::max(0, bx - 1);
        const int ry0 = std::max(0, by - 1);
        const int rx1 = std::min(ir_u8.cols - 1, bx + bw);
        const int ry1 = std::min(ir_u8.rows - 1, by + bh);
        const double skirt_floor = static_cast<double>(led_threshold_) * 0.5;

        double sum_w = 0.0;
        double sum_xw = 0.0;
        double sum_yw = 0.0;
        uint8_t peak = 0;

        for (int r = ry0; r <= ry1; ++r)
        {
            const int32_t* lrow = labels_buf_.ptr<int32_t>(r);
            const uint8_t* irow = ir_u8.ptr<uint8_t>(r);
            for (int c = rx0; c <= rx1; ++c)
            {
                const int32_t lbl = lrow[c];
                // Skip pixels belonging to a different connected component
                if (lbl != 0 && lbl != label)
                    continue;
                const uint8_t val = irow[c];
                const double w = static_cast<double>(val) - skirt_floor;
                if (w <= 0.0)
                    continue;
                if (val > peak)
                    peak = val;
                sum_w += w;
                sum_xw += static_cast<double>(c) * w;
                sum_yw += static_cast<double>(r) * w;
            }
        }

        if (sum_w <= 0.0)
            continue;

        IrBlob blob;
        blob.uv = cv::Point2f(static_cast<float>(sum_xw / sum_w),
                              static_cast<float>(sum_yw / sum_w));
        blob.flux = sum_w;
        blob.area = area;
        blob.peak = peak;
        out_blobs.push_back(blob);
    }

    // Keep top 16 brightest blobs to bound combinatorics even in noisy rooms
    if (out_blobs.size() > 16)
    {
        std::nth_element(out_blobs.begin(), out_blobs.begin() + 16, out_blobs.end(),
                         [](const IrBlob& a, const IrBlob& b) { return a.flux > b.flux; });
        out_blobs.resize(16);
    }
}

bool ClipPoseSolver::triangulate_pair(const IrBlob& left,
                                      const IrBlob& right,
                                      const rs2_intrinsics& intr_l,
                                      const rs2_intrinsics& intr_r,
                                      const rs2_extrinsics& ext_r_to_l,
                                      StereoLedCandidate& out_cand) const
{
    // Fast rectified-epipolar pre-filter on D455 stereo IR pair
    if (std::fabs(left.uv.y - right.uv.y) > 16.0f)
        return false;
    // Right camera is +95 mm to the right of Left camera -> positive disparity u_L - u_R
    if (left.uv.x - right.uv.x < 12.0f)
        return false;

    float px_l[2] { left.uv.x, left.uv.y };
    float ray_l_f[3] { 0.0f, 0.0f, 0.0f };
    rs2_deproject_pixel_to_point(ray_l_f, &intr_l, px_l, 1.0f);

    float px_r[2] { right.uv.x, right.uv.y };
    float ray_r_f[3] { 0.0f, 0.0f, 0.0f };
    rs2_deproject_pixel_to_point(ray_r_f, &intr_r, px_r, 1.0f);

    // Transform Right camera origin and ray point into Left camera frame using factory extrinsics
    const float zero_f[3] { 0.0f, 0.0f, 0.0f };
    float o_r_f[3] { 0.0f, 0.0f, 0.0f };
    float p_r1_f[3] { 0.0f, 0.0f, 0.0f };
    rs2_transform_point_to_point(o_r_f, &ext_r_to_l, zero_f);
    rs2_transform_point_to_point(p_r1_f, &ext_r_to_l, ray_r_f);

    cv::Vec3d d_l(ray_l_f[0], ray_l_f[1], ray_l_f[2]);
    const double n_l = cv::norm(d_l);
    if (n_l < 1e-6)
        return false;
    d_l *= (1.0 / n_l);

    const cv::Vec3d o_r(o_r_f[0], o_r_f[1], o_r_f[2]);
    cv::Vec3d d_r(p_r1_f[0] - o_r_f[0], p_r1_f[1] - o_r_f[1], p_r1_f[2] - o_r_f[2]);
    const double n_r = cv::norm(d_r);
    if (n_r < 1e-6)
        return false;
    d_r *= (1.0 / n_r);

    // Closest point between 3D rays P_L(s) = s * d_L and P_R(t) = O_R + t * d_R
    const double b = d_l.dot(d_r);
    const double denom = 1.0 - b * b;
    if (denom < 1e-6)
        return false;

    const double d = d_l.dot(o_r);
    const double e = d_r.dot(o_r);
    const double s = (d - b * e) / denom;
    const double t = (b * d - e) / denom;
    if (s <= 0.0 || t <= 0.0)
        return false;

    const cv::Vec3d p_l = s * d_l;
    const cv::Vec3d p_r = o_r + t * d_r;
    const cv::Vec3d p_cam_m = 0.5 * (p_l + p_r);
    const double ray_err_m = cv::norm(p_l - p_r);

    if (p_cam_m[2] < kMinDepthM || p_cam_m[2] > kMaxDepthM)
        return false;
    if (ray_err_m > 0.015) // 15 mm max 3D epipolar ray miss
        return false;

    const cv::Vec3f p_cam_cm(
        static_cast<float>(p_cam_m[0] * 100.0),
        static_cast<float>(p_cam_m[1] * 100.0),
        static_cast<float>(p_cam_m[2] * 100.0)
    );
    const cv::Vec3f p_world = R_level_ * p_cam_cm;

    // Right-handed Pilot Frame: +X = pilot right, +Y = world up, +Z = backward/away from screen
    out_cand.p_pilot_cm = cv::Vec3d(-p_world[0], -p_world[1], p_world[2]);
    out_cand.uv_left = left.uv;
    out_cand.uv_right = right.uv;
    out_cand.ray_err_mm = ray_err_m * 1000.0;
    out_cand.flux = 0.5 * (left.flux + right.flux);
    return true;
}

void ClipPoseSolver::match_stereo_blobs(const std::vector<IrBlob>& left_blobs,
                                        const std::vector<IrBlob>& right_blobs,
                                        const D455FrameBundle& frame,
                                        std::vector<StereoLedCandidate>& out_candidates) const
{
    out_candidates.clear();
    if (left_blobs.empty() || right_blobs.empty())
        return;

    struct PairMatch
    {
        size_t li = 0;
        size_t ri = 0;
        double score = 0.0;
        StereoLedCandidate cand;
    };

    std::vector<PairMatch> pairs;
    pairs.reserve(left_blobs.size() * 2);

    for (size_t li = 0; li < left_blobs.size(); ++li)
    {
        for (size_t ri = 0; ri < right_blobs.size(); ++ri)
        {
            StereoLedCandidate cand;
            if (!triangulate_pair(left_blobs[li], right_blobs[ri],
                                  frame.intrinsics, frame.right_intrinsics,
                                  frame.extrinsics_r_to_l, cand))
            {
                continue;
            }
            const double flux_ratio = std::fabs(std::log(
                std::max(1.0, left_blobs[li].flux) / std::max(1.0, right_blobs[ri].flux)));
            PairMatch m;
            m.li = li;
            m.ri = ri;
            m.score = cand.ray_err_mm + 0.8 * flux_ratio;
            m.cand = cand;
            pairs.push_back(m);
        }
    }

    std::sort(pairs.begin(), pairs.end(),
              [](const PairMatch& a, const PairMatch& b) { return a.score < b.score; });

    std::vector<bool> used_l(left_blobs.size(), false);
    std::vector<bool> used_r(right_blobs.size(), false);

    for (const auto& m : pairs)
    {
        if (used_l[m.li] || used_r[m.ri])
            continue;
        used_l[m.li] = true;
        used_r[m.ri] = true;
        out_candidates.push_back(m.cand);
        if (out_candidates.size() >= 12)
            break;
    }
}

bool ClipPoseSolver::try_single_eye_p3p_fallback(const std::vector<IrBlob>& left_blobs,
                                                 const D455FrameBundle& frame,
                                                 std::array<cv::Vec3d, 3>& out_pts_pilot,
                                                 std::array<cv::Point2f, 3>& out_uv_left) const
{
    if (!calibrated_ || !has_last_pts_ || left_blobs.size() < 3)
        return false;

    const cv::Matx33f R_inv = R_level_.t();

    // Project last frame's 3 LEDs into Left IR image to associate 2D blobs unambiguously
    std::array<cv::Point2f, 3> proj_uv {};
    for (int i = 0; i < 3; ++i)
    {
        const cv::Vec3f p_world(
            static_cast<float>(-last_pts_pilot_[i][0]),
            static_cast<float>(-last_pts_pilot_[i][1]),
            static_cast<float>(last_pts_pilot_[i][2])
        );
        const cv::Vec3f p_cam_cm = R_inv * p_world;
        float pt_m[3] { p_cam_cm[0] * 0.01f, p_cam_cm[1] * 0.01f, p_cam_cm[2] * 0.01f };
        if (pt_m[2] <= 0.1f)
            return false;
        float px[2] { 0.0f, 0.0f };
        rs2_project_point_to_pixel(px, &frame.intrinsics, pt_m);
        proj_uv[i] = cv::Point2f(px[0], px[1]);
    }

    std::vector<bool> used(left_blobs.size(), false);
    std::vector<cv::Point2f> img_pts(3);
    for (int i = 0; i < 3; ++i)
    {
        int best_idx = -1;
        float best_dist = 35.0f;
        for (size_t b = 0; b < left_blobs.size(); ++b)
        {
            if (used[b])
                continue;
            const float d = static_cast<float>(cv::norm(left_blobs[b].uv - proj_uv[i]));
            if (d < best_dist)
            {
                best_dist = d;
                best_idx = static_cast<int>(b);
            }
        }
        if (best_idx < 0)
            return false;
        used[static_cast<size_t>(best_idx)] = true;
        img_pts[static_cast<size_t>(i)] = left_blobs[static_cast<size_t>(best_idx)].uv;
        out_uv_left[static_cast<size_t>(i)] = img_pts[static_cast<size_t>(i)];
    }

    // Object points: neutral template centered at origin in meters
    const cv::Vec3d c0 = (template_p0_[0] + template_p0_[1] + template_p0_[2]) * (1.0 / 3.0);
    std::vector<cv::Point3f> obj_pts(3);
    for (int i = 0; i < 3; ++i)
    {
        const cv::Vec3d q = (template_p0_[i] - c0) * 0.01;
        obj_pts[static_cast<size_t>(i)] = cv::Point3f(
            static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2]));
    }

    cv::Mat K = (cv::Mat_<double>(3, 3) <<
        frame.intrinsics.fx, 0.0, frame.intrinsics.ppx,
        0.0, frame.intrinsics.fy, frame.intrinsics.ppy,
        0.0, 0.0, 1.0);
    cv::Mat dist = (cv::Mat_<double>(1, 5) <<
        frame.intrinsics.coeffs[0], frame.intrinsics.coeffs[1],
        frame.intrinsics.coeffs[2], frame.intrinsics.coeffs[3],
        frame.intrinsics.coeffs[4]);

    std::vector<cv::Mat> rvecs, tvecs;
    const int n_sol = cv::solveP3P(obj_pts, img_pts, K, dist, rvecs, tvecs, cv::SOLVEPNP_AP3P);
    if (n_sol <= 0)
        return false;

    double best_err = 8.0; // Max 8 cm mean jump allowed for single-eye fallback
    bool found = false;
    std::array<cv::Vec3d, 3> best_pts {};

    for (int s = 0; s < n_sol; ++s)
    {
        cv::Mat R_cam;
        cv::Rodrigues(rvecs[static_cast<size_t>(s)], R_cam);
        const cv::Mat& t_cam = tvecs[static_cast<size_t>(s)];

        std::array<cv::Vec3d, 3> cand_pilot {};
        double step_sum = 0.0;
        bool valid_z = true;

        for (int i = 0; i < 3; ++i)
        {
            const cv::Point3f& op = obj_pts[static_cast<size_t>(i)];
            const double cx = R_cam.at<double>(0, 0) * op.x + R_cam.at<double>(0, 1) * op.y +
                              R_cam.at<double>(0, 2) * op.z + t_cam.at<double>(0);
            const double cy = R_cam.at<double>(1, 0) * op.x + R_cam.at<double>(1, 1) * op.y +
                              R_cam.at<double>(1, 2) * op.z + t_cam.at<double>(1);
            const double cz = R_cam.at<double>(2, 0) * op.x + R_cam.at<double>(2, 1) * op.y +
                              R_cam.at<double>(2, 2) * op.z + t_cam.at<double>(2);
            if (!std::isfinite(cz) || cz < kMinDepthM || cz > kMaxDepthM)
            {
                valid_z = false;
                break;
            }
            const cv::Vec3f p_world = R_level_ * cv::Vec3f(
                static_cast<float>(cx * 100.0),
                static_cast<float>(cy * 100.0),
                static_cast<float>(cz * 100.0));
            cand_pilot[static_cast<size_t>(i)] = cv::Vec3d(-p_world[0], -p_world[1], p_world[2]);
            step_sum += cv::norm(cand_pilot[static_cast<size_t>(i)] - last_pts_pilot_[static_cast<size_t>(i)]);
        }

        if (!valid_z)
            continue;

        const double mean_err = step_sum / 3.0;
        if (mean_err < best_err)
        {
            best_err = mean_err;
            best_pts = cand_pilot;
            found = true;
        }
    }

    if (found)
        out_pts_pilot = best_pts;
    return found;
}

PoseSolveResult ClipPoseSolver::process(const D455FrameBundle& frame)
{
    const auto t_start = std::chrono::steady_clock::now();
    const double dt = std::clamp(
        std::chrono::duration<double>(t_start - last_process_time_).count(),
        0.001, 0.25);
    last_process_time_ = t_start;

    PoseSolveResult res;
    res.is_clip_mode = true;
    res.total_landmarks = 3;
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
            current_output_pose_ = last_valid_pose_;
            res.state = pilot_away ? TrackingState::PilotAway : TrackingState::HoldLoss;
        }
        else
        {
            const double decay = std::exp(-dt / 0.45);
            for (int i = 0; i < 6; ++i)
                current_output_pose_[i] *= decay;
            res.state = pilot_away ? TrackingState::PilotAway : TrackingState::DecayingNeutral;
        }

        res.pose = current_output_pose_;
        return res;
    };

    if (!frame.is_stereo_ir || frame.ir_left_u8.empty() || frame.ir_right_u8.empty())
    {
        return handle_tracking_loss(false);
    }

    // Stage 1: Extract bright IR LED blobs on both Left & Right cameras
    std::vector<IrBlob> left_blobs;
    std::vector<IrBlob> right_blobs;
    extract_blobs(frame.ir_left_u8, left_blobs);
    extract_blobs(frame.ir_right_u8, right_blobs);

    res.clip_candidate_blobs.reserve(left_blobs.size());
    for (const auto& b : left_blobs)
        res.clip_candidate_blobs.push_back(b.uv);

    // Stage 2: Exact factory-calibrated two-ray stereo matching & 3D triangulation
    std::vector<StereoLedCandidate> stereo_cands;
    match_stereo_blobs(left_blobs, right_blobs, frame, stereo_cands);

    // Stage 3: Select and label the 3 TrackClip Pro LEDs (0 = Top, 1 = Mid, 2 = Bot)
    std::array<cv::Vec3d, 3> matched_pts {};
    std::array<cv::Point2f, 3> matched_uv {};
    bool have_triplet = false;

    if (!calibrated_)
    {
        if (stereo_cands.size() < 3)
            return handle_tracking_loss(false);

        double best_score = std::numeric_limits<double>::max();
        std::array<size_t, 3> best_idx { 0, 1, 2 };
        const size_t n = stereo_cands.size();

        for (size_t i = 0; i < n; ++i)
        {
            for (size_t j = i + 1; j < n; ++j)
            {
                const double d_ij = cv::norm(stereo_cands[i].p_pilot_cm - stereo_cands[j].p_pilot_cm);
                if (d_ij < 1.5 || d_ij > 22.0)
                    continue;
                for (size_t k = j + 1; k < n; ++k)
                {
                    const double d_jk = cv::norm(stereo_cands[j].p_pilot_cm - stereo_cands[k].p_pilot_cm);
                    const double d_ik = cv::norm(stereo_cands[i].p_pilot_cm - stereo_cands[k].p_pilot_cm);
                    if (d_jk < 1.5 || d_jk > 22.0 || d_ik < 1.5 || d_ik > 22.0)
                        continue;

                    const double area = triangle_area_cm2(
                        stereo_cands[i].p_pilot_cm,
                        stereo_cands[j].p_pilot_cm,
                        stereo_cands[k].p_pilot_cm);
                    if (area < 0.8)
                        continue;

                    double score = stereo_cands[i].ray_err_mm +
                                   stereo_cands[j].ray_err_mm +
                                   stereo_cands[k].ray_err_mm;
                    const double avg_flux = (stereo_cands[i].flux + stereo_cands[j].flux + stereo_cands[k].flux) / 3.0;
                    score -= 0.05 * std::log(std::max(1.0, avg_flux));

                    if (calib_count_ > 0)
                    {
                        const cv::Vec3d cur_c = (stereo_cands[i].p_pilot_cm +
                                                 stereo_cands[j].p_pilot_cm +
                                                 stereo_cands[k].p_pilot_cm) * (1.0 / 3.0);
                        const cv::Vec3d prev_c = (calib_sum_[0] + calib_sum_[1] + calib_sum_[2]) *
                                                 (1.0 / (3.0 * static_cast<double>(calib_count_)));
                        score += 0.5 * cv::norm(cur_c - prev_c);
                    }

                    if (score < best_score)
                    {
                        best_score = score;
                        best_idx = { i, j, k };
                        have_triplet = true;
                    }
                }
            }
        }

        if (!have_triplet)
            return handle_tracking_loss(false);

        // Sort vertically by World-Up +Y descending: 0 = Top, 1 = Middle, 2 = Bottom
        std::sort(best_idx.begin(), best_idx.end(), [&](size_t a, size_t b) {
            return stereo_cands[a].p_pilot_cm[1] > stereo_cands[b].p_pilot_cm[1];
        });

        for (int i = 0; i < 3; ++i)
        {
            matched_pts[static_cast<size_t>(i)] = stereo_cands[best_idx[static_cast<size_t>(i)]].p_pilot_cm;
            matched_uv[static_cast<size_t>(i)] = stereo_cands[best_idx[static_cast<size_t>(i)]].uv_left;
        }
    }
    else
    {
        if (stereo_cands.size() >= 3)
        {
            // Keep up to 8 candidates closest to previous clip centroid
            std::vector<size_t> pool(stereo_cands.size());
            std::iota(pool.begin(), pool.end(), 0);
            if (pool.size() > 8 && has_last_pts_)
            {
                std::nth_element(pool.begin(), pool.begin() + 8, pool.end(),
                                 [&](size_t a, size_t b) {
                                     return cv::norm(stereo_cands[a].p_pilot_cm - last_clip_centroid_) <
                                            cv::norm(stereo_cands[b].p_pilot_cm - last_clip_centroid_);
                                 });
                pool.resize(8);
            }

            double best_cost = std::numeric_limits<double>::max();
            std::array<size_t, 3> best_perm { 0, 1, 2 };

            for (size_t ia = 0; ia < pool.size(); ++ia)
            {
                const size_t a = pool[ia];
                for (size_t ib = 0; ib < pool.size(); ++ib)
                {
                    if (ib == ia)
                        continue;
                    const size_t b = pool[ib];
                    const double e01 = std::fabs(
                        cv::norm(stereo_cands[a].p_pilot_cm - stereo_cands[b].p_pilot_cm) -
                        template_edge_len_cm_[0]);
                    if (e01 > 1.8)
                        continue;

                    for (size_t ic = 0; ic < pool.size(); ++ic)
                    {
                        if (ic == ia || ic == ib)
                            continue;
                        const size_t c = pool[ic];
                        const double e12 = std::fabs(
                            cv::norm(stereo_cands[b].p_pilot_cm - stereo_cands[c].p_pilot_cm) -
                            template_edge_len_cm_[1]);
                        const double e02 = std::fabs(
                            cv::norm(stereo_cands[a].p_pilot_cm - stereo_cands[c].p_pilot_cm) -
                            template_edge_len_cm_[2]);
                        if (e12 > 1.8 || e02 > 1.8)
                            continue;

                        const std::array<cv::Vec3d, 3> trial_pts {
                            stereo_cands[a].p_pilot_cm,
                            stereo_cands[b].p_pilot_cm,
                            stereo_cands[c].p_pilot_cm
                        };

                        cv::Matx33d R_trial;
                        cv::Vec3d c0_trial, ct_trial;
                        double rms_err = 0.0;
                        if (!solve_kabsch_3pt(template_p0_, trial_pts, R_trial, c0_trial, ct_trial, rms_err))
                            continue;
                        if (rms_err > 1.5)
                            continue;

                        double cost = 3.0 * rms_err +
                                      0.12 * (stereo_cands[a].ray_err_mm +
                                              stereo_cands[b].ray_err_mm +
                                              stereo_cands[c].ray_err_mm);

                        if (has_last_pts_ && !in_loss_)
                        {
                            const double step = (cv::norm(trial_pts[0] - last_pts_pilot_[0]) +
                                                 cv::norm(trial_pts[1] - last_pts_pilot_[1]) +
                                                 cv::norm(trial_pts[2] - last_pts_pilot_[2])) / 3.0;
                            cost += 0.65 * step;
                        }
                        else if (trial_pts[0][1] < trial_pts[2][1])
                        {
                            // Mild upright preference when re-acquiring after total occlusion
                            cost += 4.0;
                        }

                        if (cost < best_cost)
                        {
                            best_cost = cost;
                            best_perm = { a, b, c };
                            have_triplet = true;
                        }
                    }
                }
            }

            if (have_triplet)
            {
                for (int i = 0; i < 3; ++i)
                {
                    matched_pts[static_cast<size_t>(i)] = stereo_cands[best_perm[static_cast<size_t>(i)]].p_pilot_cm;
                    matched_uv[static_cast<size_t>(i)] = stereo_cands[best_perm[static_cast<size_t>(i)]].uv_left;
                }
            }
        }

        // Single-eye P3P fallback if one LED clips the edge of the Right IR FOV
        if (!have_triplet && has_last_pts_ && !in_loss_)
        {
            have_triplet = try_single_eye_p3p_fallback(left_blobs, frame, matched_pts, matched_uv);
        }

        if (!have_triplet)
            return handle_tracking_loss(false);
    }

    // Populate LED overlay telemetry
    const double mean_z_cm = (matched_pts[0][2] + matched_pts[1][2] + matched_pts[2][2]) / 3.0;
    res.median_depth_cm = static_cast<float>(mean_z_cm);
    res.valid_landmarks = 3;
    for (int i = 0; i < 3; ++i)
    {
        res.clip_leds[static_cast<size_t>(i)].uv = matched_uv[static_cast<size_t>(i)];
        res.clip_leds[static_cast<size_t>(i)].depth_cm = static_cast<float>(matched_pts[static_cast<size_t>(i)][2]);
        res.clip_leds[static_cast<size_t>(i)].valid = true;
    }

    if (mean_z_cm > kPilotAwayCm)
    {
        return handle_tracking_loss(true);
    }

    // Stage 4: Neutral 3D Triangle Template Calibration
    if (!calibrated_)
    {
        for (int i = 0; i < 3; ++i)
            calib_sum_[static_cast<size_t>(i)] += matched_pts[static_cast<size_t>(i)];
        ++calib_count_;
        res.calib_progress = calib_count_;
        res.state = TrackingState::Calibrating;

        if (calib_count_ >= calib_target_)
        {
            const double inv = 1.0 / static_cast<double>(calib_count_);
            for (int i = 0; i < 3; ++i)
                template_p0_[static_cast<size_t>(i)] = calib_sum_[static_cast<size_t>(i)] * inv;

            template_edge_len_cm_[0] = cv::norm(template_p0_[0] - template_p0_[1]);
            template_edge_len_cm_[1] = cv::norm(template_p0_[1] - template_p0_[2]);
            template_edge_len_cm_[2] = cv::norm(template_p0_[0] - template_p0_[2]);

            if (triangle_area_cm2(template_p0_[0], template_p0_[1], template_p0_[2]) >= 0.8)
            {
                calibrated_ = true;
                has_last_pts_ = true;
                last_pts_pilot_ = template_p0_;
                last_clip_centroid_ = (template_p0_[0] + template_p0_[1] + template_p0_[2]) * (1.0 / 3.0);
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

    // Stage 5: 3D-to-3D Rigid Registration (Kabsch / cv::SVD) + 3D Clip-to-Head Pivot Compensation
    cv::Matx33d R;
    cv::Vec3d c0, ct;
    double rms_err = 0.0;
    if (!solve_kabsch_3pt(template_p0_, matched_pts, R, c0, ct, rms_err) || rms_err > 1.5)
    {
        return handle_tracking_loss(false);
    }

    // Extract right-handed Pilot Frame Tait-Bryan angles (Y_yaw * X_pitch * Z_roll)
    const double r02 = R(0, 2);
    const double r10 = R(1, 0);
    const double r11 = R(1, 1);
    const double r12 = R(1, 2);
    const double r22 = R(2, 2);

    const double pitch_deg = std::atan2(-r12, std::sqrt(r02 * r02 + r22 * r22)) * kRadToDeg;
    const double yaw_deg = std::atan2(-r02, r22) * kRadToDeg;
    const double roll_deg = std::atan2(-r10, r11) * kRadToDeg;

    // 3D headset-clip to head/neck pivot arc compensation:
    // clip_offset_cm_ is the vector from head pivot to clip centroid at neutral pose.
    // t_cm = (ct - c0) - (R * p_offset - p_offset)
    const cv::Vec3d R_p_offset = R * clip_offset_cm_;
    const cv::Vec3d t_cm = (ct - c0) - (R_p_offset - clip_offset_cm_);

    const std::array<double, 6> candidate {
        t_cm[0], t_cm[1], t_cm[2],
        yaw_deg, pitch_deg, roll_deg
    };

    for (double v : candidate)
    {
        if (!std::isfinite(v))
            return handle_tracking_loss(false);
    }

    // Stage 6: Single-frame spike guard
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

        if (consecutive_spike_rejects_ < 4)
        {
            res.pose = current_output_pose_;
            res.state = TrackingState::HoldLoss;
            res.inference_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t_start).count();
            return res;
        }
        consecutive_spike_rejects_ = 0;
    }
    else
    {
        consecutive_spike_rejects_ = 0;
    }

    in_loss_ = false;
    has_last_pts_ = true;
    last_pts_pilot_ = matched_pts;
    last_clip_centroid_ = ct;
    has_last_pose_ = true;
    last_valid_pose_ = candidate;

    // Stage 7: Velocity-adaptive 1-Euro smoothing
    std::array<double, 6> filtered = candidate;
    if (adaptive_filter_enabled_ && smoothing_strength_ > 0)
    {
        const double s = static_cast<double>(smoothing_strength_) / 100.0;
        // Slightly higher base bandwidth than FaceMesh since stereo IR LEDs have minimal raw jitter
        const double pos_min_cutoff = 3.2 - 2.7 * s;
        const double rot_min_cutoff = 4.0 - 3.3 * s;
        const double pos_beta = 0.28 - 0.16 * s;
        const double rot_beta = 0.20 - 0.10 * s;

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
