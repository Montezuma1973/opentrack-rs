#include "d455_pipeline.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace realsense_d455_ns {

namespace {

constexpr float kRadToDeg = 180.0f / static_cast<float>(std::numbers::pi);

// Fast (<0.4ms) percentile auto-gain + CLAHE for underexposed D455 emitter-OFF Left IR frames.
void enhance_ir_frame(const cv::Mat& ir_gray, cv::Mat& out_gray, cv::Ptr<cv::CLAHE>& clahe)
{
    std::array<int, 256> hist {};
    const int total = ir_gray.rows * ir_gray.cols;
    // Subsample every 2nd pixel in X & Y for ultra-fast histogram (~0.05ms)
    int sampled = 0;
    for (int r = 0; r < ir_gray.rows; r += 2)
    {
        const uint8_t* row = ir_gray.ptr<uint8_t>(r);
        for (int c = 0; c < ir_gray.cols; c += 2)
        {
            ++hist[row[c]];
            ++sampled;
        }
    }

    const int lo_target = sampled / 50;          // 2nd percentile
    const int hi_target = sampled - sampled / 50; // 98th percentile
    int acc = 0, p_lo = 0, p_hi = 255;
    for (int i = 0; i < 256; ++i)
    {
        acc += hist[i];
        if (acc >= lo_target) { p_lo = i; break; }
    }
    acc = 0;
    for (int i = 0; i < 256; ++i)
    {
        acc += hist[i];
        if (acc >= hi_target) { p_hi = i; break; }
    }

    const int span = std::max(12, p_hi - p_lo);
    cv::Mat lut(1, 256, CV_8UC1);
    uint8_t* lut_ptr = lut.ptr<uint8_t>(0);
    // Apply linear stretch + mild gamma (0.75) to lift dark-room facial detail cleanly
    for (int i = 0; i < 256; ++i)
    {
        const float norm = std::clamp(static_cast<float>(i - p_lo) / static_cast<float>(span), 0.0f, 1.0f);
        const float lifted = std::pow(norm, 0.75f);
        lut_ptr[i] = static_cast<uint8_t>(std::clamp(std::lround(lifted * 255.0f), 0L, 255L));
    }

    cv::LUT(ir_gray, lut, out_gray);
    if (!clahe)
        clahe = cv::createCLAHE(2.5, cv::Size(8, 8));
    clahe->apply(out_gray, out_gray);
    (void)total;
}

cv::Matx33f build_leveling_matrix(const cv::Vec3f& accel_avg,
                                  float& out_pitch_deg,
                                  float& out_roll_deg)
{
    const float norm = cv::norm(accel_avg);
    if (norm < 1e-3f)
    {
        out_pitch_deg = 0.0f;
        out_roll_deg = 0.0f;
        return cv::Matx33f::eye();
    }

    // D455 optical frame: +X right, +Y down, +Z forward out of lenses.
    // Accelerometer measures proper acceleration (upward reaction to gravity):
    // when camera is perfectly level upright, accel_avg ~ (0, -9.81, 0).
    cv::Vec3f up_cam = accel_avg * (1.0f / norm);
    if (up_cam[1] > 0.0f)
    {
        // Guard against inverted accelerometer sign conventions
        up_cam = -up_cam;
    }

    // World-down axis expressed in camera coordinates
    const cv::Vec3f y_world = -up_cam;

    // Project camera forward (0, 0, 1) onto horizontal plane perpendicular to y_world
    const cv::Vec3f cam_fwd(0.0f, 0.0f, 1.0f);
    cv::Vec3f z_world = cam_fwd - (cam_fwd.dot(y_world)) * y_world;
    const float z_norm = cv::norm(z_world);
    if (z_norm < 1e-3f)
    {
        out_pitch_deg = 0.0f;
        out_roll_deg = 0.0f;
        return cv::Matx33f::eye();
    }
    z_world *= (1.0f / z_norm);

    // Right-handed world-right axis: y_world x z_world (check: (0,1,0)x(0,0,1)=(1,0,0))
    cv::Vec3f x_world = y_world.cross(z_world);
    const float x_norm = cv::norm(x_world);
    if (x_norm < 1e-3f)
    {
        out_pitch_deg = 0.0f;
        out_roll_deg = 0.0f;
        return cv::Matx33f::eye();
    }
    x_world *= (1.0f / x_norm);

    // Rows of R_level are [x_world^T; y_world^T; z_world^T] so R_level * p_cam = p_world
    cv::Matx33f R(
        x_world[0], x_world[1], x_world[2],
        y_world[0], y_world[1], y_world[2],
        z_world[0], z_world[1], z_world[2]
    );

    // Human-readable mounting tilt angles
    out_pitch_deg = std::atan2(accel_avg[2], -accel_avg[1]) * kRadToDeg;
    out_roll_deg = std::atan2(accel_avg[0], -accel_avg[1]) * kRadToDeg;
    return R;
}

} // namespace

ImuLevelResult D455Pipeline::sample_imu_gravity(std::string& out_info)
{
    ImuLevelResult result;
    try
    {
        rs2::pipeline imu_pipe;
        rs2::config imu_cfg;
        // Request 100 Hz BMI055 accelerometer (fallback to default rate if 100 Hz unavailable)
        try
        {
            imu_cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F, 100);
            imu_pipe.start(imu_cfg);
        }
        catch (const rs2::error&)
        {
            rs2::config fallback_cfg;
            fallback_cfg.enable_stream(RS2_STREAM_ACCEL, RS2_FORMAT_MOTION_XYZ32F);
            imu_pipe.start(fallback_cfg);
        }

        // RAII guard ensures imu_pipe.stop() always runs
        struct PipeStopper
        {
            rs2::pipeline& p;
            ~PipeStopper() noexcept
            {
                try { p.stop(); } catch (...) {}
            }
        } stopper { imu_pipe };

        cv::Vec3d sum(0.0, 0.0, 0.0);
        int count = 0;
        constexpr int kTargetSamples = 20;

        for (int attempt = 0; attempt < 40 && count < kTargetSamples; ++attempt)
        {
            rs2::frameset fs;
            if (!imu_pipe.try_wait_for_frames(&fs, 200))
                continue;
            if (auto mf = fs.first_or_default(RS2_STREAM_ACCEL).as<rs2::motion_frame>())
            {
                const rs2_vector d = mf.get_motion_data();
                if (std::isfinite(d.x) && std::isfinite(d.y) && std::isfinite(d.z))
                {
                    sum += cv::Vec3d(d.x, d.y, d.z);
                    ++count;
                }
            }
        }

        if (count >= 5)
        {
            const cv::Vec3f avg(
                static_cast<float>(sum[0] / count),
                static_cast<float>(sum[1] / count),
                static_cast<float>(sum[2] / count)
            );
            result.R_level = build_leveling_matrix(avg, result.mount_pitch_deg, result.mount_roll_deg);
            result.valid = true;
            out_info = "BMI055 IMU calibrated";
        }
        else
        {
            out_info = "IMU yielded insufficient samples; using identity level";
        }
    }
    catch (const rs2::error& e)
    {
        out_info = std::string("IMU unavailable: ") + e.what();
    }
    catch (const std::exception& e)
    {
        out_info = std::string("IMU error: ") + e.what();
    }
    return result;
}

bool D455Pipeline::start(const D455StartConfig& start_cfg, std::string& out_error)
{
    stop();

    try
    {
        rs2::context ctx;
        auto devices = ctx.query_devices();
        if (devices.size() == 0)
        {
            out_error = "No Intel RealSense device detected. Connect the D455 to a USB 3.2 port.";
            return false;
        }

        device_name_ = devices[0].get_info(RS2_CAMERA_INFO_NAME);
        tracking_mode_ = start_cfg.tracking_mode;
        mode_ = start_cfg.stream_mode;
        align_to_color_.reset();
        alternating_emitter_active_ = false;
        cached_laser_depth_.release();

        // Configure emitter & exposure BEFORE starting the stream!
        // On D455 Windows UVC/MediaFoundation, toggling RS2_OPTION_EMITTER_ON_OFF
        // after pipe_.start() can stall the firmware stream on frame 1.
        if (auto pre_sensor = devices[0].first<rs2::depth_sensor>())
        {
            if (pre_sensor.supports(RS2_OPTION_EMITTER_ON_OFF))
                pre_sensor.set_option(RS2_OPTION_EMITTER_ON_OFF, 0.0f);

            if (tracking_mode_ == TrackingMode::TrackClipPro)
            {
                // Dedicated TrackClip Pro Stereo IR mode:
                // IR dot projector OFF + low manual exposure/gain so only the 3 IR LEDs shine.
                if (pre_sensor.supports(RS2_OPTION_EMITTER_ENABLED))
                    pre_sensor.set_option(RS2_OPTION_EMITTER_ENABLED, 0.0f);

                if (pre_sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
                    pre_sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 0.0f);

                if (pre_sensor.supports(RS2_OPTION_EXPOSURE))
                {
                    const auto range = pre_sensor.get_option_range(RS2_OPTION_EXPOSURE);
                    const float clamped = std::clamp(
                        static_cast<float>(start_cfg.clip_ir_exposure_us),
                        range.min,
                        range.max
                    );
                    pre_sensor.set_option(RS2_OPTION_EXPOSURE, clamped);
                }

                if (pre_sensor.supports(RS2_OPTION_GAIN))
                {
                    const auto range = pre_sensor.get_option_range(RS2_OPTION_GAIN);
                    const float clamped = std::clamp(
                        static_cast<float>(start_cfg.clip_ir_gain),
                        range.min,
                        range.max
                    );
                    pre_sensor.set_option(RS2_OPTION_GAIN, clamped);
                }
            }
            else
            {
                // Face Tracking mode: restore IR auto-exposure in case we previously ran TrackClip Pro
                if (pre_sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
                    pre_sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1.0f);

                const bool use_alternating =
                    start_cfg.ir_emitter_enabled &&
                    mode_ == StreamMode::LeftIR_90FPS &&
                    pre_sensor.supports(RS2_OPTION_EMITTER_ON_OFF);

                if (pre_sensor.supports(RS2_OPTION_EMITTER_ENABLED))
                    pre_sensor.set_option(RS2_OPTION_EMITTER_ENABLED, start_cfg.ir_emitter_enabled ? 1.0f : 0.0f);

                if (start_cfg.ir_emitter_enabled && pre_sensor.supports(RS2_OPTION_LASER_POWER))
                {
                    const auto range = pre_sensor.get_option_range(RS2_OPTION_LASER_POWER);
                    const float clamped = std::clamp(
                        static_cast<float>(start_cfg.laser_power_mw),
                        range.min,
                        std::min(range.max, 360.0f)
                    );
                    pre_sensor.set_option(RS2_OPTION_LASER_POWER, clamped);
                }

                if (use_alternating)
                {
                    pre_sensor.set_option(RS2_OPTION_EMITTER_ON_OFF, 1.0f);
                    alternating_emitter_active_ = true;
                }
            }
        }

        auto try_start_config = [&](int requested_fps) -> bool
        {
            rs2::config cfg;
            if (tracking_mode_ == TrackingMode::TrackClipPro)
            {
                // Pure 90 FPS Stereo IR (Left IR index 1 + Right IR index 2), no Depth/Color needed
                cfg.enable_stream(RS2_STREAM_INFRARED, 1, kStreamWidth, kStreamHeight, RS2_FORMAT_Y8, requested_fps);
                cfg.enable_stream(RS2_STREAM_INFRARED, 2, kStreamWidth, kStreamHeight, RS2_FORMAT_Y8, requested_fps);
                profile_ = pipe_.start(cfg);
                active_fps_ = requested_fps;
                return true;
            }
            else if (mode_ == StreamMode::LeftIR_90FPS)
            {
                // Left IR (index 1) shares exact optical centerline & intrinsics with Depth on D455
                cfg.enable_stream(RS2_STREAM_INFRARED, 1, kStreamWidth, kStreamHeight, RS2_FORMAT_Y8, requested_fps);
                cfg.enable_stream(RS2_STREAM_DEPTH, kStreamWidth, kStreamHeight, RS2_FORMAT_Z16, requested_fps);
                profile_ = pipe_.start(cfg);
                active_fps_ = requested_fps;
                return true;
            }
            else
            {
                // RGB Color mode strictly capped at 60 FPS (D455 RGB max @ 848x480)
                const int rgb_fps = std::min(requested_fps, kRgbFps);
                cfg.enable_stream(RS2_STREAM_COLOR, kStreamWidth, kStreamHeight, RS2_FORMAT_BGR8, rgb_fps);
                cfg.enable_stream(RS2_STREAM_DEPTH, kStreamWidth, kStreamHeight, RS2_FORMAT_Z16, rgb_fps);
                profile_ = pipe_.start(cfg);
                active_fps_ = rgb_fps;
                return true;
            }
        };

        if (tracking_mode_ == TrackingMode::TrackClipPro || mode_ == StreamMode::LeftIR_90FPS)
        {
            try
            {
                try_start_config(kIrFps);
            }
            catch (const rs2::error&)
            {
                // Fallback to 60 FPS if connected over a bandwidth-limited USB port
                try_start_config(60);
            }
        }
        else
        {
            try
            {
                try_start_config(kRgbFps);
            }
            catch (const rs2::error&)
            {
                try_start_config(30);
            }
            align_to_color_ = std::make_unique<rs2::align>(RS2_STREAM_COLOR);
        }

        // Query depth scale, intrinsics, and stereo extrinsics
        if (auto depth_sensor = profile_.get_device().first<rs2::depth_sensor>())
        {
            depth_scale_ = depth_sensor.get_depth_scale();
        }
        else
        {
            depth_scale_ = 0.001f;
        }

        if (tracking_mode_ == TrackingMode::TrackClipPro)
        {
            auto left_stream = profile_.get_stream(RS2_STREAM_INFRARED, 1).as<rs2::video_stream_profile>();
            auto right_stream = profile_.get_stream(RS2_STREAM_INFRARED, 2).as<rs2::video_stream_profile>();
            intrinsics_ = left_stream.get_intrinsics();
            right_intrinsics_ = right_stream.get_intrinsics();
            extrinsics_r_to_l_ = right_stream.get_extrinsics_to(left_stream);
            running_ = true;
            // Re-assert manual exposure/gain once streaming is active
            apply_clip_ir_options(start_cfg.clip_ir_exposure_us, start_cfg.clip_ir_gain);
            return true;
        }

        if (mode_ == StreamMode::LeftIR_90FPS)
        {
            auto depth_stream = profile_.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
            intrinsics_ = depth_stream.get_intrinsics();
        }
        else
        {
            auto color_stream = profile_.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
            intrinsics_ = color_stream.get_intrinsics();
        }

        running_ = true;
        return true;
    }
    catch (const rs2::error& e)
    {
        out_error = std::string("RealSense SDK error: ") + e.what();
        stop();
        return false;
    }
    catch (const std::exception& e)
    {
        out_error = std::string("RealSense startup error: ") + e.what();
        stop();
        return false;
    }
}

void D455Pipeline::stop() noexcept
{
    if (running_)
    {
        try
        {
            if (auto ds = profile_.get_device().first<rs2::depth_sensor>())
            {
                if (alternating_emitter_active_ && ds.supports(RS2_OPTION_EMITTER_ON_OFF))
                    ds.set_option(RS2_OPTION_EMITTER_ON_OFF, 0.0f);
                if (tracking_mode_ == TrackingMode::TrackClipPro && ds.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
                    ds.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1.0f);
            }
            pipe_.stop();
        }
        catch (...)
        {
            // Never throw during deterministic RAII teardown
        }
        running_ = false;
    }
    alternating_emitter_active_ = false;
    cached_laser_depth_.release();
    align_to_color_.reset();
    profile_ = rs2::pipeline_profile {};
}

void D455Pipeline::apply_ir_emitter_options(bool enabled, int laser_power_mw) noexcept
{
    if (!running_ || tracking_mode_ != TrackingMode::FaceMesh)
        return;

    try
    {
        auto depth_sensor = profile_.get_device().first<rs2::depth_sensor>();
        if (!depth_sensor)
            return;

        // Only adjust laser power / emitter state safely without toggling EMITTER_ON_OFF mid-stream
        // (toggling EMITTER_ON_OFF while streaming can stall D455 UVC on Windows; restart applies mode changes).
        if (!alternating_emitter_active_ && depth_sensor.supports(RS2_OPTION_EMITTER_ENABLED))
        {
            depth_sensor.set_option(RS2_OPTION_EMITTER_ENABLED, enabled ? 1.0f : 0.0f);
        }

        if (enabled && depth_sensor.supports(RS2_OPTION_LASER_POWER))
        {
            const auto range = depth_sensor.get_option_range(RS2_OPTION_LASER_POWER);
            const float clamped = std::clamp(
                static_cast<float>(laser_power_mw),
                range.min,
                std::min(range.max, 360.0f)
            );
            depth_sensor.set_option(RS2_OPTION_LASER_POWER, clamped);
        }
    }
    catch (...)
    {
        // Ignore transient USB control transfer errors
    }
}

void D455Pipeline::apply_clip_ir_options(int exposure_us, int gain) noexcept
{
    if (!running_ || tracking_mode_ != TrackingMode::TrackClipPro)
        return;

    try
    {
        auto depth_sensor = profile_.get_device().first<rs2::depth_sensor>();
        if (!depth_sensor)
            return;

        if (depth_sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
            depth_sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 0.0f);

        if (depth_sensor.supports(RS2_OPTION_EMITTER_ENABLED))
            depth_sensor.set_option(RS2_OPTION_EMITTER_ENABLED, 0.0f);

        if (depth_sensor.supports(RS2_OPTION_EXPOSURE))
        {
            const auto range = depth_sensor.get_option_range(RS2_OPTION_EXPOSURE);
            const float clamped = std::clamp(
                static_cast<float>(exposure_us),
                range.min,
                range.max
            );
            depth_sensor.set_option(RS2_OPTION_EXPOSURE, clamped);
        }

        if (depth_sensor.supports(RS2_OPTION_GAIN))
        {
            const auto range = depth_sensor.get_option_range(RS2_OPTION_GAIN);
            const float clamped = std::clamp(
                static_cast<float>(gain),
                range.min,
                range.max
            );
            depth_sensor.set_option(RS2_OPTION_GAIN, clamped);
        }
    }
    catch (...)
    {
        // Ignore transient USB control transfer errors
    }
}

std::optional<D455FrameBundle> D455Pipeline::poll_frame(unsigned int timeout_ms)
{
    if (!running_)
        return std::nullopt;

    try
    {
        if (tracking_mode_ == TrackingMode::TrackClipPro)
        {
            rs2::frameset frames;
            if (!pipe_.try_wait_for_frames(&frames, timeout_ms))
                return std::nullopt;

            rs2::video_frame ir_left = frames.get_infrared_frame(1);
            rs2::video_frame ir_right = frames.get_infrared_frame(2);
            if (!ir_left || !ir_right)
                return std::nullopt;

            D455FrameBundle out;
            out.is_stereo_ir = true;
            out.intrinsics = intrinsics_;
            out.right_intrinsics = right_intrinsics_;
            out.extrinsics_r_to_l = extrinsics_r_to_l_;
            out.timestamp_ms = ir_left.get_timestamp();

            out.ir_left_u8 = cv::Mat(
                ir_left.get_height(), ir_left.get_width(), CV_8UC1,
                const_cast<void*>(ir_left.get_data())).clone();
            out.ir_right_u8 = cv::Mat(
                ir_right.get_height(), ir_right.get_width(), CV_8UC1,
                const_cast<void*>(ir_right.get_data())).clone();
            cv::cvtColor(out.ir_left_u8, out.visual_bgr, cv::COLOR_GRAY2BGR);
            return out;
        }
        // In hardware alternating-emitter mode, emitter-ON frames refresh our
        // dense laser-projected depth buffer and emitter-OFF frames provide the
        // dot-free Left IR image paired with that laser depth.
        const int max_polls = alternating_emitter_active_ ? 3 : 1;
        for (int attempt = 0; attempt < max_polls; ++attempt)
        {
            rs2::frameset frames;
            if (!pipe_.try_wait_for_frames(&frames, timeout_ms))
                return std::nullopt;

            if (align_to_color_)
            {
                frames = align_to_color_->process(frames);
            }

            rs2::depth_frame depth = frames.get_depth_frame();
            if (!depth)
                continue;

            const int dw = depth.get_width();
            const int dh = depth.get_height();

            if (mode_ == StreamMode::LeftIR_90FPS)
            {
                rs2::video_frame ir = frames.get_infrared_frame(1);
                if (!ir)
                    continue;

                if (alternating_emitter_active_ &&
                    ir.supports_frame_metadata(RS2_FRAME_METADATA_FRAME_EMITTER_MODE))
                {
                    const auto em_mode = ir.get_frame_metadata(RS2_FRAME_METADATA_FRAME_EMITTER_MODE);
                    if (em_mode == 1)
                    {
                        // Emitter ON frame: cache dense laser-projected stereo depth and wait for clean IR frame
                        cached_laser_depth_ = cv::Mat(dh, dw, CV_16UC1, const_cast<void*>(depth.get_data())).clone();
                        continue;
                    }
                }

                D455FrameBundle out;
                out.depth_scale = depth_scale_;
                out.intrinsics = intrinsics_;
                out.timestamp_ms = depth.get_timestamp();

                if (alternating_emitter_active_ &&
                    !cached_laser_depth_.empty() &&
                    cached_laser_depth_.rows == dh &&
                    cached_laser_depth_.cols == dw)
                {
                    out.depth_u16 = cached_laser_depth_.clone();
                }
                else
                {
                    out.depth_u16 = cv::Mat(dh, dw, CV_16UC1, const_cast<void*>(depth.get_data())).clone();
                }

                const int iw = ir.get_width();
                const int ih = ir.get_height();
                cv::Mat ir_gray(ih, iw, CV_8UC1, const_cast<void*>(ir.get_data()));
                enhance_ir_frame(ir_gray, ir_enhanced_, ir_clahe_);
                cv::cvtColor(ir_enhanced_, out.visual_bgr, cv::COLOR_GRAY2BGR);
                return out;
            }
            else
            {
                rs2::video_frame color = frames.get_color_frame();
                if (!color)
                    continue;

                D455FrameBundle out;
                out.depth_scale = depth_scale_;
                out.intrinsics = intrinsics_;
                out.timestamp_ms = depth.get_timestamp();
                out.depth_u16 = cv::Mat(dh, dw, CV_16UC1, const_cast<void*>(depth.get_data())).clone();

                const int cw = color.get_width();
                const int ch = color.get_height();
                out.visual_bgr = cv::Mat(ch, cw, CV_8UC3, const_cast<void*>(color.get_data())).clone();
                return out;
            }
        }
        return std::nullopt;
    }
    catch (const rs2::error&)
    {
        return std::nullopt;
    }
}

} // namespace realsense_d455_ns
