/* Copyright (c) 2013, 2015 Stanislaw Halik <sthalik@misaki.pl>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 */

#include "pose-widget.hpp"
#include "compat/check-visible.hpp"
#include "compat/math.hpp"

#include <QPainter>
#include <QQuaternion>
#include <QRadialGradient>
#include <QtEvents>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace pose_widget_impl {

namespace {

constexpr float kPi = static_cast<float>(std::numbers::pi);

// Parametric anatomical 3D human head surface (+X right, +Y down, +Z forward toward viewer)
QVector3D eval_head_surface(float phi, float theta)
{
    const float cp = std::cos(phi);
    const float sp = std::sin(phi);
    const float ct = std::cos(theta); // +1 front face, -1 back of cranium
    const float st = std::sin(theta); // +/-1 left/right sides

    // Base human cranium proportions
    float rx = 0.72f;
    float ry = 0.94f;
    float rz = 0.84f;

    // Slight forehead flattening and upper-cranium fullness
    if (sp < -0.15f && ct > 0.25f)
    {
        rz -= 0.045f * std::pow(ct, 2.0f) * std::clamp((-sp - 0.15f) / 0.65f, 0.0f, 1.0f);
    }

    // Cheekbone / zygomatic subtle prominence around eye/cheek transition
    const float cheek_y = std::exp(-std::pow((sp - 0.12f) / 0.24f, 2.0f));
    const float cheek_t = std::exp(-std::pow((std::fabs(theta) - 0.62f) / 0.34f, 2.0f));
    rx += 0.055f * cheek_y * cheek_t;
    rz += 0.035f * cheek_y * cheek_t;

    // Taper lower face into realistic mandible / jawline & pointed chin
    if (sp > 0.05f)
    {
        const float lower = std::clamp((sp - 0.05f) / 0.88f, 0.0f, 1.0f);
        const float front_mask = std::clamp((ct + 0.35f) / 1.35f, 0.0f, 1.0f);
        // Narrow jaw width smoothly toward chin
        rx *= (1.0f - 0.42f * std::pow(lower, 1.35f) * (0.55f + 0.45f * front_mask));

        // Chin extension downward & slightly forward at centerline
        const float chin_center = std::exp(-std::pow(theta / 0.45f, 2.0f));
        const float chin_y = std::exp(-std::pow((sp - 0.80f) / 0.24f, 2.0f));
        ry += 0.095f * chin_y * chin_center;
        rz += 0.065f * chin_y * chin_center;

        // Tuck rear skull base inward above the neck (occipital curve)
        if (ct < -0.10f)
        {
            const float back_mask = std::clamp((-ct - 0.10f) / 0.90f, 0.0f, 1.0f);
            rz *= (1.0f - 0.30f * lower * back_mask);
            ry *= (1.0f - 0.14f * lower * back_mask);
        }
    }

    float x = rx * cp * st;
    float y = ry * sp;
    float z = rz * cp * ct;

    if (ct > 0.15f)
    {
        // Subtle orbital eye socket indentations (left & right)
        const float eye_dx = (std::fabs(x) - 0.25f) / 0.14f;
        const float eye_dy = (y + 0.11f) / 0.11f;
        const float socket = std::exp(-(eye_dx * eye_dx + eye_dy * eye_dy));
        z -= 0.075f * socket * ct;

        // Brow ridge prominence directly above the eye sockets
        const float brow_dx = x / 0.42f;
        const float brow_dy = (y + 0.24f) / 0.075f;
        const float brow = std::exp(-(brow_dx * brow_dx * 0.65f + brow_dy * brow_dy));
        z += 0.045f * brow * ct;

        // Gentle nasal bridge swell integrated into facial shell
        const float nose_dx = x / 0.10f;
        const float nose_dy = (y - 0.05f) / 0.18f;
        const float nose_swell = std::exp(-(nose_dx * nose_dx + nose_dy * nose_dy));
        z += 0.085f * nose_swell * ct;

        // Subtle mouth/chin groove (mentolabial sulcus)
        const float sulcus_dx = x / 0.24f;
        const float sulcus_dy = (y - 0.62f) / 0.075f;
        const float sulcus = std::exp(-(sulcus_dx * sulcus_dx + sulcus_dy * sulcus_dy));
        z -= 0.040f * sulcus * ct;
    }

    return QVector3D(x, y, z);
}

QVector3D estimate_surface_normal(float phi, float theta)
{
    constexpr float eps = 0.02f;
    const QVector3D p_phi = eval_head_surface(std::clamp(phi + eps, -kPi * 0.495f, kPi * 0.495f), theta) -
                            eval_head_surface(std::clamp(phi - eps, -kPi * 0.495f, kPi * 0.495f), theta);
    const QVector3D p_th  = eval_head_surface(phi, theta + eps) -
                            eval_head_surface(phi, theta - eps);
    QVector3D n = QVector3D::crossProduct(p_th, p_phi);
    if (n.lengthSquared() < 1e-6f)
        return eval_head_surface(phi, theta).normalized();
    n.normalize();
    if (QVector3D::dotProduct(n, eval_head_surface(phi, theta)) < 0.0f)
        n = -n;
    return n;
}

} // namespace

pose_widget::pose_widget(QWidget* parent) : QWidget(parent)
{
    build_head_point_cloud();
    mirror.setFocusPolicy(Qt::NoFocus);
}

void pose_widget::build_head_point_cloud()
{
    head_dots_.clear();
    head_dots_.reserve(540);

    auto add_dot = [this](const QVector3D& pos, const QVector3D& normal, float size, DotRole role) {
        head_dots_.push_back(HeadDot{ pos, normal.normalized(), size, role });
    };

    // 1. Cranium & facial volumetric shell (latitude-compensated uniform dot spacing)
    constexpr int kLatRings = 16;
    for (int i = 0; i <= kLatRings; ++i)
    {
        const float frac = static_cast<float>(i) / static_cast<float>(kLatRings);
        // From crown (-0.48*pi) down to under-chin (+0.43*pi)
        const float phi = (-0.48f + frac * 0.91f) * kPi;
        const float ring_scale = std::max(0.18f, std::cos(phi));
        const int n_lon = std::max(6, static_cast<int>(std::lround(28.0f * ring_scale)));

        for (int j = 0; j < n_lon; ++j)
        {
            const float theta = -kPi + (2.0f * kPi * (static_cast<float>(j) + 0.5f * (i % 2))) /
                                static_cast<float>(n_lon);
            // Skip bottom-rear opening where neck joins skull
            if (phi > 0.27f * kPi && std::cos(theta) < -0.15f)
                continue;

            const QVector3D pos = eval_head_surface(phi, theta);
            const QVector3D norm = estimate_surface_normal(phi, theta);
            add_dot(pos, norm, 1.0f, DotRole::Shell);
        }
    }

    // Crown apex dot
    add_dot(QVector3D(0.0f, -0.94f, -0.02f), QVector3D(0.0f, -1.0f, 0.0f), 1.0f, DotRole::Shell);

    // 2. Sculpted 3D Nose (strong directional pointer in front, 3/4, and side profile)
    // Nasal bridge centerline from glabella to tip to subnasale
    const QVector3D bridge_pts[] = {
        { 0.00f, -0.20f, 0.85f }, // Glabella
        { 0.00f, -0.10f, 0.88f }, // Upper bridge
        { 0.00f,  0.00f, 0.93f }, // Mid bridge
        { 0.00f,  0.09f, 1.00f }, // Lower bridge
        { 0.00f,  0.17f, 1.06f }, // Nose tip (Accent)
        { 0.00f,  0.23f, 0.96f }, // Columella
        { 0.00f,  0.27f, 0.86f }, // Subnasale
    };
    for (int k = 0; k < 7; ++k)
    {
        const bool is_tip = (k == 4);
        add_dot(bridge_pts[k],
                QVector3D(0.0f, is_tip ? 0.1f : -0.05f, 1.0f),
                is_tip ? 1.18f : 1.02f,
                is_tip ? DotRole::Accent : DotRole::Feature);
    }
    // Nasal side slopes & alar wings
    for (float side : { -1.0f, 1.0f })
    {
        add_dot(QVector3D(side * 0.055f,  0.00f, 0.88f), QVector3D(side * 0.5f, 0.0f, 0.85f), 0.95f, DotRole::Feature);
        add_dot(QVector3D(side * 0.075f,  0.10f, 0.93f), QVector3D(side * 0.6f, 0.1f, 0.80f), 1.00f, DotRole::Feature);
        add_dot(QVector3D(side * 0.115f,  0.20f, 0.90f), QVector3D(side * 0.7f, 0.2f, 0.70f), 1.05f, DotRole::Feature);
        add_dot(QVector3D(side * 0.075f,  0.24f, 0.92f), QVector3D(side * 0.4f, 0.4f, 0.82f), 0.95f, DotRole::Feature);
    }

    // 3. Left & Right Eyes + Eyebrow Ridges
    for (float side : { -1.0f, 1.0f })
    {
        const float ex = side * 0.255f;
        const float ey = -0.105f;
        const float ez = 0.775f;

        // Eye pupil / center accent
        add_dot(QVector3D(ex, ey, ez + 0.02f), QVector3D(side * 0.18f, 0.0f, 0.98f), 1.12f, DotRole::Accent);

        // Almond eye contour (8 dots around orbit)
        for (int k = 0; k < 8; ++k)
        {
            const float a = (2.0f * kPi * static_cast<float>(k)) / 8.0f;
            const float ox = ex + 0.115f * std::cos(a);
            const float oy = ey + 0.052f * std::sin(a);
            const float oz = ez - 0.045f * std::pow(std::cos(a), 2.0f) - 0.015f * side * std::cos(a);
            add_dot(QVector3D(ox, oy, oz), QVector3D(side * 0.22f, 0.0f, 0.96f), 0.95f, DotRole::Feature);
        }

        // Eyebrow ridge arc (6 dots)
        for (int k = 0; k < 6; ++k)
        {
            const float t = static_cast<float>(k) / 5.0f; // 0 inner -> 1 outer
            const float bx = side * (0.11f + t * 0.30f);
            const float by = -0.235f - 0.035f * std::sin(t * kPi) + 0.018f * t;
            const float bz = 0.855f - 0.135f * t * t;
            add_dot(QVector3D(bx, by, bz), QVector3D(side * (0.15f + 0.35f * t), -0.18f, 0.90f), 1.12f, DotRole::Feature);
        }
    }

    // 4. Mouth / Lips contour (upper & lower lip arcs)
    for (int k = -4; k <= 4; ++k)
    {
        const float u = static_cast<float>(k) / 4.0f; // -1 .. +1
        const float mx = u * 0.215f;
        const float curve_z = 0.825f - 0.11f * u * u;
        const float bow = 0.015f * std::cos(u * kPi * 2.0f) * (1.0f - std::fabs(u));
        // Upper lip
        add_dot(QVector3D(mx, 0.445f - 0.018f * (1.0f - u * u) + bow, curve_z + 0.018f),
                QVector3D(u * 0.30f, 0.08f, 0.95f), 0.98f, DotRole::Feature);
        // Lower lip (skip corners already added)
        if (std::abs(k) < 4)
        {
            add_dot(QVector3D(mx, 0.485f + 0.025f * (1.0f - u * u), curve_z + 0.010f),
                    QVector3D(u * 0.30f, 0.18f, 0.93f), 0.95f, DotRole::Feature);
        }
    }

    // 5. Jawline / Chin contour highlights (crisp lower silhouette in front & profile)
    for (int k = -6; k <= 6; ++k)
    {
        const float u = static_cast<float>(k) / 6.0f; // -1 left jaw .. 0 chin .. +1 right jaw
        const float au = std::fabs(u);
        const float jx = u * 0.61f;
        const float jy = 0.84f - 0.42f * std::pow(au, 1.55f);
        const float jz = 0.72f - 0.84f * std::pow(au, 1.45f);
        add_dot(QVector3D(jx, jy, jz), QVector3D(u * 0.72f, 0.38f, 0.62f - 0.65f * au),
                0.96f - 0.14f * au, au > 0.72f ? DotRole::Shell : DotRole::Feature);
    }

    // 6. Left & Right Ears (C-shaped pinnae behind centerline for crisp yaw/roll reference)
    for (float side : { -1.0f, 1.0f })
    {
        for (int k = 0; k < 10; ++k)
        {
            const float t = static_cast<float>(k) / 9.0f; // top -> lobe
            const float a = -0.45f * kPi + t * 1.15f * kPi;
            const float ex = side * (0.72f + 0.095f * std::cos(a * 0.7f));
            const float ey = 0.06f + 0.21f * std::sin(a);
            const float ez = -0.08f - 0.10f * std::cos(a);
            add_dot(QVector3D(ex, ey, ez), QVector3D(side, 0.0f, 0.15f), 0.95f, DotRole::Ear);
        }
        // Inner ear ridge
        for (int k = 0; k < 4; ++k)
        {
            const float t = static_cast<float>(k) / 3.0f;
            const float ex = side * 0.75f;
            const float ey = -0.02f + t * 0.17f;
            const float ez = -0.07f - 0.04f * std::sin(t * kPi);
            add_dot(QVector3D(ex, ey, ez), QVector3D(side, 0.0f, 0.25f), 0.85f, DotRole::Ear);
        }
    }

    // 7. Tapered Neck & Collar Base (anchors pitch/roll/yaw visually)
    constexpr int kNeckRings = 4;
    for (int r = 0; r < kNeckRings; ++r)
    {
        const float f = static_cast<float>(r) / static_cast<float>(kNeckRings - 1);
        const float y = 0.84f + f * 0.36f;
        const float rad_x = 0.34f + f * 0.12f;
        const float rad_z = 0.34f + f * 0.08f;
        const float z_off = -0.10f - f * 0.03f;
        const int n_pts = 12 + r * 2;
        for (int j = 0; j < n_pts; ++j)
        {
            const float th = (2.0f * kPi * static_cast<float>(j)) / static_cast<float>(n_pts);
            const float x = rad_x * std::sin(th);
            const float z = z_off + rad_z * std::cos(th);
            add_dot(QVector3D(x, y, z), QVector3D(std::sin(th), 0.12f, std::cos(th)), 0.88f, DotRole::Neck);
        }
    }

    proj_buf_.reserve(head_dots_.size());
}

void pose_widget::present(double yaw, double pitch, double roll, double x, double y, double z)
{
    T = { x, y, z };
    R = { yaw, pitch, roll };

    repaint();
}

void pose_widget::resizeEvent(QResizeEvent *event)
{
    const int w = event->size().width();
    const int h = event->size().height();

    mirror.setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Minimum);
    mirror.move(w - mirror.width() - 4, h - mirror.height() - 2);
}

void pose_widget::paintEvent(QPaintEvent*)
{
    constexpr float XYZmax = 50.0f;
    constexpr float kCamDist = 4.6f;

    auto [ yaw, pitch, roll ] = R;
    auto [ x, y, z ] = T;

    const int w = width();
    const int h = height();
    const float cx = 0.5f * static_cast<float>(w);
    const float cy = 0.5f * static_cast<float>(h);

    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    // 1. Dark-slate background with subtle holographic radial glow & crosshair axes
    p.fillRect(rect(), QColor(0x14, 0x18, 0x21));
    {
        QRadialGradient glow(QPointF(cx, cy), static_cast<qreal>(std::min(w, h)) * 0.55);
        glow.setColorAt(0.0, QColor(6, 182, 212, 26));
        glow.setColorAt(0.55, QColor(59, 130, 246, 10));
        glow.setColorAt(1.0, QColor(20, 24, 33, 0));
        p.fillRect(rect(), glow);

        p.setPen(QPen(QColor(0x25, 0x2A, 0x37), 1, Qt::SolidLine));
        p.drawLine(w / 2, 0, w / 2, h);
        p.drawLine(0, h / 2, w, h / 2);
        p.drawRect(0, 0, w - 1, h - 1);
    }

    // 2. Match exact OpenTrack pose conventions & Mirror checkbox
    if (mirror.checkState() == Qt::Checked)
    {
        x = -x;
    }
    else
    {
        yaw = -yaw;
        roll = -roll;
    }
    y = -y;

    const QQuaternion q = QQuaternion::fromEulerAngles(
        static_cast<float>(pitch),
        static_cast<float>(yaw),
        static_cast<float>(roll)
    );

    const float tx = static_cast<float>(x) / XYZmax * 1.15f;
    const float ty = static_cast<float>(y) / XYZmax * 1.15f;
    const float tz = -static_cast<float>(z) / XYZmax * 1.05f;

    const float min_dim = static_cast<float>(std::min(w, h));
    const float base_scale = min_dim * 0.34f;
    const float radius_scale = std::clamp(min_dim / 220.0f, 0.72f, 1.85f);

    // 3. Transform & perspective-project all 3D head dots
    proj_buf_.clear();
    for (const HeadDot& d : head_dots_)
    {
        const QVector3D pr = q.rotatedVector(d.pos);
        const QVector3D nr = q.rotatedVector(d.normal);

        const float depth = std::max(1.25f, kCamDist - (pr.z() + tz));
        const float persp = (kCamDist * base_scale) / depth;
        const float sx = cx + (pr.x() + tx) * persp;
        const float sy = cy + (pr.y() + ty) * persp;

        if (sx < -12.0f || sx > static_cast<float>(w) + 12.0f ||
            sy < -12.0f || sy > static_cast<float>(h) + 12.0f)
            continue;

        ProjectedDot pd;
        pd.sx = sx;
        pd.sy = sy;
        pd.depth = depth;
        pd.z_local = pr.z();
        pd.frontness = nr.z();
        pd.radius = d.size * 1.75f * (kCamDist / depth) * radius_scale;
        pd.role = d.role;
        proj_buf_.push_back(pd);
    }

    // 4. Painter's algorithm: draw farthest dots first, closest dots on top
    std::sort(proj_buf_.begin(), proj_buf_.end(),
              [](const ProjectedDot& a, const ProjectedDot& b) {
                  return a.depth > b.depth;
              });

    p.setPen(Qt::NoPen);

    for (const ProjectedDot& pd : proj_buf_)
    {
        const float depth_cue = std::clamp((pd.z_local + 1.05f) * 0.48f, 0.0f, 1.0f);
        const float facing = std::clamp((pd.frontness + 0.25f) / 1.25f, 0.0f, 1.0f);

        QColor color;
        float r = pd.radius;
        bool draw_glow = false;

        switch (pd.role)
        {
        case DotRole::Accent:
            if (pd.frontness > -0.10f)
            {
                color = QColor(224, 247, 255, static_cast<int>(215 + 40 * depth_cue));
                r *= 1.15f;
                draw_glow = true;
            }
            else
            {
                color = QColor(59, 130, 246, static_cast<int>(45 + 40 * depth_cue));
                r *= 0.85f;
            }
            break;

        case DotRole::Feature:
            if (pd.frontness > -0.12f)
            {
                const int cr = static_cast<int>(80 + 130 * facing);
                const int cg = static_cast<int>(195 + 50 * facing);
                const int cb = 255;
                const int ca = static_cast<int>(145 + 105 * (0.5f * depth_cue + 0.5f * facing));
                color = QColor(cr, cg, cb, std::clamp(ca, 0, 255));
                draw_glow = (facing > 0.65f);
            }
            else
            {
                color = QColor(59, 130, 246, static_cast<int>(38 + 38 * depth_cue));
                r *= 0.78f;
            }
            break;

        case DotRole::Ear:
        {
            const int ca = static_cast<int>(55 + 135 * depth_cue);
            color = QColor(56, 189, 248, std::clamp(ca, 0, 255));
            r *= (0.78f + 0.22f * depth_cue);
            break;
        }

        case DotRole::Neck:
        {
            const int ca = static_cast<int>(35 + 110 * (0.6f * depth_cue + 0.4f * facing));
            color = QColor(59, 130, 246, std::clamp(ca, 0, 255));
            r *= (0.75f + 0.20f * depth_cue);
            break;
        }

        case DotRole::Shell:
        default:
            if (pd.frontness >= 0.0f)
            {
                const int cr = static_cast<int>(14 + 42 * facing);
                const int cg = static_cast<int>(148 + 52 * facing);
                const int cb = static_cast<int>(218 + 30 * depth_cue);
                const int ca = static_cast<int>(95 + 125 * (0.45f * depth_cue + 0.55f * facing));
                color = QColor(cr, cg, cb, std::clamp(ca, 0, 255));
            }
            else
            {
                // Translucent holographic rear cranium dots
                const int ca = static_cast<int>(32 + 52 * depth_cue);
                color = QColor(59, 130, 246, std::clamp(ca, 0, 255));
                r *= 0.76f;
            }
            break;
        }

        const QPointF center(pd.sx, pd.sy);
        if (draw_glow)
        {
            p.setBrush(QColor(6, 182, 212, 58));
            p.drawEllipse(center, r * 1.95f, r * 1.95f);
        }

        p.setBrush(color);
        p.drawEllipse(center, r, r);
    }
}

} // namespace pose_widget_impl
