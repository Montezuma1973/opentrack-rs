/* Copyright (c) 2013, 2015 Stanislaw Halik <sthalik@misaki.pl>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 */

#include "pose-widget.hpp"
#include "pilot_helmet_mesh.hpp"
#include "compat/check-visible.hpp"
#include "compat/math.hpp"

#include <QPainter>
#include <QQuaternion>
#include <QRadialGradient>
#include <QtEvents>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace pose_widget_impl {

namespace {

inline float srgb_to_linear(float c) noexcept
{
    return c * c;
}

inline uint8_t linear_to_srgb_u8(float c) noexcept
{
    // Filmic-ish soft shoulder + fast gamma 1/2.0 -> crisp non-clipped highlights
    const float mapped = c / (1.0f + 0.28f * c);
    const float srgb = std::sqrt(std::clamp(mapped, 0.0f, 1.0f));
    return static_cast<uint8_t>(std::clamp(srgb * 255.0f + 0.5f, 0.0f, 255.0f));
}

inline float edge_fn(float ax, float ay, float bx, float by, float cx, float cy) noexcept
{
    return (cx - ax) * (by - ay) - (cy - ay) * (bx - ax);
}

} // namespace

pose_widget::pose_widget(QWidget* parent) : QWidget(parent)
{
    load_baked_helmet_mesh();
    mirror.setFocusPolicy(Qt::NoFocus);
    mirror.setChecked(true);
    connect(&mirror, &QCheckBox::toggled, this, [this](bool) { update(); });
}

void pose_widget::load_baked_helmet_mesh()
{
    vertices_.clear();
    vertices_.reserve(kBakedHelmetVertexCount);

    constexpr float kInv255 = 1.0f / 255.0f;
    for (std::size_t i = 0; i < kBakedHelmetVertexCount; ++i)
    {
        const BakedHelmetVertex& src = kBakedHelmetVertices[i];
        MeshVertex v;
        v.px = static_cast<float>(src.px) * kBakedPosScale;
        v.py = static_cast<float>(src.py) * kBakedPosScale;
        v.pz = static_cast<float>(src.pz) * kBakedPosScale;

        float nx = static_cast<float>(src.nx) * kBakedNormScale;
        float ny = static_cast<float>(src.ny) * kBakedNormScale;
        float nz = static_cast<float>(src.nz) * kBakedNormScale;
        const float nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nlen > 1e-6f)
        {
            const float inv = 1.0f / nlen;
            nx *= inv;
            ny *= inv;
            nz *= inv;
        }
        else
        {
            nx = 0.0f; ny = 0.0f; nz = 1.0f;
        }
        v.nx = nx;
        v.ny = ny;
        v.nz = nz;

        v.r = srgb_to_linear(static_cast<float>(src.r) * kInv255);
        v.g = srgb_to_linear(static_cast<float>(src.g) * kInv255);
        v.b = srgb_to_linear(static_cast<float>(src.b) * kInv255);
        v.roughness = static_cast<float>(src.roughness) * kInv255;
        v.metallic = static_cast<float>(src.metallic) * kInv255;
        v.ao = static_cast<float>(src.ao) * kInv255;
        vertices_.push_back(v);
    }

    xform_buf_.resize(vertices_.size());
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
    constexpr float kCamDist = 5.2f;

    auto [ yaw, pitch, roll ] = R;
    auto [ x, y, z ] = T;

    const int w = width();
    const int h = height();
    if (w <= 2 || h <= 2)
        return;

    // 1. Dark-slate card background with subtle studio radial glow & crosshair axes
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);

    p.fillRect(rect(), QColor(0x14, 0x18, 0x21));
    {
        QRadialGradient glow(QPointF(0.5 * w, 0.5 * h), static_cast<qreal>(std::min(w, h)) * 0.60);
        glow.setColorAt(0.0, QColor(56, 86, 128, 38));
        glow.setColorAt(0.58, QColor(30, 44, 68, 16));
        glow.setColorAt(1.0, QColor(20, 24, 33, 0));
        p.fillRect(rect(), glow);

        p.setPen(QPen(QColor(0x25, 0x2A, 0x37), 1, Qt::SolidLine));
        p.drawLine(w / 2, 0, w / 2, h);
        p.drawLine(0, h / 2, w, h / 2);
        p.drawRect(0, 0, w - 1, h - 1);
    }

    // 2. Match exact OpenTrack 6DOF pose conventions & Mirror checkbox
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
    const QMatrix3x3 rot = q.toRotationMatrix();
    const float m00 = rot(0, 0), m01 = rot(0, 1), m02 = rot(0, 2);
    const float m10 = rot(1, 0), m11 = rot(1, 1), m12 = rot(1, 2);
    const float m20 = rot(2, 0), m21 = rot(2, 1), m22 = rot(2, 2);

    // 3. Supersampled (up to 2x) software framebuffer for silky anti-aliased solid edges
    const int rw = std::clamp(w * 2, 160, 640);
    const int rh = std::clamp(h * 2, 120, 520);
    if (framebuffer_.width() != rw || framebuffer_.height() != rh)
    {
        framebuffer_ = QImage(rw, rh, QImage::Format_ARGB32_Premultiplied);
        z_buffer_.resize(static_cast<size_t>(rw * rh));
    }
    framebuffer_.fill(Qt::transparent);
    std::fill(z_buffer_.begin(), z_buffer_.end(), 1e9f);

    const float cx = 0.5f * static_cast<float>(rw);
    const float cy = 0.5f * static_cast<float>(rh);
    const float min_dim = static_cast<float>(std::min(rw, rh));
    const float base_scale = min_dim * 0.37f;

    const float tx = static_cast<float>(x) / XYZmax * 1.15f;
    const float ty = static_cast<float>(y) / XYZmax * 1.15f;
    const float tz = -static_cast<float>(z) / XYZmax * 1.05f;

    // 4. Transform all vertices once
    const std::size_t n_verts = vertices_.size();
    for (std::size_t i = 0; i < n_verts; ++i)
    {
        const MeshVertex& v = vertices_[i];
        const float rx = m00 * v.px + m01 * v.py + m02 * v.pz;
        const float ry = m10 * v.px + m11 * v.py + m12 * v.pz;
        const float rz = m20 * v.px + m21 * v.py + m22 * v.pz;

        const float depth = std::max(1.20f, kCamDist - (rz + tz));
        const float persp = (kCamDist * base_scale) / depth;

        XformedVertex& xf = xform_buf_[i];
        xf.sx = cx + (rx + tx) * persp;
        xf.sy = cy + (ry + ty) * persp;
        xf.depth = depth;
        xf.nx = m00 * v.nx + m01 * v.ny + m02 * v.nz;
        xf.ny = m10 * v.nx + m11 * v.ny + m12 * v.nz;
        xf.nz = m20 * v.nx + m21 * v.ny + m22 * v.nz;
    }

    // 5. Three-point studio PBR lighting (in viewer space: +X right, +Y down, +Z toward viewer)
    // Key light: crisp softbox upper-front-left
    constexpr float klx = -0.367f, kly = -0.453f, klz = 0.812f;
    // Fill light: cool ambient fill from right
    constexpr float flx =  0.715f, fly = -0.100f, flz = 0.692f;
    // Halfway vector for key specular (key + view(0,0,1), normalized)
    constexpr float hkx = -0.193f, hky = -0.238f, hkz = 0.952f;
    // Secondary overhead visor reflection strip halfway vector
    constexpr float htx =  0.220f, hty = -0.480f, htz = 0.849f;

    uint32_t* fb_bits = reinterpret_cast<uint32_t*>(framebuffer_.bits());
    const int fb_stride = framebuffer_.bytesPerLine() / 4;

    // 6. Pixel-exact Z-buffered barycentric PBR triangle rasterizer (double-sided for thin straps/rims)
    for (std::size_t t = 0; t < kBakedHelmetTriCount; ++t)
    {
        const uint16_t i0 = kBakedHelmetIndices[t * 3 + 0];
        const uint16_t i1 = kBakedHelmetIndices[t * 3 + 1];
        const uint16_t i2 = kBakedHelmetIndices[t * 3 + 2];

        const XformedVertex& a = xform_buf_[i0];
        const XformedVertex& b = xform_buf_[i1];
        const XformedVertex& c = xform_buf_[i2];

        const float area = edge_fn(a.sx, a.sy, b.sx, b.sy, c.sx, c.sy);
        if (std::fabs(area) < 0.05f)
            continue;

        const float min_xf = std::min({ a.sx, b.sx, c.sx });
        const float max_xf = std::max({ a.sx, b.sx, c.sx });
        const float min_yf = std::min({ a.sy, b.sy, c.sy });
        const float max_yf = std::max({ a.sy, b.sy, c.sy });

        const int x0 = std::max(0, static_cast<int>(std::floor(min_xf)));
        const int x1 = std::min(rw - 1, static_cast<int>(std::ceil(max_xf)));
        const int y0 = std::max(0, static_cast<int>(std::floor(min_yf)));
        const int y1 = std::min(rh - 1, static_cast<int>(std::ceil(max_yf)));
        if (x0 > x1 || y0 > y1)
            continue;

        const MeshVertex& va = vertices_[i0];
        const MeshVertex& vb = vertices_[i1];
        const MeshVertex& vc = vertices_[i2];

        const float inv_area = 1.0f / area;
        const bool flipped = (area < 0.0f);

        for (int py = y0; py <= y1; ++py)
        {
            const float fy = static_cast<float>(py) + 0.5f;
            float* z_row = &z_buffer_[static_cast<size_t>(py * rw)];
            uint32_t* px_row = fb_bits + py * fb_stride;

            for (int px = x0; px <= x1; ++px)
            {
                const float fx = static_cast<float>(px) + 0.5f;

                float w0 = edge_fn(b.sx, b.sy, c.sx, c.sy, fx, fy) * inv_area;
                if (w0 < -1e-4f) continue;
                float w1 = edge_fn(c.sx, c.sy, a.sx, a.sy, fx, fy) * inv_area;
                if (w1 < -1e-4f) continue;
                float w2 = 1.0f - w0 - w1;
                if (w2 < -1e-4f) continue;

                const float z_px = w0 * a.depth + w1 * b.depth + w2 * c.depth;
                if (z_px >= z_row[px])
                    continue;
                z_row[px] = z_px;

                // Interpolate normal per pixel (smooth Phong shading)
                float nx = w0 * a.nx + w1 * b.nx + w2 * c.nx;
                float ny = w0 * a.ny + w1 * b.ny + w2 * c.ny;
                float nz = w0 * a.nz + w1 * b.nz + w2 * c.nz;
                const float nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen > 1e-6f)
                {
                    const float inv_n = (flipped && nz < 0.0f ? -1.0f : 1.0f) / nlen;
                    nx *= inv_n;
                    ny *= inv_n;
                    nz *= inv_n;
                }
                if (nz < 0.0f)
                {
                    nx = -nx; ny = -ny; nz = -nz;
                }

                // Interpolate original GLB PBR material parameters
                const float ar = w0 * va.r + w1 * vb.r + w2 * vc.r;
                const float ag = w0 * va.g + w1 * vb.g + w2 * vc.g;
                const float ab = w0 * va.b + w1 * vb.b + w2 * vc.b;
                const float rough = w0 * va.roughness + w1 * vb.roughness + w2 * vc.roughness;
                const float metal = w0 * va.metallic + w1 * vb.metallic + w2 * vc.metallic;
                const float ao = w0 * va.ao + w1 * vb.ao + w2 * vc.ao;

                const float ndotl_k = std::max(0.0f, nx * klx + ny * kly + nz * klz);
                const float ndotl_f = std::max(0.0f, nx * flx + ny * fly + nz * flz);
                const float ndotv = std::clamp(nz, 0.0f, 1.0f);
                const float fresnel = std::pow(1.0f - ndotv, 4.0f);
                const float rim = std::pow(1.0f - ndotv, 2.6f);

                // Hemisphere studio ambient (slightly brighter overhead, darker underneath)
                const float hemi = 0.22f + 0.16f * std::clamp(-ny * 0.5f + 0.5f, 0.0f, 1.0f);
                const float diff_scale = (1.0f - 0.85f * metal);

                // Key + Fill + Hemisphere ambient diffuse irradiance (preserves true GLB hues!)
                const float ir_r = (hemi * 0.92f + 1.18f * ndotl_k + 0.34f * ndotl_f) * ao;
                const float ir_g = (hemi * 0.96f + 1.15f * ndotl_k + 0.38f * ndotl_f) * ao;
                const float ir_b = (hemi * 1.04f + 1.10f * ndotl_k + 0.46f * ndotl_f) * ao;

                // PBR Specular (sharp glossy reflections on smoked visor & metallic hardware)
                const float gloss = 1.0f - rough;
                const float shininess = 6.0f + 92.0f * gloss * gloss;
                const float ndoth_k = std::max(0.0f, nx * hkx + ny * hky + nz * hkz);
                const float ndoth_t = std::max(0.0f, nx * htx + ny * hty + nz * htz);
                const float spec_k = std::pow(ndoth_k, shininess) * (0.14f + 1.35f * gloss * gloss);
                const float spec_t = std::pow(ndoth_t, shininess * 0.65f) * (0.06f + 0.50f * gloss * gloss);
                const float spec_env = (0.05f + 0.32f * gloss * gloss) * fresnel * ao;

                const float f0_r = 0.045f * (1.0f - metal) + ar * metal;
                const float f0_g = 0.045f * (1.0f - metal) + ag * metal;
                const float f0_b = 0.045f * (1.0f - metal) + ab * metal;

                const float sr = (f0_r + (1.0f - f0_r) * fresnel * 0.65f) * (spec_k * 1.05f + spec_t * 0.85f) + spec_env * 0.80f;
                const float sg = (f0_g + (1.0f - f0_g) * fresnel * 0.65f) * (spec_k * 1.03f + spec_t * 0.95f) + spec_env * 0.92f;
                const float sb = (f0_b + (1.0f - f0_b) * fresnel * 0.65f) * (spec_k * 1.00f + spec_t * 1.10f) + spec_env * 1.10f;

                // Subtle cool studio edge rim so dark helmet/visor pops cleanly against #141821 card
                const float rim_r = 0.08f * rim * ao;
                const float rim_g = 0.14f * rim * ao;
                const float rim_b = 0.22f * rim * ao;

                const uint8_t cr = linear_to_srgb_u8(ar * diff_scale * ir_r + sr + rim_r);
                const uint8_t cg = linear_to_srgb_u8(ag * diff_scale * ir_g + sg + rim_g);
                const uint8_t cb = linear_to_srgb_u8(ab * diff_scale * ir_b + sb + rim_b);

                px_row[px] = 0xFF000000u | (static_cast<uint32_t>(cr) << 16) |
                             (static_cast<uint32_t>(cg) << 8) | static_cast<uint32_t>(cb);
            }
        }
    }

    p.drawImage(rect(), framebuffer_);
}

} // namespace pose_widget_impl
