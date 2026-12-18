/* Copyright (c) 2013, 2015 Stanislaw Halik <sthalik@misaki.pl>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 */

#pragma once

#include "api/plugin-api.hpp"
#include "compat/euler.hpp"

#include "export.hpp"

#include <QCheckBox>
#include <QImage>
#include <QVector3D>
#include <QWidget>

#include <vector>

namespace pose_widget_impl {

using namespace euler;

struct OTR_POSE_WIDGET_EXPORT pose_widget final : QWidget
{
public:
    explicit pose_widget(QWidget *parent = nullptr);
    void present(double xAngle, double yAngle, double zAngle, double x, double y, double z);
    QCheckBox mirror{"Mirror", this};

private:
    struct MeshVertex
    {
        float px, py, pz;
        float nx, ny, nz;
        float r, g, b;     // Linearized PBR baseColor RGB
        float roughness;
        float metallic;
        float ao;
    };

    struct XformedVertex
    {
        float sx, sy;
        float depth;
        float nx, ny, nz;
    };

    void load_baked_helmet_mesh();
    void resizeEvent(QResizeEvent *event) override;
    void paintEvent(QPaintEvent*) override;

    Pose_ R, T;
    std::vector<MeshVertex> vertices_;
    std::vector<XformedVertex> xform_buf_;
    std::vector<float> z_buffer_;
    QImage framebuffer_;
};

} // namespace pose_widget_impl

using pose_widget = pose_widget_impl::pose_widget;
