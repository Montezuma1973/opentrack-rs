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
    enum class DotRole : unsigned char
    {
        Shell,
        Neck,
        Ear,
        Feature,
        Accent,
    };

    struct HeadDot
    {
        QVector3D pos;
        QVector3D normal;
        float size = 1.0f;
        DotRole role = DotRole::Shell;
    };

    struct ProjectedDot
    {
        float sx = 0.0f;
        float sy = 0.0f;
        float depth = 0.0f;
        float z_local = 0.0f;
        float frontness = 0.0f;
        float radius = 1.5f;
        DotRole role = DotRole::Shell;
    };

    void build_head_point_cloud();
    void resizeEvent(QResizeEvent *event) override;
    void paintEvent(QPaintEvent*) override;

    Pose_ R, T;
    std::vector<HeadDot> head_dots_;
    std::vector<ProjectedDot> proj_buf_;
};

} // namespace pose_widget_impl

using pose_widget = pose_widget_impl::pose_widget;
