#include "options/slider.hpp"
#include "options/metatype.hpp"

#include <QCoreApplication>
#include <QDir>
#include <QList>
#include <QPointF>
#include <QSettings>
#include <QString>
#include <QVariant>

#include <cstdio>

namespace {

using Points = QList<QPointF>;

struct ProfileSpec
{
    QString filename;
    Points x_pts;
    Points y_pts;
    Points z_pts;
    Points yaw_pts;
    Points pitch_pts;
    Points roll_pts;
    double rot_sens;
    double pos_sens;
    double rot_dz;
    double pos_dz;
};

void write_spline(QSettings& s, const QString& group, const Points& pts)
{
    s.beginGroup(group);
    s.setValue(QStringLiteral("points"), QVariant::fromValue(pts));
    s.endGroup();
}

void write_profile(const QString& out_dir, const ProfileSpec& p)
{
    const QString path = QDir(out_dir).filePath(p.filename);
    QFile::remove(path);

    QSettings s(path, QSettings::IniFormat);

    // Modules: Native RealSense D455 + Accela + FreeTrack 2.0
    s.beginGroup(QStringLiteral("modules"));
    s.setValue(QStringLiteral("tracker-dll"), QStringLiteral("realsense-d455"));
    s.setValue(QStringLiteral("filter-dll"), QStringLiteral("accela"));
    s.setValue(QStringLiteral("protocol-dll"), QStringLiteral("freetrack"));
    s.endGroup();

    // RealSense D455 default sensor settings
    s.beginGroup(QStringLiteral("realsense-d455-tracker"));
    s.setValue(QStringLiteral("tracking-mode"), 1);        // TrackClip Pro LED Tracking (90 FPS Stereo IR)
    s.setValue(QStringLiteral("stream-mode"), 0);          // Left IR 848x480 @ 90 FPS
    s.setValue(QStringLiteral("ir-emitter-enabled"), true);
    s.setValue(QStringLiteral("laser-power-mw"), 150);
    s.setValue(QStringLiteral("neck-offset-cm"), 10.0);
    s.setValue(QStringLiteral("imu-leveling-enabled"), true);
    s.setValue(QStringLiteral("onnx-threads"), 2);
    s.setValue(QStringLiteral("show-landmarks"), true);
    s.setValue(QStringLiteral("adaptive-filter-enabled"), true);
    s.setValue(QStringLiteral("smoothing-strength"), 60);
    s.endGroup();

    // Accela filter settings (exact slider_value binary encoding)
    s.beginGroup(QStringLiteral("accela-sliders"));
    s.setValue(QStringLiteral("rotation-sensitivity"),
               QVariant::fromValue(options::slider_value(p.rot_sens, 0.05, 2.5)));
    s.setValue(QStringLiteral("translation-sensitivity"),
               QVariant::fromValue(options::slider_value(p.pos_sens, 0.05, 1.5)));
    s.setValue(QStringLiteral("rotation-deadzone"),
               QVariant::fromValue(options::slider_value(p.rot_dz, 0.0, 0.2)));
    s.setValue(QStringLiteral("translation-deadzone"),
               QVariant::fromValue(options::slider_value(p.pos_dz, 0.0, 1.0)));
    s.endGroup();

    // Axis limits (cm for translation, deg for rotation)
    s.beginGroup(QStringLiteral("opentrack-mappings"));
    s.setValue(QStringLiteral("x-max-value"), 30);
    s.setValue(QStringLiteral("x-max-output-value"), -75);
    s.setValue(QStringLiteral("y-max-value"), 30);
    s.setValue(QStringLiteral("y-max-output-value"), -75);
    s.setValue(QStringLiteral("z-max-value"), 30);
    s.setValue(QStringLiteral("z-max-output-value"), -75);
    s.setValue(QStringLiteral("yaw-max-value"), 60);
    s.setValue(QStringLiteral("yaw-max-output-value"), -180);
    s.setValue(QStringLiteral("pitch-max-value"), 45);
    s.setValue(QStringLiteral("pitch-max-output-value"), -90);
    s.setValue(QStringLiteral("roll-max-value"), 45);
    s.setValue(QStringLiteral("roll-max-output-value"), -90);
    s.endGroup();

    // Centering and system tray minimize enabled by default
    s.beginGroup(QStringLiteral("opentrack-ui"));
    s.setValue(QStringLiteral("center-at-startup"), true);
    s.setValue(QStringLiteral("centering-mode"), 3); // center_roll_compensated
    s.setValue(QStringLiteral("apply-mapping-curves"), true);
    s.setValue(QStringLiteral("use-system-tray"), true);
    s.setValue(QStringLiteral("keycode-center"), QStringLiteral("Ctrl+Alt+F12"));
    s.endGroup();

    // Splines
    write_spline(s, QStringLiteral("spline-X"), p.x_pts);
    write_spline(s, QStringLiteral("spline-Y"), p.y_pts);
    write_spline(s, QStringLiteral("spline-Z"), p.z_pts);
    write_spline(s, QStringLiteral("spline-yaw"), p.yaw_pts);
    write_spline(s, QStringLiteral("spline-pitch"), p.pitch_pts);
    write_spline(s, QStringLiteral("spline-roll"), p.roll_pts);

    s.sync();
    std::printf("Generated profile: %s\n", qPrintable(path));
}

void write_global_opentrack_ini(const QString& out_dir)
{
    const QString path = QDir(out_dir).filePath(QStringLiteral("opentrack.ini"));
    QFile::remove(path);

    QSettings s(path, QSettings::IniFormat);
    s.setValue(QStringLiteral("settings-filename"), QStringLiteral("Default - 1to1 Cockpit.ini"));
    s.setValue(QStringLiteral("executable-detector-enabled"), true);
    s.setValue(QStringLiteral("executable-detector-initialized"), true);

    const QChar RS(char(0x1e));
    const QChar US(char(0x1f));

    struct Binding { const char* exe; const char* profile; };
    static constexpr Binding bindings[] = {
        { "DCS.exe",                 "DCS World - Combat Flight.ini" },
        { "FlightSimulator2024.exe", "MSFS 2024 - Civil Aviation.ini" },
        { "FlightSimulator.exe",     "MSFS 2024 - Civil Aviation.ini" },
        { "StarCitizen.exe",         "Star Citizen - Space 6DOF.ini" },
        { "iRacingSim64DX11.exe",    "Sim Racing - Horizon Lock.ini" },
        { "AC2-Win64-Shipping.exe",  "Sim Racing - Horizon Lock.ini" },
    };

    QString encoded;
    for (const auto& b : bindings)
        encoded += RS + QString::fromLatin1(b.exe) + US + QString::fromLatin1(b.profile);

    s.setValue(QStringLiteral("executable-list"), encoded);
    s.sync();
    std::printf("Generated global config: %s\n", qPrintable(path));
}

} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);

    const QString out_dir = (argc >= 2) ? QString::fromLocal8Bit(argv[1]) : QDir::currentPath();
    QDir().mkpath(out_dir);

    const Points one_to_one_cm { {0, 0}, {30, 30} };

    const ProfileSpec profiles[] = {
        {
            QStringLiteral("Default - 1to1 Cockpit.ini"),
            one_to_one_cm,
            one_to_one_cm,
            one_to_one_cm,
            { {0, 0}, {1.5, 0}, {15, 35}, {30, 90}, {45, 180} },
            { {0, 0}, {1.5, 0}, {15, 30}, {35, 90} },
            { {0, 0}, {3.0, 0}, {20, 20}, {45, 45} },
            1.6, 1.1, 0.12, 0.25
        },
        {
            QStringLiteral("DCS World - Combat Flight.ini"),
            one_to_one_cm,
            one_to_one_cm,
            one_to_one_cm,
            { {0, 0}, {2.5, 0}, {12, 24}, {25, 75}, {38, 155}, {44, 180} },
            { {0, 0}, {2.0, 0}, {12, 22}, {28, 72}, {38, 90} },
            { {0, 0}, {4.0, 0}, {20, 18}, {40, 35} },
            1.4, 1.0, 0.12, 0.22
        },
        {
            QStringLiteral("MSFS 2024 - Civil Aviation.ini"),
            one_to_one_cm,
            one_to_one_cm,
            one_to_one_cm,
            { {0, 0}, {2.0, 0}, {18, 32}, {35, 85}, {50, 150} },
            { {0, 0}, {2.0, 0}, {18, 30}, {38, 80} },
            { {0, 0}, {4.0, 0}, {25, 18}, {45, 30} },
            2.0, 1.3, 0.15, 0.30
        },
        {
            QStringLiteral("Star Citizen - Space 6DOF.ini"),
            one_to_one_cm,
            one_to_one_cm,
            one_to_one_cm,
            { {0, 0}, {1.5, 0}, {15, 38}, {30, 105}, {42, 180} },
            { {0, 0}, {1.5, 0}, {12, 32}, {24, 72}, {32, 90} },
            { {0, 0}, {2.5, 0}, {20, 25}, {45, 60} },
            1.3, 0.95, 0.10, 0.20
        },
        {
            QStringLiteral("Sim Racing - Horizon Lock.ini"),
            { {0, 0}, {2.0, 0}, {20, 20}, {30, 30} },
            { {0, 0}, {2.0, 0}, {20, 20}, {30, 30} },
            { {0, 0}, {3.0, 0}, {15, 5}, {30, 6} },
            { {0, 0}, {2.0, 0}, {18, 26}, {35, 60}, {50, 85} },
            { {0, 0}, {3.0, 0}, {20, 18}, {40, 35} },
            { {0, 0}, {10.0, 0}, {30, 2}, {45, 3} },
            1.8, 1.25, 0.14, 0.28
        },
    };

    for (const auto& p : profiles)
        write_profile(out_dir, p);

    write_global_opentrack_ini(out_dir);
    return 0;
}
