# Project Specification v5: 100% Native C++ OpenTrack Fork for Intel RealSense D455

## 1. Objective
Fork and modernize **OpenTrack** (`opentrack/opentrack`) as a **100% native C++20/Qt desktop application** on Windows 11 x64—eliminating Python, loopback UDP bridges, and legacy tracker clutter:
1. **Native C++ RealSense D455 Tracker Plugin (`tracker-realsense-d455`):** Replace OpenTrack's obsolete 2016 `tracker-realsense` plugin with a modern C++ module linked directly against **Intel RealSense SDK 2.0 (`librealsense2`)**, **ONNX Runtime**, and **OpenCV**, computing true metric 6DOF head pose directly inside OpenTrack's tracking thread.
2. **Modernized Dark-Mode Qt UI (`gui/` & `.qss`):** Restyle OpenTrack's legacy Win32/Qt interface using a modern dark-slate Qt Style Sheet (`.qss`), crisp vector icons, clean spacing, and simplified main-window chrome focused on the RealSense D455 while keeping OpenTrack's live 3D octopus preview, spline curve editor, and Accela filter intact.
3. **Streamlined Build & Per-Game Auto-Profile Suite:** Disable unused legacy tracker/protocol CMake targets so the build stays fast and lean, and ship pre-tuned per-game `.ini` profiles with OpenTrack's native executable-detection auto-switcher configured out of the box.

## 2. System Architecture (Single Native Process)
```
[Intel RealSense D455 (USB 3.2)]
   │  (848x480 Left IR/Color + Stereo Depth + BMI055 Accel)
   ▼
[opentrack.exe — Native C++ Process]
   ├── tracker-realsense-d455.dll (C++ / librealsense2 / ONNX Runtime / OpenCV)
   │     • Direct zero-copy frame acquisition + BMI055 gravity leveling
   │     • ONNX facial landmark inference + 3D metric stereo back-projection
   │     • Kabsch/SVD 3D rigid registration + cervical neck-pivot offset
   ├── filter-accela.dll (Native Accela smoothing)
   ├── opentrack-logic.dll (Spline curves, deadzones, global hotkeys, .exe watcher)
   ├── opentrack-user-interface.dll (Modernized Dark QSS Qt Widgets UI)
   └── proto-freetrack.dll / proto-simconnect.dll (Game output)
   ▼
[Active Simulator / Game] ◄── (Auto-switched via native .exe process detection)
```

## 3. Windows C++ Build Environment & Dependencies
1. **Compiler & Build Tools:**
   - **Visual Studio 2022 Build Tools** (MSVC v143 x64 C++20 compiler) + **CMake 3.25+** + **Ninja** (or MSBuild).
2. **Core SDKs & Libraries (via `vcpkg` or official SDK installers):**
   - **Intel RealSense SDK 2.0 (`librealsense2`):** Installed via Intel's official Windows SDK or `vcpkg install realsense2:x64-windows` (`realsense2.dll`, headers, and CMake config).
   - **Qt 5.15 / Qt 6 (matching upstream `opentrack` CMake target):** `QtCore`, `QtGui`, `QtWidgets`, `QtNetwork`, `QtSvg`.
   - **OpenCV 4.x (`core`, `imgproc`, `calib3d`):** Already required by OpenTrack's `tracker-neuralnet` / `tracker-pt`.
   - **ONNX Runtime (`onnxruntime.dll`):** Already supported by OpenTrack's `tracker-neuralnet` CMake module (`SDK_ONNXRUNTIME`), reused here for fast CPU/DirectML facial landmark inference.

## 4. CMake Pruning & Streamlining
Modify OpenTrack's `CMakeLists.txt` options so the compiled distribution is clean, fast to build, and focused on RealSense D455 + flight/racing sims:
- **Keep Enabled:**
  - `tracker-realsense-d455` (new native D455 plugin)
  - `filter-accela`, `filter-ewma`
  - `proto-freetrack` (TrackIR / FreeTrack 2.0 Enhanced), `proto-simconnect` (MSFS), `proto-vjoy`, `proto-udp`
- **Disable / Exclude from Build:**
  - Legacy `tracker-realsense` (2016 R2/R3 SDK), `tracker-hatire`, `tracker-hydra`, `tracker-kinect-face`, `tracker-rift-*`, `tracker-tobii`, `tracker-wii`, `tracker-aruco`, `tracker-easy`, `tracker-fusion`.

## 5. Native C++ Tracker Plugin (`tracker-realsense-d455`)
Create `tracker-realsense-d455/` following OpenTrack's `ITracker` / `ITrackerDialog` plugin interface (`api/plugin-api.hpp`):

### 5.1 Hardware & Stream Pipeline (`rs2::pipeline`)
1. **Resolution Lock (`Min-Z` Safety):**
   - Lock stream resolution to `848x480` (never `1280x720`, which increases D455 `Min-Z` to ~52 cm and causes zero-depth dropouts when leaning forward). At `848x480`, `Min-Z` is ~35 cm.
2. **Dual Stream Modes (Configurable in Plugin Settings Dialog):**
   - **Left Infrared Mode (Default — Dark-Room & 90 FPS):**
     - Enable `RS2_STREAM_INFRARED` (index `1`, `RS2_FORMAT_Y8`) and `RS2_STREAM_DEPTH` (`RS2_FORMAT_Z16`) at `848x480` @ `90 fps`.
     - Left IR shares the exact optical centerline and intrinsics with Depth on the D455—eliminating `rs2::align` overhead.
     - Expose UI controls for **IR Emitter (`On`/`Off`)** and **Laser Power (`0–360 mW`, default `150 mW`)** via `rs2::depth_sensor::set_option(RS2_OPTION_LASER_POWER, ...)` so facial features stay crisp without dot-pattern saturation.
   - **RGB Color Mode (Lit-Room & 60 FPS):**
     - Enable `RS2_STREAM_COLOR` (`RS2_FORMAT_BGR8`) and `RS2_STREAM_DEPTH` (`RS2_FORMAT_Z16`) at `848x480` @ **`60 fps`** (strictly capped at 60 fps, as the D455 RGB sensor does not support 90 fps), aligned via `rs2::align(RS2_STREAM_COLOR)`.
3. **BMI055 IMU Gravity Auto-Leveling:**
   - Enable `RS2_STREAM_ACCEL` (`100 Hz`) during initialization / calibration to sample the gravity vector $\vec{g}$ and compute the camera's physical mounting pitch and roll angles, rotating all deprojected 3D coordinates into a true world-horizontal frame.
4. **Deterministic RAII Lifecycle:**
   - Manage `rs2::pipeline` inside an RAII wrapper class so clicking **Stop** in OpenTrack or closing the application guarantees `pipe.stop()` executes on the worker thread without leaving the D455 USB interface locked.

### 5.2 6DOF Metric Pose Solver (C++ / ONNX Runtime / OpenCV)
1. **Bundled ONNX Facial Landmark Model:**
   - Bundle a lightweight ONNX facial landmark model (e.g., MediaPipe FaceMesh / PFLD / 68-point or 478-point ONNX model placed in `contrib/realsense-d455/`) executed via `Ort::Session` with pre-allocated input/output tensors (zero per-frame heap allocations).
2. **Strictly Rigid Craniofacial Landmarks:**
   - Extract ONLY rigid upper-face landmarks unaffected by jaw/mouth movement (speaking on comms or smiling): nose tip, nose bridge, glabella, inner/outer eye corners, and upper temples.
   - **Exclude** chin and mouth landmarks.
3. **3D Metric Deprojection & Outlier Filtering:**
   - Sample the median of valid non-zero depth values (`0.25f <= d <= 1.50f` meters) in a `5x5` pixel patch around each rigid landmark `(u, v)`. Require at least 6 valid landmarks.
   - Back-project `(u, v, d)` to metric 3D coordinates `(X, Y, Z)` in **centimeters** via `rs2_deproject_pixel_to_point(&intrinsics, point_3d, pixel, d)` multiplied by `100.0f`, then rotate by the IMU gravity-leveling matrix.
4. **3D-to-3D Rigid Registration (Kabsch / `cv::SVD`) + Neck-Pivot Compensation:**
   - Store the calibrated neutral 3D landmark template $P_0$ (triggered automatically over the first 30 valid frames on **Start**, and on-demand via OpenTrack's native **Center** hotkey).
   - On each live frame $P_t$, compute the optimal 3D rotation matrix $R$ via `cv::SVD` ($\det(R) = +1$), extract `(yaw, pitch, roll)` in degrees, and subtract cervical neck-pivot arc translation (`neck_offset_cm`, configurable `6.0–15.0 cm`, default `10.0 cm`):
     $$\vec{t}_{\text{cm}} = (\vec{c}_t - \vec{c}_0) - (R \vec{p}_{\text{neck}} - \vec{p}_{\text{neck}})$$
5. **Spike & Pilot-Away Guards:**
   - Reject single-frame jumps `> 15.0 cm` or `> 25.0 deg`.
   - Hold the last valid pose on brief tracking drops (e.g., checking six past `±65°`) and smoothly decay toward neutral only after `1.5 seconds` of continuous loss or when Z-depth exceeds `120 cm` (standing up from the desk).
6. **Live Preview Widget (`cv::Mat` -> `QImage`):**
   - Render the live IR/Color camera feed with 3D landmark dots, depth status, and FPS directly inside OpenTrack's main video preview box (`opentrack::preview`).

## 6. Modernizing OpenTrack's UI (`gui/` & `.qss`)
Upgrade OpenTrack's visual appearance natively in C++/Qt without breaking upstream window/dialog functionality:
1. **Modern Dark-Slate Qt Style Sheet (`gui/styles/modern-dark.qss`):**
   - Apply an application-wide `.qss` theme and dark `QPalette` on startup (`#0F1117` primary canvas, `#181B24` elevated group panels, `#252A37` subtle borders, `#3B82F6` / `#06B6D4` interactive accents, `#F1F5F9` high-contrast text, crisp `Segoe UI` / `Segoe UI Variable` typography).
   - Style `QPushButton` (pill/rounded primary **Start** / **Stop** buttons with distinct emerald/crimson states), `QComboBox`, `QSlider`, `QTabWidget`, `QCheckBox`, and `QGroupBox` with modern padding, hover transitions, and flat vector SVG icons (`QtSvg`).
2. **Streamlined Main Window (`gui/main-window.ui` & `main-window.cpp`):**
   - Default the Input tracker dropdown to **Intel RealSense D455**.
   - Clean up clutter in the main window layout: highlight the active game profile badge, quick-access **D455 Settings** button, **Mapping (Curves)** button, **Filter (Accela)** button, and **Options** button with generous spacing.
   - Ensure the spline mapping graph widget (`spline-widget/`) renders with high-DPI anti-aliasing (`QPainter::Antialiasing`), dark grid lines, and glowing cyan/blue response curves.

## 7. Automatic Per-Game Profile Tuning & Presets
Leverage and enhance OpenTrack's native `.ini` profile & process-detection engine (`logic/runtime-libraries.cpp` / `options/`):
1. **Pre-Built Per-Game `.ini` Profiles (`contrib/profiles/`):**
   Ship ready-to-use `.ini` profiles pre-configured with `tracker-realsense-d455`, `filter-accela`, `proto-freetrack`, and **True Metric 1:1 Translation** (`1 cm physical = 1 cm cockpit` on X, Y, Z) alongside game-specific rotation curves:
   - `Default - 1to1 Cockpit.ini`: Balanced rotation curves + strict 1:1 metric X/Y/Z translation.
   - `DCS World - Combat Flight.ini`: High rear-hemisphere yaw gain for checking six, tight center deadzone for gunnery/HUD precision, 1:1 cockpit lean.
   - `MSFS 2024 - Civil Aviation.ini`: Smooth, slightly higher Accela damping for steady instrument scanning and clicking cockpit switches.
   - `Star Citizen - Space 6DOF.ini`: Extended pitch-up/down curves for vertical space combat + full 6DOF strafe/lean.
   - `Sim Racing - Horizon Lock.ini`: Clamped roll/Z-translation with subtle apex-look yaw curves.
2. **Pre-Wired Executable Auto-Switching:**
   - Pre-populate OpenTrack's native **Game Detection** table (`opentrack.ini`) so launching `DCS.exe`, `FlightSimulator2024.exe`, `FlightSimulator.exe`, `StarCitizen.exe`, `iRacingSim64DX11.exe`, or `AC2-Win64-Shipping.exe` automatically loads its matching `.ini` profile on the fly and reverts to `Default - 1to1 Cockpit.ini` when the game closes.
   - Surface an **Active Game Profile** indicator pill on the main window so you can see at a glance which game profile is active and open its curve editor in one click.

## 8. Deliverables & Build Verification
1. **Repository & Build Output:**
   - Clean CMake build directory producing a self-contained portable Windows folder (`install/`) containing `opentrack.exe`, `opentrack-tracker-realsense-d455.dll`, `realsense2.dll`, `onnxruntime.dll`, bundled ONNX landmark model, `modern-dark.qss`, and pre-populated `profiles/*.ini`.
2. **Verification Steps:**
   - Build cleanly with zero errors under MSVC x64 Release mode.
   - Launch `opentrack.exe` with the D455 connected: verify the modern dark UI renders cleanly, the video preview displays live 848×480 Left IR/Depth tracking at `>= 60–90 FPS`, the 3D octopus responds smoothly with 1:1 metric translation and neck-pivot compensation, per-game `.ini` switching triggers when matching a test executable, and clicking **Stop** releases the D455 USB handle cleanly.