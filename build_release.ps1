$ErrorActionPreference = "Stop"

$Root = "C:\dev\opentrack-rs"
$BuildDir = Join-Path $Root "build"
$InstallDir = Join-Path $Root "install"

$VsRoot = "C:\Program Files\Microsoft Visual Studio\18\Community"
$VcVars = Join-Path $VsRoot "VC\Auxiliary\Build\vcvars64.bat"
$CmakeExe = Join-Path $VsRoot "Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
$NinjaExe = Join-Path $VsRoot "Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja\ninja.exe"

$QtDir = "C:/dev/opentrack-rs/_deps/qt/6.8.3/msvc2022_64/lib/cmake/Qt6"
$QtBin = "C:\dev\opentrack-rs\_deps\qt\6.8.3\msvc2022_64\bin"
$OpenCvDir = "C:/dev/opentrack-rs/_deps/opencv/opencv/build/x64/vc16/lib"
$OrtDir = "C:/dev/opentrack-rs/_deps/onnxruntime"
$Rs2Dir = "C:/Users/andre/OneDrive/Documents/RealSense SDK 2.0"

# Import MSVC x64 environment variables into current PowerShell session
$envDump = cmd.exe /c "`"$VcVars`" >nul 2>&1 && set"
foreach ($line in $envDump) {
    if ($line -match "^([^=]+)=(.*)$") {
        Set-Item -Path "Env:$($matches[1])" -Value $matches[2]
    }
}

$env:PATH = "$QtBin;$env:PATH"

Write-Host "=== Configuring OpenTrack RealSense D455 (Release x64) ==="
& $CmakeExe -S $Root -B $BuildDir -G Ninja `
    -U "RealSense2*" -U "OpenCV*" `
    "-DCMAKE_MAKE_PROGRAM=$NinjaExe" `
    "-DCMAKE_BUILD_TYPE=Release" `
    "-DCMAKE_INSTALL_PREFIX=$InstallDir" `
    "-DOPENTRACK_STREAMLINED_D455_BUILD=ON" `
    "-DQt6_DIR=$QtDir" `
    "-DOpenCV_DIR=$OpenCvDir" `
    "-DONNXRuntime_DIR=$OrtDir" `
    "-DSDK_REALSENSE2=$Rs2Dir"
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed!" }

Write-Host "=== Building all targets (Release) ==="
& $CmakeExe --build $BuildDir --parallel
if ($LASTEXITCODE -ne 0) { throw "Build failed!" }

Write-Host "=== Generating Qt 6 binary-compatible per-game .ini profiles ==="
$GenExe = Join-Path $BuildDir "contrib\profiles\opentrack-gen-profiles.exe"
if (-not (Test-Path $GenExe)) { throw "Missing profile generator: $GenExe" }
$env:PATH = "$BuildDir\options;$BuildDir\compat;$BuildDir\api;$QtBin;$env:PATH"
& $GenExe (Join-Path $Root "contrib\profiles")
if ($LASTEXITCODE -ne 0) { throw "Profile generation failed!" }

Write-Host "=== Re-configuring install manifest for generated profiles & installing ==="
& $CmakeExe $BuildDir
if ($LASTEXITCODE -ne 0) { throw "CMake reconfigure failed!" }

& $CmakeExe --install $BuildDir
if ($LASTEXITCODE -ne 0) { throw "CMake install failed!" }

# Ensure Visual C++ Runtime DLLs & Qt runtime plugins are complete
Write-Host "=== Verifying portable install/ layout ==="
Get-ChildItem $InstallDir -Depth 2 | Select-Object FullName
Write-Host "=== BUILD & INSTALL SUCCEEDED ==="
