param(
    [string]$QtRoot='C:\Qt\6.11.0\msvc2022_64',
    [string]$OpenCvRoot='D:\Environments\opencv-4.12.0',
    [string]$VisualStudioRoot='C:\Program Files\Microsoft Visual Studio\18\Community',
    [switch]$CompileRelay
)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
. (Join-Path $VisualStudioRoot 'Common7\Tools\Launch-VsDevShell.ps1') -Arch amd64 -HostArch amd64 -SkipAutomaticLocation -NoLogo
$env:QTFRAMEWORK_BYPASS_LICENSE_CHECK='1'
$env:PATH="$QtRoot\bin;$OpenCvRoot\build\x64\vc16\bin;"+$env:PATH
$projects=@('tests/camera_observation_tests.pro','tests/feature_overlay_tests.pro','scripts/camera_calibrate.pro')
if($CompileRelay){$projects+='tests/relay_vision_compile.pro'}
foreach($relative in $projects){
    $name=[IO.Path]::GetFileNameWithoutExtension($relative)
    $outputDir=Join-Path $root "x64/Vision/$name"
    New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
    Push-Location $outputDir
    try {
        & "$QtRoot/bin/qmake.exe" -tp vc -spec win32-msvc (Join-Path $root $relative) "OPENCV_ROOT=$($OpenCvRoot.Replace('\','/'))" -o "$name.vcxproj"
        if($LASTEXITCODE -ne 0){throw 'qmake failed'}
        & (Join-Path $VisualStudioRoot 'MSBuild/Current/Bin/MSBuild.exe') "$name.vcxproj" /m /t:Build /p:Configuration=Release /p:Platform=x64 /v:minimal
        if($LASTEXITCODE -ne 0){throw "Build failed: $name"}
    } finally {Pop-Location}
}
$synthetic=Join-Path $root 'x64/Vision/synthetic_calibration'
& (Join-Path $root 'x64/Vision/camera_observation_tests/release/camera_observation_tests.exe') $synthetic
if($LASTEXITCODE -ne 0){throw 'Observation tests failed'}
& (Join-Path $root 'x64/Vision/feature_overlay_tests/release/feature_overlay_tests.exe')
if($LASTEXITCODE -ne 0){throw 'Feature overlay tests failed'}
& (Join-Path $root 'x64/Vision/camera_calibrate/release/camera_calibrate.exe') calibrate "$synthetic/*.png" 7 5 20 (Join-Path $synthetic 'synthetic_config.json')
if($LASTEXITCODE -ne 0){throw 'Synthetic calibration test failed'}
$syntheticConfig=Get-Content (Join-Path $synthetic 'synthetic_config.json') -Raw | ConvertFrom-Json
if([Math]::Abs($syntheticConfig.camera_matrix[0]-600) -gt 30 -or
   [Math]::Abs($syntheticConfig.camera_matrix[4]-600) -gt 30 -or
   $syntheticConfig.observation_enabled -or $syntheticConfig.automatic_retract_enabled){
    throw 'Synthetic focal recovery or disabled-output contract failed'
}
if($CompileRelay){
    $config=Join-Path $root 'x64/Vision/relay_vision_compile/release/camera_safety.json'
    if(!(Test-Path -LiteralPath $config)){Copy-Item -LiteralPath (Join-Path $root 'camera_safety.json') -Destination $config}
    $motionConfig=Join-Path $root 'x64/Vision/relay_vision_compile/release/motion_depth.json'
    if(!(Test-Path -LiteralPath $motionConfig)){Copy-Item -LiteralPath (Join-Path $root 'motion_depth.json') -Destination $motionConfig}
}
