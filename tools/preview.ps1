param(
    [string]$Model = 'D:\hmcl\.minecraft\versions\Teyvat-Wilds-1.20.1-0.3.15-runtime-test\3d-skin\EntityPlayer\沃雅妮莎\沃雅妮莎.pmx',
    [string]$Animation = '',
    [string]$Output = 'build\preview\latest.png',
    [int]$Frames = 180,
    [int]$CaptureEvery = 0,
    [float]$Yaw = 0,
    [string]$Profile = '',
    [string]$Cameras = '',
    [string]$View = 'front',
    [string]$Config = 'D:\hmcl\.minecraft\versions\Teyvat-Wilds-1.20.1-0.3.15-runtime-test\config\mmdskin\config.json',
    [switch]$NoPhysics,
    [switch]$Live,
    [switch]$Rebuild,
    [switch]$NoAntialias
)
$ErrorActionPreference = 'Stop'
$previewRoot = Split-Path -Parent $PSScriptRoot
$java = 'C:\Program Files\Microsoft\jdk-17.0.12.7-hotspot\bin\java.exe'
$javaArgs = Join-Path $previewRoot 'common\build\preview\java.args'
Push-Location $previewRoot
try {
    New-Item -ItemType Directory -Path 'build\preview' -Force | Out-Null
    if ($Rebuild -or -not (Test-Path -LiteralPath $javaArgs)) {
        $env:JAVA_HOME = Split-Path -Parent (Split-Path -Parent $java)
        & .\gradlew.bat :common:preparePreview -x test --offline --no-daemon *> 'build\preview\build.log'
        if ($LASTEXITCODE -ne 0) { throw 'Preview build failed: build/preview/build.log' }
    }
    if (-not $Animation) {
        $modelIdle = Join-Path (Split-Path -Parent $Model) 'anims\idle.vmd'
        $Animation = if (Test-Path -LiteralPath $modelIdle) { $modelIdle } else { 'common\src\main\resources\assets\mmdskin\default_anim\idle.vmd' }
    }
    $previewArgs = @("@$javaArgs", '--model', $Model, '--animation', $Animation, '--output', $Output,
        '--config', $Config,
        '--frames', "$Frames", '--capture-every', "$CaptureEvery", '--yaw', "$Yaw", '--aa', (!$NoAntialias).ToString().ToLowerInvariant(),
        '--physics', (!$NoPhysics).ToString().ToLowerInvariant(),
        '--live', $Live.ToString().ToLowerInvariant())
    if ($Profile) { $previewArgs += @('--profile', $Profile) }
    if ($Cameras) { $previewArgs += @('--cameras', $Cameras, '--view', $View) }
    & $java @previewArgs *> 'build\preview\render.log'
    if ($LASTEXITCODE -ne 0) { throw 'Preview failed: build/preview/render.log' }
    Write-Output (Join-Path $previewRoot $Output)
} finally { Pop-Location }
