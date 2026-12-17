# One command for the PC simulation:
#   1. builds the C++ simulator with PlatformIO (pio run -e native) if program.exe is missing
#   2. starts hub.py --sim (arm-02 full_shift, arm-03 shade_light, robot-01) and opens the dashboard
#
# Usage (from any folder):
#   powershell -ExecutionPolicy Bypass -File hub\run-sim.ps1
#   powershell -ExecutionPolicy Bypass -File hub\run-sim.ps1 -Speed 120 -Port 8080
#   powershell -ExecutionPolicy Bypass -File hub\run-sim.ps1 -Rebuild      # rebuild the simulator first
#   powershell -ExecutionPolicy Bypass -File hub\run-sim.ps1 -Fake         # Python fake devices, no C++ build
#   powershell -ExecutionPolicy Bypass -File hub\run-sim.ps1 -Body simple  # armband body model (if the sim has --body)
#   powershell -ExecutionPolicy Bypass -File hub\run-sim.ps1 -NoGlobe      # armbands without their globe (site WBGT)
# Stop with Ctrl+C (the hub stops the simulator processes too).
param(
  [double]$Speed = 60,
  [int]$Port = 8080,
  [string]$Start = "",
  [string]$Body = "",   # jos3 / simple: passed to the simulator only if this build has --body
  [switch]$Rebuild,
  [switch]$Fake,
  [switch]$NoGlobe,     # armbands without a globe: they run on the robot's site WBGT (hub.py --arm-no-globe)
  [switch]$Lan          # bind 0.0.0.0 so phones / other laptops on the same network can open the dashboard
)
$ErrorActionPreference = "Stop"
$hubDir = $PSScriptRoot
$fwDir = (Resolve-Path (Join-Path $hubDir "..\firmware")).Path
$exe = Join-Path $fwDir ".pio\build\native\program.exe"

if ($Fake) {
  $simExe = Join-Path $hubDir "tools\fake_device.py"
} else {
  if ($Rebuild -or -not (Test-Path $exe)) {
    $pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\pio.exe"
    if (-not (Test-Path $pio)) {
      $cmd = Get-Command pio -ErrorAction SilentlyContinue
      if ($cmd) { $pio = $cmd.Source } else { $pio = $null }
    }
    if (-not $pio) {
      throw "PlatformIO Core not found. Install it (https://platformio.org/install/cli) or run with -Fake."
    }
    Write-Host "Building the PC simulator: pio run -e native (first time downloads the toolchain) ..."
    Push-Location $fwDir
    try {
      & $pio run -e native
      if ($LASTEXITCODE -ne 0) { throw "simulator build failed (exit $LASTEXITCODE)" }
    } finally { Pop-Location }
  }
  $simExe = $exe
}

$hubArgs = @("hub.py", "--sim", "--speed", "$Speed", "--port", "$Port", "--sim-exe", $simExe, "--open")
if ($Start) { $hubArgs += @("--start", $Start) }
if ($Body) { $hubArgs += @("--body", $Body) }
if ($NoGlobe) { $hubArgs += @("--arm-no-globe") }
if ($Lan) { $hubArgs += @("--bind", "0.0.0.0") }
Write-Host "Dashboard: http://localhost:$Port/   (Ctrl+C to stop)"
Push-Location $hubDir
try {
  & python @hubArgs
} finally { Pop-Location }
