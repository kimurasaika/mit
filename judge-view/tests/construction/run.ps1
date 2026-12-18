# Run with PowerShell 7, g++ and Node.js. No live connection or serial device.
param([string]$Output = "$HOME/Downloads/SafeFlow-Construction-Motion.html")
$ErrorActionPreference = "Stop"
$root = (Resolve-Path "$PSScriptRoot/../../..").Path
$firmware = Join-Path $root "armband-system/firmware"
$core = Join-Path $firmware "lib/core"
if (!(Test-Path -LiteralPath "$core/work_task.cpp")) {throw "Expected the team kit with work_task.cpp under $firmware"}
$tmpBase = Join-Path ([IO.Path]::GetTempPath()) ("sf-work-" + [guid]::NewGuid().ToString('N'))
$exe = "$tmpBase.exe"
$csv = "$tmpBase.csv"
try {
  & g++ -O2 -std=gnu++14 -DSAFEDOR_NATIVE=1 "-I$firmware/include" "-I$core" "-I$firmware/lib/hal" "$PSScriptRoot/bench.cpp" "$core/calib.cpp" "$core/motion.cpp" "$core/fall_flow.cpp" "$core/work_task.cpp" -o $exe
  if ($LASTEXITCODE) {throw "Benchmark compile failed"}
  & $exe 48491 200 $csv
  if ($LASTEXITCODE) {throw "Signal generation failed"}
  & node "$PSScriptRoot/score.cjs" $csv $Output
  if ($LASTEXITCODE) {throw "Scoring failed"}
  Write-Output $Output
} finally {
  foreach ($file in @($csv,$exe)) {if (Test-Path -LiteralPath $file) {Remove-Item -LiteralPath $file}}
}
