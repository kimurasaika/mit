@echo off
setlocal
cd /d "%~dp0"
set "PY=%USERPROFILE%\.venvs\safedor-hub\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
if not exist "data" mkdir "data"
if not exist "data\room.json" copy "tools\room.workshop.example.json" "data\room.json" >nul
echo SafeFlow BLE map for arm-fab0
echo 1. Laptop only
echo 2. Connect more receivers on a trusted private network
echo 3. Simulate a walk on this laptop
choice /c 123 /n /m "Choose 1, 2 or 3: "
if errorlevel 4 exit /b 1
if errorlevel 3 goto sim
set "FLAGS="
if errorlevel 2 set "FLAGS=--lan"
"%PY%" -B -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8099/api/distance', timeout=1).close()" 2>nul
if not errorlevel 1 set "FLAGS=%FLAGS% --reuse-range"
echo Open http://localhost:8081/judge/views/live-map.html
"%PY%" -B tools\ble_map.py --dev arm-fab0 %FLAGS%
goto end
:sim
echo Open http://localhost:8081/judge/views/live-map.html
"%PY%" -B tools\ble_map.py --sim
:end
if errorlevel 1 pause
