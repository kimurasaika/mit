@echo off
rem SafeDor Proximity Shield - 3D simulation demo launcher.
rem Simulation only. Not safety-certified.
rem
rem   start-demo.cmd                   local server (tools\server.py) + the built app
rem                                    http://127.0.0.1:8765/dist/proxsim-3d.html : replay,
rem                                    presentation (key P) and the "What if" sandbox with live
rem                                    proxsim runs
rem   start-demo.cmd present           same, and start the ~90 s presentation right away
rem   start-demo.cmd offline           open dist\proxsim-3d.html straight from disk: no server, no
rem                                    Python, no internet (replay, presentation, sandbox preview;
rem                                    Run is disabled)
rem   start-demo.cmd offline present   offline file + presentation
rem
rem Port 8765: when the proxsim-3d server already runs there it is reused; when another program
rem holds the port, or Python / tools\server.py is missing, the launcher opens the offline file.
setlocal
cd /d "%~dp0"
set "QUERY="
set "MODE=server"
for %%A in (%*) do (
  if /i "%%~A"=="present" set "QUERY=?present=1"
  if /i "%%~A"=="offline" set "MODE=offline"
)

if not exist "dist\proxsim-3d.html" (
  echo dist\proxsim-3d.html is missing. Build it first:  node tools\build.mjs
  pause
  goto :eof
)
if /i "%MODE%"=="offline" goto :offline
if not exist "tools\server.py" goto :offline
where python >nul 2>nul || goto :offline

rem 0 = our server already answers on 8765, 1 = port free, 2 = port held by another program
powershell -NoProfile -Command "try { $r = Invoke-RestMethod -TimeoutSec 2 -Uri 'http://127.0.0.1:8765/api/ping'; if ([string]$r.server -like 'proximity-3d*') { exit 0 } } catch {}; try { $l = [System.Net.Sockets.TcpListener]::new([System.Net.IPAddress]::Loopback, 8765); $l.Start(); $l.Stop(); exit 1 } catch { exit 2 }"
if errorlevel 2 (
  echo Port 8765 is used by another program: opening the offline file instead.
  goto :offline
)
if errorlevel 1 (
  echo Starting the local server on http://127.0.0.1:8765/  ^(close its window to stop^)
  start "proxsim-3d server" /min python tools\server.py
  powershell -NoProfile -Command "for ($i = 0; $i -lt 60; $i++) { try { Invoke-RestMethod -TimeoutSec 1 -Uri 'http://127.0.0.1:8765/api/ping' | Out-Null; exit 0 } catch { Start-Sleep -Milliseconds 250 } }; exit 1"
  if errorlevel 1 (
    echo The server did not answer: opening the offline file instead.
    goto :offline
  )
)
start "" "http://127.0.0.1:8765/dist/proxsim-3d.html%QUERY%"
goto :eof

:offline
if "%QUERY%"=="" (
  start "" "%~dp0dist\proxsim-3d.html"
  goto :eof
)
rem a file URL with a query string needs a browser on the command line (Edge ships with Windows)
powershell -NoProfile -Command "$p = (Resolve-Path 'dist\proxsim-3d.html').Path -replace '\\','/' -replace ' ','%%20'; Start-Process msedge ('file:///' + $p + '%QUERY%')"
