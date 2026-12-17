# One command for a real Wi-Fi demo with the SafeFlow armband (band on battery, no USB):
#   1. MQTT broker   tools\local_broker.py --bind 0.0.0.0 --port <BrokerPort>
#   2. hub beacon    tools\hub_beacon.py --mqtt-port <BrokerPort>   (UDP 47883: tells the band where the broker is)
#   3. hub           hub.py --mqtt 127.0.0.1:<BrokerPort> --bind 0.0.0.0 --port <HubPort> --db hub\data\wifi-band.db
#   4. -Sandbox      proximity-3d tools\server.py (port <SandboxPort>) and the Sandbox page with ?hub=http://127.0.0.1:<HubPort>
# Before starting it prints this PC's IPv4 addresses per adapter and checks (read only) whether Windows Firewall
# lets the band reach TCP <BrokerPort>. It never changes firewall settings: it prints the admin command instead.
# It refuses to start when a port is already in use. Set the band's Wi-Fi once over USB first:
# tools\band_netcfg.py (see docs\WIFI-RUN.md).
#
# Usage (from any folder):
#   powershell -ExecutionPolicy Bypass -File hub\run-wifi.ps1 -Sandbox
#   powershell -ExecutionPolicy Bypass -File hub\run-wifi.ps1                  # hub dashboard only
#   powershell -ExecutionPolicy Bypass -File hub\run-wifi.ps1 -CheckOnly       # addresses, ports, firewall; start nothing
#   powershell -ExecutionPolicy Bypass -File hub\run-wifi.ps1 -BrokerPort 1884 -HubPort 8082 -Db C:\temp\x.db
#   -NoBeacon   do not broadcast (band set to a fixed host: band_netcfg.py set-mqtt <ip>)
#   -NoOpen     do not open the browser
#   -Python     python with paho-mqtt + amqtt (default: %USERPROFILE%\.venvs\safedor-hub\Scripts\python.exe)
#   -SandboxPython  python for the Sandbox server; it must import proxsim (numpy + scipy) for LIVE DATA
#               (default: the first python on PATH, py -3, then -Python that can)
#   -BeaconPort tests only: UDP port the beacon is sent to (default 47883, the only port the band listens on)
# Stop with Ctrl+C: every process started here is stopped.
param(
  [int]$BrokerPort = 1883,
  [int]$HubPort = 8081,
  [int]$SandboxPort = 8765,
  [int]$BeaconPort = 47883,
  [string]$Db = "",
  [string]$Python = "",
  [string]$SandboxPython = "",
  [switch]$Sandbox,
  [switch]$NoBeacon,
  [switch]$NoOpen,
  [switch]$CheckOnly
)
$ErrorActionPreference = "Stop"
$hubDir = $PSScriptRoot
$projDir = (Resolve-Path (Join-Path $hubDir "..\..")).Path
$pxDir = Join-Path $projDir "proximity-3d"
if (-not $Db) { $Db = Join-Path $hubDir "data\wifi-band.db" }
$script:children = @()

function Format-Arg([string]$a) {
  if ($a -eq "") { return '""' }
  if ($a -match '[\s"]') { return '"' + ($a -replace '"', '\"') + '"' }
  return $a
}

# Run a native command and return its stdout lines; stderr is dropped and never turns into an error.
function Invoke-Native([string]$exe, [string[]]$argList) {
  $ErrorActionPreference = "Continue"
  $out = & $exe @argList 2>$null
  return @{ Code = $LASTEXITCODE; Out = @($out) }
}

function Find-SystemPython {
  foreach ($n in @("python", "py")) {
    $cmds = @(Get-Command $n -CommandType Application -ErrorAction SilentlyContinue)
    foreach ($c in $cmds) {
      if ($c.Source -notlike "*\WindowsApps\*") { return $c.Source }
    }
  }
  return $null
}

# Who listens on TCP $port (any address)? $null = free.
function Get-PortUser([int]$port) {
  try {
    $c = Get-NetTCPConnection -State Listen -LocalPort $port -ErrorAction Stop | Select-Object -First 1
    if ($c) {
      $name = "?"
      try { $name = (Get-Process -Id $c.OwningProcess -ErrorAction Stop).ProcessName } catch {}
      return "$($c.LocalAddress):$port is held by $name (pid $($c.OwningProcess))"
    }
  } catch {}
  foreach ($ip in @([System.Net.IPAddress]::Any, [System.Net.IPAddress]::Loopback)) {
    $l = New-Object System.Net.Sockets.TcpListener($ip, $port)
    try { $l.Start() } catch { return "cannot listen on $($ip):$port ($($_.Exception.Message))" } finally { try { $l.Stop() } catch {} }
  }
  return $null
}

function Test-Listening([int]$port) {
  try { return [bool](Get-NetTCPConnection -State Listen -LocalPort $port -ErrorAction Stop) } catch { return $false }
}

function Get-Json([string]$url) {
  try { return Invoke-RestMethod -Uri $url -TimeoutSec 2 -UseBasicParsing } catch { return $null }
}

function Show-Addresses {
  $cats = @{}
  try { Get-NetConnectionProfile -ErrorAction Stop | ForEach-Object { $cats[$_.InterfaceAlias] = [string]$_.NetworkCategory } } catch {}
  $nics = @{}   # alias -> adapter (InterfaceType, InterfaceDescription): VPN / virtual adapters are left out of the firewall check
  try { Get-NetAdapter -IncludeHidden -ErrorAction Stop | ForEach-Object { $nics[$_.InterfaceAlias] = $_ } } catch {}
  $rows = @()
  try {
    $rows = @(Get-NetIPAddress -AddressFamily IPv4 -ErrorAction Stop |
      Where-Object { $_.IPAddress -notlike "127.*" -and $_.IPAddress -notlike "169.254.*" } |
      Sort-Object InterfaceAlias)
  } catch {}
  Write-Host "This PC's IPv4 addresses (the band must be on the same network as one of them):"
  if ($rows.Count -eq 0) { Write-Host "  (none: join the phone hotspot / Wi-Fi first)" }
  $out = @()
  foreach ($r in $rows) {
    $cat = $cats[$r.InterfaceAlias]
    if (-not $cat) { $cat = "-" }
    Write-Host ("  {0,-28} {1,-16} network: {2}" -f $r.InterfaceAlias, $r.IPAddress, $cat)
    $nic = $nics[$r.InterfaceAlias]
    $ifType = 0; $desc = ""
    if ($nic) { $ifType = [int]$nic.InterfaceType; $desc = [string]$nic.InterfaceDescription }
    $out += [pscustomobject]@{ Alias = $r.InterfaceAlias; IPAddress = $r.IPAddress; Category = $cat; IfType = $ifType; Desc = $desc }
  }
  return $out
}

function Test-PortListed([string]$ports, [int]$port) {
  if (-not $ports -or $ports -eq "*") { return $true }
  foreach ($part in $ports.Split(",")) {
    $p = $part.Trim()
    if ($p -eq "*") { return $true }
    if ($p -match '^(\d+)-(\d+)$') {
      if ($port -ge [int]$Matches[1] -and $port -le [int]$Matches[2]) { return $true }
    } elseif ($p -match '^\d+$') {
      if ([int]$p -eq $port) { return $true }
    }
  }
  return $false
}

# Read-only Windows Firewall check: may python.exe ($exePaths) accept inbound TCP $port on the firewall profile
# (Public / Private / Domain) of each network this PC is on ($addrs from Show-Addresses)?
# $exePaths = the interpreter image that owns the broker's socket (the base python, not a venv launcher: Windows
# Firewall matches the image of the process). $launcher = the venv python.exe, only to flag a rule that names it.
# Only Ethernet / Wi-Fi adapters count (a band cannot reach the PC over a VPN / virtual adapter).
# Returns $true when allowed (or unknown), $false when blocked (and prints the admin command).
function Test-FirewallInbound([string[]]$exePaths, [int]$port, $addrs, [string]$launcher = "") {
  try { $fw = New-Object -ComObject HNetCfg.FwPolicy2 } catch {
    Write-Host "Firewall: cannot read the Windows Firewall settings ($($_.Exception.Message)); skipped."
    return $true
  }
  $names = @{ 1 = "Domain"; 2 = "Private"; 4 = "Public" }
  $bits = @{ "DomainAuthenticated" = 1; "Private" = 2; "Public" = 4 }
  $virtual = 'Tailscale|WireGuard|Hyper-V|VirtualBox|VMware|TAP-|OpenVPN|ZeroTier|WAN Miniport|Bluetooth|Kernel Debug'
  $adapters = @{}   # profile bit -> adapter names on that profile
  foreach ($a in @($addrs)) {
    if ($bits.ContainsKey([string]$a.Category)) {
      # InterfaceType 6 = Ethernet, 71 = Wi-Fi (also a PC-hosted Wi-Fi Direct hotspot). 0 = adapter not found: keep it.
      $real = (-not $a.IfType) -or (($a.IfType -eq 6 -or $a.IfType -eq 71) -and ([string]$a.Desc -notmatch $virtual))
      if (-not $real) {
        Write-Host ("Firewall ({0}: {1}): ignored (VPN / virtual adapter)" -f $a.Category, $a.Alias)
        continue
      }
      $b = $bits[[string]$a.Category]
      if (-not $adapters.ContainsKey($b)) { $adapters[$b] = @() }
      $adapters[$b] += $a.Alias
    }
  }
  if ($adapters.Count -eq 0) {   # no adapter info: use the profiles Windows says are active
    $active = [int]$fw.CurrentProfileTypes
    foreach ($b in @(1, 2, 4)) { if ($active -band $b) { $adapters[$b] = @("active profile") } }
  }
  $want = @($exePaths | Where-Object { $_ } | ForEach-Object { [System.IO.Path]::GetFullPath($_).ToLowerInvariant() } | Select-Object -Unique)
  $venvExe = ""
  if ($launcher) { $venvExe = [System.IO.Path]::GetFullPath($launcher).ToLowerInvariant() }
  $flagged = @{}
  $rules = @()
  foreach ($r in $fw.Rules) {
    if ($r.Direction -ne 1 -or -not $r.Enabled) { continue }
    if ($r.Protocol -ne 6 -and $r.Protocol -ne 256) { continue }
    if ($r.ServiceName -and $r.ServiceName -ne "*") { continue }
    try {   # app-container / per-user rules and rules for one local address do not cover python on the Wi-Fi IP
      if ($r.LocalUserOwner -or $r.LocalAppPackageId) { continue }
    } catch {}
    $la = [string]$r.LocalAddresses
    if ($la -and $la -ne "*") { continue }
    if (-not (Test-PortListed ([string]$r.LocalPorts) $port)) { continue }
    $app = [string]$r.ApplicationName
    if ($app -and $app -ne "*") {
      try { $full = [System.IO.Path]::GetFullPath([Environment]::ExpandEnvironmentVariables($app)).ToLowerInvariant() } catch { continue }
      if ($want -notcontains $full) {
        if ($venvExe -and $full -eq $venvExe -and -not $flagged.ContainsKey($r.Name)) {
          $flagged[$r.Name] = $true
          Write-Host ("Firewall: rule '{0}' names the venv launcher {1}; it has no effect: use {2}" -f $r.Name, $launcher, $exePaths[0])
        }
        continue
      }
    }
    $rules += $r
  }
  $blocked = @()
  $blockRules = @()
  foreach ($bit in @(1, 2, 4)) {
    if (-not $adapters.ContainsKey($bit)) { continue }
    $pn = "{0}: {1}" -f $names[$bit], (($adapters[$bit] | Select-Object -Unique) -join ", ")
    if (-not $fw.FirewallEnabled($bit)) { Write-Host "Firewall ($pn): off -> TCP $port reachable"; continue }
    if ($fw.BlockAllInboundTraffic($bit)) { Write-Host "Firewall ($pn): BLOCKS ALL inbound traffic"; $blocked += $names[$bit]; continue }
    $mine = @($rules | Where-Object { ($_.Profiles -band $bit) -ne 0 })
    $blk = @($mine | Where-Object { $_.Action -eq 0 })
    $alw = @($mine | Where-Object { $_.Action -eq 1 })
    if ($blk.Count -gt 0) {
      Write-Host ("Firewall ({0}): BLOCKED by rule '{1}' (a block rule wins over allow rules)" -f $pn, $blk[0].Name)
      $blocked += $names[$bit]; $blockRules += $blk[0].Name
    } elseif ($alw.Count -gt 0) {
      Write-Host ("Firewall ({0}): TCP {1} allowed for this python (rule '{2}')" -f $pn, $port, $alw[0].Name)
    } elseif ($fw.DefaultInboundAction($bit) -eq 1) {
      Write-Host "Firewall ($pn): TCP $port allowed (default inbound action: allow)"
    } else {
      Write-Host "Firewall ($pn): NOT allowed: no inbound rule for this python on TCP $port"
      $blocked += $names[$bit]
    }
  }
  if ($blocked.Count -eq 0) { return $true }
  $prog = $exePaths[0]
  $profiles = ($blocked | Select-Object -Unique) -join ","
  Write-Host ""
  Write-Host "A band on a network marked $profiles cannot reach the broker until TCP $port is allowed. In an ADMIN PowerShell run:"
  Write-Host ("  New-NetFirewallRule -DisplayName 'SafeFlow MQTT {0} (python)' -Direction Inbound -Action Allow -Protocol TCP -LocalPort {0} -Program '{1}' -Profile {2}" -f $port, $prog, $profiles)
  foreach ($n in ($blockRules | Select-Object -Unique)) {
    Write-Host ("  Get-NetFirewallRule -DisplayName '{0}' | Where-Object {{ `$_.Direction -eq 'Inbound' -and `$_.Action -eq 'Block' }} | Disable-NetFirewallRule" -f $n)
  }
  if ($blocked -contains "Public") {
    $alias = "Wi-Fi"
    if ($adapters.ContainsKey(4) -and $adapters[4][0] -ne "active profile") { $alias = $adapters[4][0] }
    Write-Host "  (Public = the network is marked Public, usual for a new hotspot. Instead of allowing Public you can mark"
    Write-Host "   the hotspot Private: Set-NetConnectionProfile -InterfaceAlias '$alias' -NetworkCategory Private, then use -Profile Private.)"
  }
  Write-Host "This script does not change firewall settings."
  return $false
}

function Start-Child([string]$name, [string]$exe, [string[]]$argList, [string]$dir) {
  $argStr = ($argList | ForEach-Object { Format-Arg $_ }) -join " "
  $p = Start-Process -FilePath $exe -ArgumentList $argStr -WorkingDirectory $dir -NoNewWindow -PassThru
  $null = $p.Handle  # keep the handle so ExitCode is readable later
  $script:children += [pscustomobject]@{ Name = $name; Proc = $p }
  Write-Host ("started {0} (pid {1})" -f $name, $p.Id)
  return $p
}

function Wait-Until([scriptblock]$ready, $proc, [int]$seconds) {
  $deadline = (Get-Date).AddSeconds($seconds)
  while ((Get-Date) -lt $deadline) {
    if ($proc -and $proc.HasExited) { return $false }
    if (& $ready) { return $true }
    Start-Sleep -Milliseconds 300
  }
  return $false
}

function Stop-Children {
  if ($script:children.Count -eq 0) { return }
  $deadline = (Get-Date).AddSeconds(4)   # Ctrl+C reached them too: give them a moment to close cleanly
  while ((Get-Date) -lt $deadline -and @($script:children | Where-Object { -not $_.Proc.HasExited }).Count -gt 0) {
    Start-Sleep -Milliseconds 200
  }
  [array]::Reverse($script:children)
  foreach ($c in $script:children) {
    if (-not $c.Proc.HasExited) {
      $ErrorActionPreference = "Continue"
      & taskkill.exe /PID $c.Proc.Id /T /F 2>$null | Out-Null
      Write-Host ("stopped {0} (pid {1})" -f $c.Name, $c.Proc.Id)
    } else {
      Write-Host ("{0} ended (pid {1})" -f $c.Name, $c.Proc.Id)
    }
  }
  $script:children = @()
}

# ---------------------------------------------------------------- preflight (read only)
$fail = $false
foreach ($pp in @(@("BrokerPort", $BrokerPort), @("HubPort", $HubPort), @("SandboxPort", $SandboxPort), @("BeaconPort", $BeaconPort))) {
  if ($pp[1] -lt 1 -or $pp[1] -gt 65535) { Write-Host "-$($pp[0]) $($pp[1]) is not a port (1..65535)"; exit 1 }
}
if ($BrokerPort -eq $HubPort -or ($Sandbox -and ($SandboxPort -eq $HubPort -or $SandboxPort -eq $BrokerPort))) {
  Write-Host "Ports must differ: broker $BrokerPort, hub $HubPort$(if ($Sandbox) { ", sandbox $SandboxPort" })"
  exit 1
}

if (-not $Python) {
  $venvPy = Join-Path $env:USERPROFILE ".venvs\safedor-hub\Scripts\python.exe"
  if (Test-Path $venvPy) { $Python = $venvPy } else { $Python = Find-SystemPython }
}
if (-not $Python -or -not (Test-Path $Python)) {
  Write-Host "Python not found. Make the hub venv (outside the project folder):"
  Write-Host "  python -m venv `$env:USERPROFILE\.venvs\safedor-hub"
  Write-Host "  `$env:USERPROFILE\.venvs\safedor-hub\Scripts\python.exe -m pip install -r `"$hubDir\requirements.txt`""
  exit 1
}
$r = Invoke-Native $Python @("-c", "import amqtt.broker, paho.mqtt.client, sys; print(getattr(sys, '_base_executable', '') or sys.executable)")
if ($r.Code -ne 0) {
  Write-Host "$Python lacks amqtt / paho-mqtt. Install: & '$Python' -m pip install -r '$hubDir\requirements.txt'"
  exit 1
}
$pyBase = [string]($r.Out | Select-Object -Last 1)
$pyBase = $pyBase.Trim()
if (-not $pyBase) { $pyBase = $Python }   # the interpreter image that owns the broker socket (firewall check)
Write-Host "Python: $Python"

# Can this python run the Sandbox's LIVE DATA (server.py imports these proxsim modules: numpy + scipy)?
$simDir = Join-Path $projDir "proximity-sim"
$proxsimProbe = "import sys; sys.path.insert(0, sys.argv[1]); import proxsim.export3d, proxsim.scenarios, proxsim.sim, " +
  "proxsim.health, proxsim.jos3_bridge, proxsim.params, proxsim.predict, proxsim.safety, proxsim.types, " +
  "proxsim.hub_bridge, proxsim.params_health"
function Test-SandboxPython([string]$exe) {
  if (-not $exe -or -not (Get-Command $exe -CommandType Application -ErrorAction SilentlyContinue)) { return $false }
  try { $t = Invoke-Native $exe @("-c", $proxsimProbe, $simDir) } catch { return $false }
  return ($t.Code -eq 0)
}

$sandboxReuse = $false
if ($Sandbox) {
  if (-not (Test-Path (Join-Path $pxDir "tools\server.py"))) { Write-Host "Sandbox not found: $pxDir\tools\server.py"; exit 1 }
  if (-not (Test-Path (Join-Path $pxDir "dist\proxsim-3d.html"))) { Write-Host "Sandbox not built: run node tools\build.mjs in $pxDir"; exit 1 }
}

# ports: refuse when one is taken (the Sandbox server already running on its port is reused)
$taken = @()
foreach ($pp in @(@("broker", $BrokerPort, "-BrokerPort"), @("hub", $HubPort, "-HubPort"))) {
  $u = Get-PortUser $pp[1]
  if ($u) { $taken += "  port $($pp[1]) ($($pp[0])) is already in use: $u. Stop that program or pick another port with $($pp[2])." }
}
if ($Sandbox) {
  $u = Get-PortUser $SandboxPort
  if ($u) {
    $ping = Get-Json "http://127.0.0.1:$SandboxPort/api/ping"
    if ($ping -and ([string]$ping.server -like "proximity-3d*") -and $ping.proxsim -and $ping.proxsim.ok) {
      $sandboxReuse = $true
    } elseif ($ping -and ([string]$ping.server -like "proximity-3d*")) {
      $taken += "  port $SandboxPort (sandbox): a Sandbox server runs there but cannot do LIVE DATA (proxsim not importable): stop it, or pick another port with -SandboxPort."
    } else {
      $taken += "  port $SandboxPort (sandbox) is already in use: $u. Stop that program or pick another port with -SandboxPort."
    }
  }
}
if ($taken.Count -gt 0) {
  Write-Host "Not starting: a port is already in use."
  $taken | ForEach-Object { Write-Host $_ }
  exit 1
}

# the Sandbox python: it must import proxsim, else LIVE DATA answers 503 (not needed when a server is reused)
if ($Sandbox -and -not $sandboxReuse) {
  if ($SandboxPython) {
    if (-not (Test-SandboxPython $SandboxPython)) {
      Write-Host "-SandboxPython $SandboxPython cannot import proxsim (needs numpy + scipy): LIVE DATA would fail."
      Write-Host "  Install: & '$SandboxPython' -m pip install numpy scipy   (or pick another python)"
      exit 1
    }
  } else {
    $cands = @(Get-Command python -CommandType Application -All -ErrorAction SilentlyContinue |
      Where-Object { $_.Source -notlike "*\WindowsApps\*" } | ForEach-Object { $_.Source })
    if (Get-Command py -CommandType Application -ErrorAction SilentlyContinue) {
      try { $cands += @((Invoke-Native "py" @("-3", "-c", "import sys; print(sys.executable)")).Out | Select-Object -Last 1) } catch {}
    }
    $cands += $Python
    foreach ($c in @($cands | Where-Object { $_ } | ForEach-Object { ([string]$_).Trim() } | Select-Object -Unique)) {
      if (Test-SandboxPython $c) { $SandboxPython = $c; break }
    }
    if (-not $SandboxPython) {
      Write-Host "No python here can run the Sandbox's LIVE DATA (proxsim needs numpy + scipy). Tried:"
      $cands | Where-Object { $_ } | Select-Object -Unique | ForEach-Object { Write-Host "  $_" }
      Write-Host "Install them into one (python -m pip install numpy scipy) or pass -SandboxPython <python.exe>."
      exit 1
    }
  }
  Write-Host "Sandbox python: $SandboxPython"
}

Write-Host ""
$addrs = Show-Addresses
Write-Host ""
$fwOk = Test-FirewallInbound @($pyBase) $BrokerPort $addrs $Python
Write-Host "  (phones opening the dashboard also need inbound TCP $HubPort; the band itself only needs $BrokerPort)"
Write-Host ""

$sandboxUrl = "http://127.0.0.1:$SandboxPort/dist/proxsim-3d.html?hub=http://127.0.0.1:$HubPort"
if ($CheckOnly) {
  Write-Host "Check only: ports $BrokerPort (broker) and $HubPort (hub)$(if ($Sandbox) { " and $SandboxPort (sandbox)" }) are free. Nothing started."
  if ($sandboxReuse) { Write-Host "The Sandbox server already runs on $SandboxPort and would be reused." }
  exit 0
}

# ---------------------------------------------------------------- start
$exitCode = 0
try {
  $broker = Start-Child "broker" $Python @("-u", "tools\local_broker.py", "--bind", "0.0.0.0", "--port", "$BrokerPort") $hubDir
  if (-not (Wait-Until { Test-Listening $BrokerPort } $broker 20)) { throw "the MQTT broker did not start on port $BrokerPort" }

  if (-not $NoBeacon) {
    $null = Start-Child "beacon" $Python @("-u", "tools\hub_beacon.py", "--mqtt-port", "$BrokerPort", "--beacon-port", "$BeaconPort") $hubDir
  }

  $hub = Start-Child "hub" $Python @("-u", "hub.py", "--mqtt", "127.0.0.1:$BrokerPort", "--bind", "0.0.0.0", "--port", "$HubPort", "--db", $Db) $hubDir
  if (-not (Wait-Until { $null -ne (Get-Json "http://127.0.0.1:$HubPort/api/state") } $hub 30)) { throw "the hub did not answer on port $HubPort" }

  if ($Sandbox -and -not $sandboxReuse) {
    $sb = Start-Child "sandbox" $SandboxPython @("-u", "tools\server.py", "--port", "$SandboxPort", "--quiet") $pxDir
    if (-not (Wait-Until { $null -ne (Get-Json "http://127.0.0.1:$SandboxPort/api/ping") } $sb 40)) { throw "the Sandbox server did not answer on port $SandboxPort" }
  }

  $lan = @($addrs | ForEach-Object { "http://$($_.IPAddress):$HubPort/" })
  Write-Host ""
  Write-Host "SafeFlow Wi-Fi demo running. Ctrl+C stops everything."
  Write-Host "  MQTT broker : 0.0.0.0:$BrokerPort$(if (-not $fwOk) { '   (firewall: see the admin command above)' })"
  if ($NoBeacon) { Write-Host "  Beacon      : off (-NoBeacon): the band needs band_netcfg.py set-mqtt <this PC's IP>" }
  else { Write-Host "  Beacon      : 'SAFEFLOW-HUB 1 mqtt=$BrokerPort root=safedor/v1' every 2 s on UDP $BeaconPort" }
  Write-Host "  Dashboard   : http://127.0.0.1:$HubPort/"
  if ($lan.Count -gt 0) { Write-Host ("  Phones      : " + ($lan -join "  ")) }
  if ($Sandbox) {
    Write-Host "  Sandbox     : $sandboxUrl$(if ($sandboxReuse) { '   (server already running: reused)' })"
    Write-Host "                press LIVE DATA at the top centre"
  }
  Write-Host "  Database    : $Db"
  Write-Host ""
  if (-not $NoOpen) {
    if ($Sandbox) { Start-Process $sandboxUrl } else { Start-Process "http://127.0.0.1:$HubPort/" }
  }

  :watch while ($true) {
    Start-Sleep -Milliseconds 500
    foreach ($c in $script:children) {
      if ($c.Proc.HasExited) {
        Write-Host ("{0} stopped (exit {1}): stopping everything" -f $c.Name, $c.Proc.ExitCode)
        $exitCode = 1
        break watch
      }
    }
  }
} catch {
  Write-Host ("error: " + $_.Exception.Message)
  $exitCode = 1
} finally {
  Stop-Children
}
exit $exitCode
