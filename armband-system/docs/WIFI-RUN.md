# Wi-Fi demo: band on battery -> PC hub -> Sandbox

```
armband (Wi-Fi, battery) --MQTT--> broker on the PC :1883 --> hub.py :8081 --> Sandbox :8765 (LIVE DATA)
            ^                                  |
            +---- UDP beacon :47883 <----------+   "SAFEFLOW-HUB 1 mqtt=1883 root=safedor/v1" every 2 s
```

The band finds the PC by the beacon (MQTT host `auto`), so a new venue only needs its Wi-Fi set once over USB.
No reflash. All commands below run from `armband-system\` in PowerShell.

## 0. Once per PC

```powershell
python -m venv $env:USERPROFILE\.venvs\safedor-hub          # outside the project folder
& $env:USERPROFILE\.venvs\safedor-hub\Scripts\python.exe -m pip install -r hub\requirements.txt
```

## 1. Network

- Use a **phone hotspot on 2.4 GHz**. The XIAO ESP32-S3 has no 5 GHz radio.
  iPhone: Settings > Personal Hotspot > turn on **Maximize Compatibility**. Android: hotspot band **2.4 GHz**.
- Join the laptop to the same hotspot. Venue / guest Wi-Fi often blocks device-to-device traffic (see Troubleshooting).

## 2. Flash the band once (firmware with netcfg)

Older firmware does not answer the `band_netcfg.py` commands. Flash the current firmware once; no
`include\secrets.h` is needed (Wi-Fi is set in step 3). Plug the band in by USB:

```powershell
cd firmware
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e armband_s3 -t upload   # XIAO ESP32-C3 board: -e armband
cd ..
```

Add `--upload-port COM8` if more than one board is plugged in. Close any serial monitor afterwards.

## 3. Set the band's Wi-Fi once (USB)

Plug the band in by USB. Close every program that holds its COM port (hub `--serial`, PlatformIO monitor).
Find the port in Device Manager > Ports (or `pio device list`).

Every new PowerShell window (step 6 uses `$py` too):

```powershell
$py = "$env:USERPROFILE\.venvs\safedor-hub\Scripts\python.exe"
```

The first command must print `band: wifi0=...` (no answer: flash first, step 2):

```powershell
& $py hub\tools\band_netcfg.py --port COM8 show
& $py hub\tools\band_netcfg.py --port COM8 add-wifi --ssid "Tart iPhone"   # asks the password, hidden
& $py hub\tools\band_netcfg.py --port COM8 set-mqtt auto                    # default: find the PC by its beacon
& $py hub\tools\band_netcfg.py --port COM8 restart                          # new settings apply after a restart
```

- Up to 3 saved networks, newest tried first; the network compiled into `secrets.h` is the last fallback.
  Same SSID again = new password. `del-wifi --ssid X` and `clear-wifi` remove networks.
- The password is never printed or logged. For a script: `--pass-env WIFI_PASS` (name of an environment variable).
  A network without a password: `--open`.
- Each command waits for the band's `# netcfg ok|err ...` line. Exit code 0 = ok, 1 = refused / no answer.

Unplug USB. Run the band on battery.

## 4. Start the PC side

```powershell
powershell -ExecutionPolicy Bypass -File hub\run-wifi.ps1 -Sandbox
```

It prints this PC's IPv4 addresses per adapter, checks (read only) that Windows Firewall lets python accept
TCP 1883 on each network's profile, then starts the broker, the beacon, the hub (`hub\data\wifi-band.db`) and the
Sandbox server, and opens the Sandbox. It refuses to start when a port is in use and says which program holds it.
**Ctrl+C stops everything.**

- Check first without starting anything: `... run-wifi.ps1 -Sandbox -CheckOnly`.
- Other ports: `-BrokerPort 1884 -HubPort 8082 -SandboxPort 8766`. Hub only: leave out `-Sandbox`.
- Band set to a fixed host: add `-NoBeacon`.

## 5. Sandbox LIVE DATA

The page opens at `http://127.0.0.1:8765/dist/proxsim-3d.html?hub=http://127.0.0.1:8081`.
Press **LIVE DATA** at the top centre: it connects the hub and picks the real band (`sim:false`).
Hub dashboard: `http://127.0.0.1:8081/`.

## 6. What to check

| Check | Good |
|---|---|
| run-wifi output | `mqtt:127.0.0.1:1883 connected`, firewall line says `allowed` for the hotspot's adapter |
| Dashboard | the band appears within ~20 s of switching it on, not OFFLINE |
| Band (if on USB) | `band_netcfg.py --port COM8 show`: `wifi=up mqtt=up now=<PC IP>:1883(beacon)` |
| Beacon on the air | `& $py hub\tools\hub_beacon.py --listen --count 1 --timeout 10` prints `heard from <PC IP>` |
| Short outage | hotspot off 10 s (the phone sends a deauth), then on: the band reconnects; events made during the outage (up to 8: fall, ...) arrive in order |
| Out of range | no deauth: the band notices the loss after ~6 s (a PC-side drop: 15-30 s); events made before it noticed got no echo from the broker, so they are sent again after the reconnect (up to 8; nothing older than 10 min). If the hub already had the first copy, it drops the second (same `seq`, `ev`, `ts`; counted in `counts.dup_events`) |
| No internet on the hotspot | no NTP: the hub stamps held events with their arrival time, so they show up late by the outage length |

The band confirms each event by its echo: it subscribes to its own `safedor/v1/<dev>/event` topic. Use a broker that
sends a client's own messages back to it (MQTT 3.1.1 brokers do: amqtt `local_broker.py`, Mosquitto). With no echo
the band stops tracking after 60 s for that connection (it tries again at the next connect); until then a late-noticed
loss re-sends events the broker already had, and after it events made just before an unnoticed loss can be lost.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Band never joins Wi-Fi | Hotspot on 5 GHz: switch to 2.4 GHz / Maximize Compatibility. Wrong password: `add-wifi` again. SSID typo: `show`. |
| Wi-Fi up, MQTT down | Firewall: run `-CheckOnly` and paste the printed admin command in an **admin** PowerShell. A new hotspot is usually a **Public** network. |
| Windows "Allow access?" pop-up | Tick the network type of the hotspot (often Public), or use the admin command above. |
| Works on the hotspot, not on venue Wi-Fi | Client isolation: the venue network blocks device-to-device traffic. Use the phone hotspot. |
| Beacon not heard (`now=-`, MQTT never up) | Some hotspots / routers drop broadcasts. Set the host by hand: `band_netcfg.py --port COM8 set-mqtt <PC IP>` (IP from the run-wifi output, the hotspot adapter), then `restart`. Undo with `set-mqtt auto`. |
| PC IP changed (new hotspot session) | `auto` follows the beacon by itself. A fixed host needs `set-mqtt <new IP>` again. |
| "a port is already in use" | Stop the named program, or pick other ports. With a fixed host and `-BrokerPort N`: `set-mqtt <ip> --port N`. |
| `band_netcfg.py`: cannot open COMx | Another program holds the port (hub `--serial`, serial monitor). Close it. |
| `band_netcfg.py`: no '# netcfg' answer | Wrong COM port, or firmware without netcfg: flash the current firmware (step 2). |
| LIVE DATA: hub not reachable | The page needs `?hub=http://127.0.0.1:<HubPort>`; run-wifi opens the right link. |
| Phones cannot open the dashboard | Also allow inbound TCP 8081 (the band itself only needs 1883). |
| Same fall event twice on the dashboard | Should not happen: the hub drops a re-sent copy (same `seq`, `ev`, `ts`; see `counts.dup_events`). If it does, the hub runs older code: restart it. Same `seq` and `ts` = one fall. |

Security: the broker is anonymous, no TLS, reachable by everyone on the network. Use your own hotspot only.
Saved network settings change over USB only, never over MQTT. The beacon is only a hint used in `auto` mode
(anyone on the network could send one): for a venue you do not control, set a fixed host with `set-mqtt <PC IP>`.
