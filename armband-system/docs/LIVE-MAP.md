# SafeFlow BLE map · quick start

The band advertises over Bluetooth. One receiver gives a distance ring. Two can give
mirror positions. Put three receivers on separate tables in a wide triangle to
estimate the position. Only the main laptop runs the map server. No new band
firmware is needed if the band already advertises as `SF-arm-fab0`.

## Extra PC · join the main laptop

Install Python 3.11 or 3.12 and turn on Bluetooth. Connect to the same trusted
private network as the main laptop. On a PC with Git, start in a new directory.
If the repo is already installed, update it with `git pull --ff-only` instead.

```powershell
git clone https://github.com/kimurasaika/mit.git
cd mit/armband-system/hub
python -m pip install bleak
python tools/ble_range.py --dev arm-fab0 --pole pc-2 --label "PC 2" --report http://MAIN-IP:8098 --token -
```

Replace `MAIN-IP` with the main laptop's LAN IPv4 address. Enter the token at the
private prompt. Ask the operator for it directly. Keep the terminal open. For a
third PC change the ID and label to `pc-3` and `PC 3`, then place it on the map.
A PC receiver only needs Bleak. Do not start a second hub or MQTT publisher.

## Android phone · no Git or Python needed

Open the phone link printed by the main laptop on Android Chrome. Tap **Start**,
allow scanning and keep the page visible. A second phone needs its own ID, for
example `phone-2`. Web Bluetooth Scanning requires a secure context and may be
unavailable even on Android. See the phone page for compatibility checks.
Use another PC if unsupported. An iPhone browser cannot be a receiver.

## Main laptop · start the map

From `armband-system/hub` use the Python environment that runs the hub. On
Windows the launcher prefers `%USERPROFILE%\.venvs\safedor-hub\Scripts\python.exe`
and falls back to `python`. Install `bleak` in that environment for live scanning.

1. Keep the existing hub on 8081 running. If there is no hub and you only need the
   map UI, run `python -m http.server 8081 --bind 127.0.0.1 --directory ../../judge-view`
   in a separate terminal. In that case the map is at
   [the local standalone view](http://127.0.0.1:8081/views/live-map.html).
2. On Windows double-click `start-live-map.cmd`. Choose **2** to accept other
   receivers or **3** for simulation. The launcher initializes a nine-table
   example only when there is no local room. It reuses a running single-pole
   scanner on port 8099. For manual startup, copy `tools/room.workshop.example.json`
   to `data/room.json` if missing, then run `python tools/ble_map.py --lan --dev arm-fab0`
   (add `--reuse-range` if 8099 is already running).
3. Open [Live band](http://localhost:8081/judge/#band) and choose **Map**.
   With a running hub, [scripted preview](http://localhost:8081/judge/views/live-map.html?demo=1)
   also works without the map server.
4. Share the LAN address and startup token privately with the other receivers.
   Use **Place poles**, enter that token, choose a receiver and tap its table.
   Save the positions. Suggested triangle: main at T1, PC 2 at T3, phone at T8.
   The tables and dimensions are illustrative. Only use this for coarse proximity.
5. Check the three markers turn green. Walk between them and allow roughly five
   seconds for a new reading to settle. Stop with Ctrl+C.

Use a private hotspot if venue Wi-Fi isolates clients. LAN HTTP is unencrypted.
Do not publish the token or phone link. Never commit local calibration, actual
room files or snapshots. Keep location in memory. The public snapshot option
is off by default. For calibration, accuracy limits and MQTT see [HUB.md](HUB.md#live-map-multi-pole).

Prototype only. Not safety-certified.
