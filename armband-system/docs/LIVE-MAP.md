# SafeFlow BLE map · quick start

The band advertises over Bluetooth. One receiver gives a distance ring. Two can give
mirror positions. Put three receivers on separate tables in a wide triangle to
estimate the position. Only the main laptop runs the map server. No new band
firmware is needed if the band already advertises as `SF-arm-fab0`.

## Double-click the desktop app

[Download for Windows x64](https://github.com/kimurasaika/mit/releases/download/pole-v1.0.1/SafeFlow-Pole-Windows.exe)
or [download for Mac](https://github.com/kimurasaika/mit/releases/download/pole-v1.0.1/SafeFlow-Pole-Mac.zip).
Use the same app on all three laptops. No Git checkout is required.

1. Join the same trusted private Wi-Fi network and enable Bluetooth. Windows bundles the runtime.
   On Mac, unzip and double-click **SafeFlow Pole.command**. Keep Terminal open. First launch
   downloads uv, Python 3.12 and Bleak. Allow Bluetooth if prompted.
2. Select **Pole 1 → Start Pole 1** on the main laptop. Only one map can use port 8098.
   If a map is already running, use its phone link on the other laptops instead.
3. Click **Copy join link**. Choose the Wi-Fi address from the dropdown if the host has multiple
   adapters. Send the private link only to teammates. It grants map access and editing.
   LAN HTTP is unencrypted.
4. On the other laptops select **Pole 2** and **Pole 3**, paste the link and click **Join**.
   Use each number once. Pole 3 occupies the default Android phone slot.
5. On Pole 1 select **Open map → Place poles**. Choose a pole, tap a table and save.
   The defaults are T1, T3 and T8. Online means the receiver is reporting.
   A missing distance means no recent armband signal.
6. Use **Preview display** for a scripted display without Bluetooth or reporting. Escape
   leaves full screen. **Quit receiver** ends the app. Quitting Pole 1 stops the map.

Both launchers are unsigned. The Windows package passed its self-test. The Mac launcher
was checked on Windows and still needs testing on a physical Mac. If your OS blocks the
launcher, use the [source instructions](https://github.com/kimurasaika/mit/blob/pole-v1.0.1/armband-system/docs/LIVE-MAP.md#run-the-same-ui-from-source).

Designed for SF-arm-fab0. Table positions and BLE distances are approximate. Prototype only.
Not safety-certified.

### Run the same UI from source

From `armband-system/hub` with Python 3.12, run `python -m pip install bleak==3.1.0 ifaddr==0.2.0`
in your environment, then `python tools/pole_app.py`. Use `python3` on macOS if needed.
The app uses `~/.safeflow/pole/room.json` and optionally `~/.safeflow/pole/ble_cal.json`.
It reads a running local scanner on 8099 automatically. It does not save worker positions.
Closing the tab allows up to 150 seconds for reconnection. Use Quit for immediate shutdown.

Run `python -I -B tools/test_pole_app.py` for hardware-free tests. To rebuild the downloads
on Windows use uv with an output folder outside this repository.

```powershell
uv run --isolated --no-project --python 3.12 --with pyinstaller==6.22.3 --with bleak==3.1.0 --with ifaddr==0.2.0 python tools/build_pole.py "$HOME/Downloads/SafeFlow Pole"
```

The manual receiver and server commands below are alternatives to the app.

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
