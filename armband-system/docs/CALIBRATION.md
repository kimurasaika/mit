# CALIBRATION - posture (stand / sit / lie) and quick demo calibrations

The kit band (XIAO ESP32-S3, `armband_kit`) learns the wearer's own arm orientation in three postures.
After that its telemetry carries `pose` (`stand` / `sit` / `lie` / `unknown`) and `tilt` (degrees from the
stand reference), and the OLED shows `STD` / `SIT` / `LIE` on the activity row. The values stay in the band's
flash (`Preferences` namespace `safeflow_cal`) across reboots. How it works: ALGORITHMS.md section 17.
Fields and events: DATA-CONTRACT.md (`calib` command, `calib` event, telemetry `pose` / `tilt`, status `calib`).

## 1. Flash the band (once, after the re-wiring)

```powershell
cd firmware
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e armband_kit -t upload   # add --upload-port COM8 with several boards
cd ..
```

A new flash keeps the stored calibration (same partition table). `calib clear` erases it.

## 2. Calibrate (about 1 minute)

The presenter wears the band on the upper arm, as it will be worn in the demo. Keep the arm the same way in
each posture every time: posture is "which of the calibrated arm directions is the arm in now".

Without this step the kit band (`armband_kit` firmware) still reports `pose` / `tilt` from built-in references:
the stand / sit / lie directions of the kit band arm-fab0 (ALGORITHMS.md section 17). They fit when the band
is worn the same way (same arm, same side out); calibrating the presenter is still the reliable way, and any
calibrated pose replaces all three.

| posture | how | why |
|---|---|---|
| stand | stand straight, arms relaxed and hanging at the sides | the reference: `tilt` is measured from it |
| sit | sit on a chair, hands resting on the thighs (or on the desk, if that is how you will sit in the demo) | the upper arm leans forward ~25-45 deg |
| lie | lie on the back (or on a table / the floor), arms beside the body | the upper arm is horizontal |

Hold still for the 5 s of each capture (normal breathing is fine; talking with the hands is not).
Do `stand` first.

**A. From the PC (recommended at the stand).** Hub running (`hub.py --serial COM8` or `--mqtt`), then from
`armband-system\hub`:

```powershell
& $py tools\band_calibrate.py                 # stand, sit, lie, then a live check of each posture
& $py tools\band_calibrate.py --dev arm-01    # when the hub knows several armbands
& $py tools\band_calibrate.py --serial COM8   # no hub: straight over USB (close the hub / monitor first)
```

The tool says what to do, sends `calib <pose>`, waits for the band's answer, offers a retry and, at the end,
watches the live `pose` while the person takes each posture again. Enter = go, `s` = skip, `q` = quit,
Ctrl+C = cancel the capture on the band. `--show` lists what is stored, `--clear` erases it, `--check-only`
runs only the live check. `--help` for the rest.

**B. Without a PC: hold the button 6 s.** With no alarm sounding and no fall flow running, hold the band
button. At 3 s the OLED shows `CAL?   3` ("Keep holding for calibration"); keep holding until it switches to the wizard
(release earlier = nothing happens). The band then asks for each posture on the OLED:

1. `STAND? 6`, "Stand up, arms relaxed at side": 6 s to get into the posture (2 short beeps).
2. `STAND  5`, "hold still 5 s": the capture (1 beep at the start, 2 short beeps = ok, 1 long low beep =
   failed, it then asks again; 2 retries per posture).
3. The same for `SIT?` and `LIE?`. `CAL DONE` + 3 short beeps at the end.

Hold the button 3 s during the wizard to stop it (`CAL STOP`). A short press and the double-click SOS keep
working as before outside the wizard; a hold that starts while help is raised only clears help.

**C. Hub API / dashboard console.** `POST /api/cmd` with `{"dev":"arm-01","cmd":"calib","pose":"stand"}`
(`sit`, `lie`, `wizard`, `show`, `clear`, `cancel`, ...). Answers arrive as `calib` events.

## 3. Check it

- Telemetry `pose` follows the person within about 3 s (1 s filter + 2 s hold); `tilt` ~0 standing,
  ~25-45 sitting, ~70-90 lying. Hub: `/api/state` or the live stream; serial: the telemetry lines.
- OLED activity row: `Act <level>  STD` / `SIT` / `LIE` / `?` (unknown).
- Status `calib`: `["stand","sit","lie"]`. `band_calibrate.py --show` asks for it.

## 4. Optional quick calibrations

| item | what to do | effect |
|---|---|---|
| `shade` then `sun` | `--steps shade,sun`: sensor in the room light, then a phone torch / desk lamp on the sensor (or real sun outside), 5 s each | the band's sun thresholds become shade + 60 % / + 40 % of the gap, so "in sun now" works on stage. `sun_min` still counts only with heat index >= 33 C. |
| `rest_hr` | `--steps rest_hr`: sit still 60 s with a good PPG contact | the median trusted HR becomes the resting HR (like the hub `profile` `hr_rest`; a later profile wins) |

## 5. When a step fails

| event detail | meaning | do |
|---|---|---|
| `<pose> fail moving` | the arm moved or turned during the 5 s | hold still, arm resting, then retry |
| `<pose> fail bad g` | gravity read outside 0.75..1.25 g | IMU range / wiring: check `acc` in telemetry (~1 g total at rest) |
| `<pose> fail no imu` | no IMU or it stopped | check the LIS3DHTR (I2C 0x19), reboot |
| `<item> fail busy` | a capture or the wizard is already running | wait, or `calib cancel` |
| `<item> fail fall` | a fall check / countdown / help is running | finish or cancel the fall flow first |
| `<item> fail removed` | the band thinks it is off the arm | wear it snugly; wait for `worn` |
| `... close to <pose> N deg` | two postures are almost the same arm angle | redo one of them with the arm clearly placed (hands on the thighs for sit) |
| `... unsaved` | not written to flash | works until reboot; re-flash if it repeats |
| `sun fail close to shade N mV` | sun was less than 200 mV brighter | use a brighter light, closer to the sensor |
| `rest_hr fail no hr n/N s` | fewer than 15 trusted HR seconds | better PPG contact, sit still, retry |
| `pose` stays `null` | nothing calibrated, band removed, or no IMU | calibrate; check `state` and `sensors.imu` |
| `pose` is `unknown` | the arm points far (> 35 deg) from every stored posture | normal for arm overhead / reaching; recalibrate if it stays while really sitting |

## 6. Honest limits

- One sensor on the upper arm: standing and sitting look the same when the arms are held the same way (arms
  hanging beside a stool reads `stand`). Calibrate with the arm positions you will use.
- `pose` is display and a hint only. Risk, alerts and the fall flow are unchanged; at a fall the band only logs
  `fall pose <pose> tilt <deg> (hint only)`.
- Recalibrate when the band is moved to the other arm or rotated on the arm.
- The simulator starts pre-calibrated (`--no-calib` to start empty, `--cal-file PATH` to keep it between runs).
