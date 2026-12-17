# Wiring, flashing and first power-on (real ESP32 boards)

Firmware side: `firmware/src/drivers/` (drivers), `firmware/src/armband_main.cpp`,
`robot_main.cpp`, `bringup_main.cpp`. Pins and addresses live in the PINS section of
`firmware/include/config.h`; every value there can be overridden with a build flag.

Rule for the whole page: **all sensors run on 3V3**, all grounds are common, and nothing
that moves (motor, fan) is driven straight from a GPIO pin.

## 1. Board pin maps

Pad names are the labels printed on the XIAO. GPIO numbers were checked against the
variant files of the Arduino-ESP32 core used by PlatformIO (`variants/XIAO_ESP32C3/pins_arduino.h`,
`variants/XIAO_ESP32S3/pins_arduino.h`).

| Signal | XIAO ESP32-C3 (env `armband`, `robot`, `bringup`) | XIAO ESP32-S3 (env `armband_s3`, `robot_s3`, `bringup_s3`) |
|---|---|---|
| I2C SDA (all I2C sensors) | D4 = GPIO6 | D4 = GPIO5 |
| I2C SCL (all I2C sensors) | D5 = GPIO7 | D5 = GPIO6 |
| DS18B20 data (OneWire) | D3 = GPIO5 | D3 = GPIO4 |
| Motor driver (armband) / fan driver (robot) | D2 = GPIO4 | **D1** = GPIO2 |
| Battery divider (optional) | **D1/A1 = GPIO3** (never A0) | A0 = GPIO1 |
| 3V3 out / GND / 5V (USB) | 3V3, GND, 5V pads | 3V3, GND, 5V pads |
| LiPo | BAT+ / BAT- pads on the back | BAT+ / BAT- pads on the back |

Strapping pins (read at reset; no outputs on them):
- C3: GPIO2 (A0), GPIO8 (D8), GPIO9 (D9, BOOT button). GPIO2 must read HIGH at every
  reset (SPI boot), and the XIAO does not pull it up. A battery divider on A0 would hold it
  at 1.65-2.1 V, below the 2.475 V needed for a high, and a brownout reset (low battery) also
  latches the strapping pins: the board could fail to boot or flash exactly when the battery
  is low. So the C3 battery divider goes on **D1/A1 = GPIO3** (ADC1_CH3, not a strapping
  pin, free in the C3 map; `PIN_BAT_ADC 3`). Leave A0 unconnected, or give it a 10 kOhm
  pull-up to 3V3. (ESP32-C3 datasheet v1.2, strapping pins table and reset types.)
- S3: GPIO0 (BOOT button), GPIO3 (= pad D2), GPIO45, GPIO46. That is why the S3 motor/fan
  driver moves from D2 to **D1**. To keep one harness for both boards, build the S3 with
  `-DPIN_VIBRATOR=3 -DPIN_FAN_PWM=3` (works in practice, but it is a strapping pin).

Both XIAO boards have **no PCB antenna**: screw the small U.FL antenna on before using Wi-Fi.

### Seeed XIAO expansion board (S3): buzzer, button, OLED

Board parts used by the armband (2026-12-16): passive buzzer on **A3 = GPIO4**, user
button on **D1 = GPIO2** (to GND, active low, internal pull-up), SSD1306 128x64 OLED at
**0x3C** on the shared I2C bus (found by a probe at boot), real-time clock at 0x51 (not used).

**Light sensor + motor + buzzer + button together** (sun-exposure rule, ALGORITHMS.md
section 16). The Grove Light Sensor v1.2 is analog and needs an ADC1 pin (ADC2 does not
work while Wi-Fi is on). On this board the only free ADC1 pin with a Grove port is
**A0/D0 = GPIO1** (GPIO2 = button, GPIO3 = strapping pin + microSD CS, GPIO4 = buzzer,
GPIO5/6 = I2C, GPIO7/8/9 = microSD SPI with no Grove port; D6/D7 have no ADC). So the
light sensor takes the A0/D0 port and the **motor moves to the UART Grove port, D7 = GPIO44**:

```
PLATFORMIO_BUILD_FLAGS="-DPIN_VIBRATOR=44 -DPIN_FAN_PWM=44 -DPIN_BAT_ADC=3 -DPIN_LIGHT_ADC=1"
```

| Part | Port | Pin |
|---|---|---|
| Grove Light Sensor v1.2 | A0/D0 Grove port | GPIO1 (ADC1_CH0), `PIN_LIGHT_ADC 1` |
| Motor driver (or Grove Vibration Motor) | UART Grove port | D7 = GPIO44, `PIN_VIBRATOR 44` |
| Buzzer / button | on the board | A3 = GPIO4 / D1 = GPIO2 (defaults) |

- **Not D6 = GPIO43** for the motor: it is U0TXD, and the ROM prints its boot log there at
  every reset, so the motor would buzz at each boot. `Serial` is the USB port
  (`ARDUINO_USB_CDC_ON_BOOT=1`), so GPIO43/44 are otherwise free.
- **Which Grove wire is D7?** The Seeed wiki does not say which wire of the UART port
  carries D6 and which D7. Check with a meter (continuity from the wire to the XIAO's D7
  pad) before you connect. A Grove module puts its signal on the yellow wire; if yellow is
  D6 on your board, use a Grove-to-jumper cable and take the signal from the D7 wire.
- **Power-on twitch.** GPIO44 is an input during boot and may carry the chip's weak pull-up
  until the firmware drives it low (a few hundred ms). With the 100 kOhm base pull-down of
  section 4 the transistor may let a few mA through: if the motor hums at power-on, use a
  10 kOhm pull-down from the base (or the Grove module's SIG) to GND instead.
- Status line at boot: `motor: on, light sensor: on (sun exposure)`; status `io.vib` true,
  telemetry `sensors.light` true.

Older kit build (light sensor on D0 and no motor; the buzzer plays the alerts):

```
PLATFORMIO_BUILD_FLAGS="-DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1 -DPIN_BAT_ADC=3 -DPIN_LIGHT_ADC=1"
```

With the motor and fan moved off D1 like this, `armband_s3` and `bringup_s3`
(`-DSAFEDOR_EXPANSION_UI=1` in platformio.ini) turn the buzzer (`PIN_BUZZER` 4) and the
button (`PIN_BUTTON` 2) on by default and the DS18B20 pin off (`PIN_ONEWIRE` -1: GPIO4 is
also the S3 DS18B20 pin D3). No extra flags; the old explicit
`-DPIN_BUZZER=4 -DPIN_BUTTON=2 -DPIN_ONEWIRE=-1` give the same build. Status `io` then
reports `buzzer` and `button` true (`vib` false while the light sensor sits on the motor
pin, as in the older kit build). Without the light sensor drop `-DPIN_LIGHT_ADC=1` and use
`-DPIN_VIBRATOR=1 -DPIN_FAN_PWM=1` (motor on D0 again). The robot envs never take
these defaults: `robot_s3` with the same flags keeps its globe on D3 (test/test_pins checks
all three cases). `config.h` stops the build with an `#error` on any pin clash.
`bringup_s3` with the same flags also checks the buzzer, button and OLED. What the band does
with them: ALGORITHMS.md section 15 and the fall flow in section 3.

### Kit band with every part (2026-12-17): heart rate + vibration motor added

The team band now carries the heart-rate sensor (MAX30102) and a vibration motor as well.
Two envs have every kit pin built in, so no `PLATFORMIO_BUILD_FLAGS` line is needed
(clear it first if your PowerShell window still has one: `Remove-Item Env:PLATFORMIO_BUILD_FLAGS`):

```powershell
cd firmware
pio run -e bringup_kit -t upload    # wiring check: I2C scan, every reading once a second, motor keys
pio device monitor                  # Ctrl+C to quit
pio run -e armband_kit -t upload    # the band firmware
```

| Part | Where | Pin / address |
|---|---|---|
| MAX30102 heart rate (PPG) | jumper wires to the header sockets: VIN -> 3V3, GND -> GND, SDA -> D4, SCL -> D5 (INT not used) | I2C 0x57 |
| Grove LIS3DHTR accelerometer, Grove DHT20 air | the two Grove I2C ports | 0x19, 0x38 |
| OLED, buzzer, button | on the expansion board | 0x3C, A3 = GPIO4, D1 = GPIO2 |
| Grove light sensor | A0/D0 Grove port | GPIO1 |
| NTC skin thermistor (100 kOhm to GND) | header socket D8 | GPIO7 |
| Vibration motor | UART Grove port, the D7 wire | GPIO44, HIGH = vibrate |
| Battery check pin | D2 (keeps D0 for the light sensor) | GPIO3 |

**Heart rate (MAX30102).** Code was already in the firmware (`src/drivers/max30102_ppg.*`,
beat finder `lib/core/ppg_hr.*`); `armband_kit` starts it at boot.
- Plug it in **before** power-on: the band looks for sensors once, at boot (reset after plugging in).
- Purple module: read the 1.8 V pull-up caveat in section 3. Symptom: the scan finds
  the other parts but not 0x57, or the bus hangs when it is plugged in.
- Window flat on the skin of the upper arm, no gap, covered from outside light (black tape or foam).
- `bringup_kit` prints `PPG ... on skin` and, after 10-15 s held still, `HR xx bpm`.
  Compare with a pulse count at the wrist. No HR: raise the LED current with
  `-DPPG_LED_AMPLITUDE=0x5F` (then `0x7F`); IR near 262143 (saturated): lower it or shade it.
- On the band: telemetry `sensors.ppg` true, `hr` / `hr_q` / `hr_ok`. `hr` is `null` while
  the arm moves a lot (`hr_ok` false): that is by design, a moving arm gives false beats.
  Then measure resting HR (5 min seated) and send it in the dashboard Controls (`profile`).

**Vibration motor.** Every common kind is driven the same way (pin HIGH = vibrate), so
the firmware needs no change for the kind you have. Only the wiring differs:

| What you have | Wire it |
|---|---|
| Module with 3 pins (VCC, GND, IN or SIG or S), motor on the board | IN -> D7 wire, VCC -> 3V3, GND -> GND. The module's own transistor carries the motor current |
| Bare coin motor, 2 wires (red, blue) | Never straight to a pin: transistor + diode of section 4, with D7 (GPIO44) in place of D2 |
| Grove Vibration Motor | Grove cable into the UART Grove port. Its signal is the yellow wire: it must land on D7 |

- Which wire of the UART Grove port is D7: check with a meter first (section 1 above).
  Never use D6 (GPIO43): the boot log would buzz the motor at every reset.
- Module buzzes all the time and goes quiet on alerts: it is active-low. Add
  `-DVIB_ACTIVE_HIGH=0` (for example `$env:PLATFORMIO_BUILD_FLAGS = "-DVIB_ACTIVE_HIGH=0"`, it adds to the env's flags).
- A board with a blue trimmer and a metal can or spring (SW-420, 801S) is a vibration
  **sensor**, not a motor: it cannot buzz and this firmware does not read it.
- Test: in `bringup_kit` you feel 3 short pulses at boot, and `v` + Enter gives a 0.5 s pulse.
  On the band: paste `{"v":1,"type":"cmd","cmd":"vibrate","pattern":"test"}` in the monitor,
  or press **Vibrate** on the dashboard card. Boot log `motor: on`, status `io.vib` true.
- The XIAO must not reset when the motor starts; if it does, add 100 uF across 3V3/GND near the motor.

## 2. Wiring per module (armband, XIAO ESP32-C3)

| Module | Module pin | Goes to | Notes |
|---|---|---|---|
| MAX30102 (PPG) | VIN | 3V3 | Purple module: see the 1.8 V pull-up caveat (section 3) |
| | GND | GND | |
| | SDA / SCL | D4 / D5 | |
| | INT | not connected | the firmware polls the FIFO |
| MAX30205 (skin temp) | VCC | 3V3 | Metal side against the skin |
| | GND | GND | |
| | SDA / SCL | D4 / D5 | |
| | A0 A1 A2 | GND (module default) | address 0x48; other strap = set `I2C_ADDR_MAX30205` |
| | OS | not connected | |
| MPU6050 (GY-521) | VCC | 3V3 | module LDO is fine at 3V3 |
| | GND | GND | |
| | SDA / SCL | D4 / D5 | |
| | AD0 | not connected (pulled low on the module) | 0x68; AD0 to 3V3 gives 0x69 (also found) |
| | INT, XDA, XCL | not connected | |
| SHT31 (air temp/RH, optional on the band) | VIN | 3V3 | on the band: outer face, vented and shaded (see below) |
| | GND | GND | |
| | SDA / SCL | D4 / D5 | |
| | ADR | not connected | 0x44; ADR to 3V3 gives 0x45 (also found) |
| DS18B20 waterproof (globe, on the armband and on the robot) | red | 3V3 | no parasite power: VDD must be wired |
| | black | GND | |
| | yellow (data) | D3 | **4.7 kOhm from data to 3V3** (pull-up) |
| Coin motor driver | see section 4 | D2 | never connect the motor to D2 directly |
| Battery divider (optional) | see section 6 | **D1** (A1) | then set `BAT_ADC_ENABLED 1`; never on A0 (strapping pin) |
| LiPo 3.7 V 500 mAh | red / black | BAT+ / BAT- | **check polarity first** (section 6) |

The robot (XIAO ESP32-C3) uses the same SHT31 + DS18B20 wiring, plus the fan driver on D2
(section 5). The S3 armband and S3 robot (`robot_s3`) are the same with the S3 column of
section 1.

**SHT31 on the band.** Unshielded on a TPU band against 35-36 C skin in the sun it can read
2-4 C high, and the heat index then reads high (about +4 C for +3 C). Put it on the outer
face of the case with vent holes and a small white shade, away from the skin, or leave it off
the band and use the robot's shaded SHT31 (an armband without SHT31 takes the site values).
Check it once against a shaded reference thermometer.

**Globe ball size.** The firmware converts the ball reading to the 150 mm WBGT globe (ISO
7726). Set `GLOBE_DIAMETER_M` in config.h to the ball you use (0.040 = ping-pong ball).

## 3. I2C bus and addresses

| Address | Part | Conflict? |
|---|---|---|
| 0x57 | MAX30102 | fixed |
| 0x48 | MAX30205 (0x48..0x4F by A0-A2) | no |
| 0x68 (0x69) | MPU6050 (AD0) | no |
| 0x44 (0x45) | SHT31 (ADR) | no |
| 0x19 (0x18) | LIS3DH, kit Grove accelerometer | no |
| 0x38 | DHT20, kit Grove air sensor | no |
| 0x3C / 0x51 | expansion board OLED / clock | no |

No two parts share an address, so all of them sit on the same two wires (D4/D5).
The kit band (MAX30102 + LIS3DH + DHT20 + OLED) has no clash either.

- **Pull-ups.** Every breakout already has its own SDA/SCL pull-ups. Four modules in parallel
  give about 1.5-2.5 kOhm, which is fine at 3V3 and 400 kHz. Do not add more. With long or
  thin wires, drop to 100 kHz: `-DI2C_CLOCK_HZ=100000`.
- **MAX30102 purple module, 1.8 V pull-up caveat.** The common purple MAX30102 board has
  1.8 V and 3.3 V regulators, and on many versions its 4.7 kOhm SDA/SCL pull-ups go to the
  **1.8 V** rail. An ESP32 input needs about 2.5 V (0.75 x 3V3) to read a reliable high, so
  the bus may fail or work only sometimes. Fixes, best first: (a) if the board has a solder
  jumper to choose the pull-up voltage, set it to 3.3 V; (b) remove its three 4.7 kOhm
  pull-up resistors (the other modules' pull-ups to 3V3 then hold the bus). Symptom: the
  bring-up scan finds the other parts but not 0x57, or the whole bus hangs when it is plugged in.
- **Light.** The MAX30102 needs to touch the skin with no gap, and outside light must be
  blocked (black foam or tape around the window). Sunlight saturates the IR channel.

## 4. Coin vibration motor driver (armband)

A 3 V coin motor draws about 60-90 mA (more at start). A GPIO pin can source only a few mA
safely, so a transistor switches the motor and a diode catches the voltage spike when it
turns off.

Option A, NPN transistor (S8050 or 2N2222):

```
 3V3 ────────┬─────────────┐
             │             │
         motor (+)     1N4148 cathode (striped end)
           MOTOR           │ (diode across the motor)
         motor (-)     1N4148 anode
             │             │
             ├─────────────┘
             │
             C  collector
 D2 ─ 1k ─── B  base        S8050 / 2N2222 (NPN)
             E  emitter
             │
 GND ────────┘
```

- Base resistor 1 kOhm: (3.3 - 0.7) V / 1 kOhm = 2.6 mA base current, enough to saturate
  the transistor at 90 mA motor current.
- Flyback diode 1N4148 across the motor: cathode (striped end) to 3V3, anode to the collector.
- Check the transistor's pinout in its datasheet (S8050 and 2N2222 TO-92 pinouts differ by maker).
- **Base pull-down 100 kOhm from base to emitter/GND (required).** GPIO4 is a floating input
  during reset, flashing and the USB wait at boot; without the pull-down the base floats and
  the motor can buzz. (The firmware also switches the motor pin low before anything else.)
- **100 uF + 100 nF across 3V3/GND near the motor (required).** The motor start current
  (60-90 mA and more at inrush) shares the XIAO 3V3 regulator (500 mA max) with Wi-Fi TX peaks
  (about 335 mA); without the capacitors the sensors can brown out and the PPG gets noisy.

Option B, logic-level N-MOSFET (AO3400, SOT-23): D2 -> 100 Ohm -> gate, 100 kOhm gate to GND
(keeps the motor off at reset), source to GND, drain to motor (-), motor (+) to 3V3, same
1N4148 across the motor.

`VIB_ACTIVE_HIGH 1` (config.h): GPIO high = motor on, for both options.

## 5. Fan driver (robot)

Same low-side switch as Option B, driven with 25 kHz PWM (LEDC) on D2:

```
 +5 V (USB 5V pad or battery pack) ──┬────────────┐
                                     │            │
                                  fan (+)     diode cathode (striped end)
                                    FAN           │  1N5819 (1N4148 if the fan draws < 200 mA)
                                  fan (-)     diode anode
                                     │            │
                                     ├────────────┘
                                     │
                                   drain
 D2 ─ 100 Ohm ─┬────────────────── gate     AO3400 (logic-level N-MOSFET)
               │                   source
            100 kOhm                 │
               │                     │
 GND ──────────┴─────────────────────┘   (common ground with the XIAO)
```

`setPercent(0..100)` sets the duty cycle. The fan runs only in mode `cooling` (`ROBOT_FAN_COOL_PCT`).

On a XIAO ESP32-S3 (spare kit board) flash `-e robot_s3`: the fan gate goes on **D1 = GPIO2**
instead of D2 (GPIO3 is a strapping pin on the S3).

## 6. LiPo and battery divider

- **LiPo polarity: check before you plug in.** JST-PH battery plugs are wired both ways by
  different sellers. Measure with a multimeter: the battery's + must go to the XIAO's BAT+
  pad. Reversed polarity destroys the charger chip at once. Solder the wires, insulate the
  pads, and never short the LiPo.
- The XIAO charges the LiPo from USB on its own. 500 mAh is fine.
- **Battery divider (optional, for `bat_v`)**:

```
 BAT+ ── 200 kOhm ──┬── 200 kOhm ── GND
                    │
                    ├── 100 nF ── GND   (required: the divider is a 100 kOhm source)
                    │
                  ADC pin       C3: D1/A1 = GPIO3      S3: A0 = GPIO1
```

  V_bat = 2 x V_pin (`BAT_DIVIDER_RATIO 2.0`). 4.2 V gives 2.1 V on the pin, inside the ADC
  range. On the C3 never use A0 (GPIO2 is a strapping pin, section 1).
  The divider draws about 10 uA all the time. After fitting it, build with
  `BAT_ADC_ENABLED 1` (config.h or `-DBAT_ADC_ENABLED=1`); readings below 2.5 V or above
  4.5 V are sent as `null`.

## 7. Wi-Fi + MQTT

- Copy `firmware/include/secrets.example.h` to `firmware/include/secrets.h` (gitignored) and
  fill in Wi-Fi name, password and the laptop's IP as `MQTT_HOST`. Without `secrets.h` the
  firmware builds and runs in **Serial-only** mode (`python hub.py --serial COM5`).
- **2.4 GHz only.** The ESP32-C3/S3 radios do not see 5 GHz networks.
- **Venue Wi-Fi usually has client isolation** (devices cannot reach each other) or a login
  page. Use a phone hotspot for the laptop and all boards (iPhone: "Maximize Compatibility";
  Android: 2.4 GHz band).
- Topics: `safedor/v1/<dev>/telemetry|event|status` (status retained, Last Will
  `online:false` retained), commands on `safedor/v1/<dev>/cmd`, site environment on the
  retained `safedor/v1/site/env` (armbands only). Broker, firewall and hub: `docs/HUB.md` section 10.
- Device id: `arm-xxxx` / `robot-xxxx` from the last 2 bytes of the MAC, printed in the boot
  banner. For a fixed name add `-DDEVICE_ID=\"arm-02\"` to that env's `build_flags` in
  `platformio.ini` (one per board you flash). **Not in `secrets.h`**: that file is shared by
  every env, so the robot would get the same id and the same MQTT client id (the broker then
  drops one, both reconnect, and the hub mixes robot data into arm-02). The firmware ignores a
  `DEVICE_ID` whose prefix does not match the role (`arm-` / `robot-`) and logs it.
- Wi-Fi and MQTT run in their own FreeRTOS task with reconnect backoff (Wi-Fi 15 s ... 120 s,
  MQTT 1 s ... 60 s), so a missing broker never stalls the sensor loop.

## 8. Flash and monitor

PlatformIO Core (open source). If `pio` is not on PATH, use
`%USERPROFILE%\.platformio\penv\Scripts\pio.exe` instead.

```powershell
cd firmware
pio run -e bringup -t upload       # XIAO ESP32-C3 bring-up (S3: -e bringup_s3)
pio device monitor                 # 115200 baud; Ctrl+C to quit
pio run -e armband -t upload       # armband firmware (S3: -e armband_s3)
pio run -e robot -t upload         # robot firmware (S3: -e robot_s3)
pio device list                    # which COM port is the board
```

- If upload cannot connect: hold **BOOT**, tap **RESET**, release BOOT, upload again, then tap RESET.
- The platform (espressif32 6.13.0, Arduino core 2.0.17) and every library are pinned in
  `platformio.ini`, so every teammate builds the same code. The ESP32 runs at 80 MHz
  (`board_build.f_cpu`), which is enough and saves current.
- Only one program can open a COM port: close the monitor before `hub.py --serial COMx`.
- In the armband monitor you can paste a command line, e.g.
  `{"v":1,"type":"cmd","cmd":"vibrate","pattern":"test"}` then Enter.

## 9. First power-on checklist (bring-up env)

Do this for each part the day it arrives, one part at a time, before building the band.

1. **USB only, nothing wired.** `pio run -e bringup -t upload`, then `pio device monitor`.
   You see the banner, an empty I2C scan, "no device" on OneWire, and every driver FAIL. Good:
   the board and the USB cable work.
2. **Power off. Add one I2C module** (3V3, GND, D4, D5). Power on (press RESET, or type `s`
   in the monitor to rescan). The scan must list its address with the right name and the
   driver line must say OK. Repeat for each module: MAX30205 (0x48), MPU6050 (0x68),
   SHT31 (0x44), MAX30102 (0x57, last, because of the 1.8 V caveat).
3. **Readings look physical** (once per second):
   - SKIN: room temperature on the desk, rises to ~32-35 C when held against the arm.
   - IMU: |a| = 1.00 g +-0.05 lying still; motion rises when shaken. The gyro is in standby
     (`IMU_GYRO_ENABLED 0`, saves ~3.6 mA), so it prints 0 dps. A clone (WHO_AM_I not 0x68)
     must print "accel DLPF set via 0x1D"; if it says the write failed, its accelerometer is
     unfiltered (~218 Hz) and hammer vibration will alias into act / fall detection.
   - **6-position accel check** (for `ACC_OFFSET_*` / `ACC_GAIN_*` in config.h): lay the
     module flat on each of its 6 faces and note the axis that points up/down (+1 g / -1 g).
     Offset = (up + down) / 2, gain = (up - down) / 2 per axis. An uncalibrated MPU6050 can be
     +-50 mg (X/Y), +-80 mg (Z) off. The firmware also learns the static |a| from still
     seconds, so small offsets do no harm.
   - AIR: plausible room temperature / humidity; breathing on it raises RH.
   - PPG: about 25 sps and lost 0. On the desk "OFF SKIN"; pressed on the upper arm, IR rises
     well above 20000 counts. Hold still 10-15 s: HR appears and should match a finger
     pulse count. If HR never appears, raise `PPG_LED_AMPLITUDE` (0x3F -> 0x5F -> 0x7F);
     if IR sits near 262143 (saturated), lower it or shade the sensor.
4. **DS18B20**: add the 4.7 kOhm pull-up first, then the probe. OneWire search must show
   one ROM starting with 28 and no CRC error; GLOBE follows a warm hand. Not "PARASITE".
5. **Motor**: build the transistor circuit (section 4). At boot you feel 3 short pulses;
   type `v` for a 0.5 s pulse. The XIAO must not reset when the motor starts (if it does,
   add the 100 uF capacitor).
6. **Robot fan**: build section 5, type `f` for a 0-100-0 % ramp.
7. **Battery**: check the LiPo polarity, solder it, unplug USB: the board keeps running.
   With the divider fitted (C3: on D1), BAT shows 3.6-4.2 V and the line names the pin
   (`BAT GPIO3 ...` on the C3).
   **Measure the current** with a USB power meter (or a meter in series with the LiPo) while
   the `armband` firmware runs with Wi-Fi: expected about 23-28 mA on the C3 at 80 MHz with the
   gyro in standby and the red LED off (500 mAh -> 15-18 h); the S3 draws more. Write the
   number down: it decides whether one LiPo covers a 10 h shift.
8. **Wi-Fi**: create `secrets.h`, re-flash bringup, type `w`: it should print the Wi-Fi IP,
   RSSI and "mqtt up" (broker running on the laptop).
9. **Real firmware**: flash `armband`, open the monitor: a `boot` event, a `status` and a
   `telemetry` JSON line every 2 s with `"sensors":{...}` true for each fitted part. Then
   close the monitor and run the hub (`--serial COMx` or `--mqtt`).

## 10. Troubleshooting

| Symptom | Likely cause |
|---|---|
| I2C scan empty | SDA/SCL swapped, no 3V3, or a module with a shorted pin holding the bus low (unplug one by one) |
| Bus works until the MAX30102 is plugged in | 1.8 V pull-ups on the purple module (section 3) |
| PPG `lost` keeps rising | loop stalled > 1.28 s (should not happen; report the log) |
| HR null all the time on the arm | LED current too low, light leak, sensor not pressed on the skin, or the arm moving (hr_ok is false while moving: by design) |
| DS18B20 reads -127 / CRC bad | missing 4.7 kOhm pull-up or data on the wrong pad |
| DS18B20 reads exactly 85.0 | power-on value: conversion never ran (VDD not wired / parasite mode); the firmware drops it |
| Board resets when the motor runs | no flyback diode, motor wired to the GPIO, or 3V3 dips: fit the 100 uF + 100 nF |
| `# ppg stale` / `# imu stale` in the log | the part stopped sending (brownout, loose wire): hr / act go null and the firmware re-initialises it every 5 s |
| C3 does not boot / flash with the battery divider | divider on A0 (GPIO2, strapping pin): move it to D1 |
| `act` too high at rest, falls detected while hammering | MPU-6500 clone without the 0x1D accel filter (bring-up line), or try `-DIMU_DLPF_CFG=5` (10 Hz) |
| No Wi-Fi | 5 GHz network, antenna not attached, wrong password, or captive portal |
| Wi-Fi up, MQTT "connect failed" | wrong `MQTT_HOST`, broker only on localhost, Windows firewall, or venue client isolation |
| No serial output after flashing | press RESET; the USB port re-enumerates after reset, reopen the monitor |
