# Reference snapshot

Copied from `../armband-system/` on 2026-12-16 22:24 by `tools/snapshot_reference.py`. Read only: do not edit here.
Every `reference/...:line` citation in this package points into these copies, so the line numbers stay
valid when the live firmware changes. Check for drift: `python tools/snapshot_reference.py --check`.

| File | Bytes | Modified | sha256 (first 16) | Why it is here |
|---|---|---|---|---|
| `firmware/lib/hal/hal.h` | 6739 | 2026-12-16 19:32 | `6d1d31de7605e789` | the hardware interface a port implements |
| `firmware/lib/core/alarm_ack.h` | 4655 | 2026-12-16 21:24 | `3ef5e89dc1bfc5af` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/armband_app.h` | 10346 | 2026-12-16 21:04 | `c175486462879364` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/core.h` | 386 | 2026-12-16 14:40 | `50bfe3860054b1df` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/core_est.h` | 9199 | 2026-12-16 07:30 | `49ce8f1ae548a33e` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/core_types.h` | 2310 | 2026-12-16 19:31 | `67f45b686d275c4c` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/fall_flow.h` | 8642 | 2026-12-16 21:24 | `695d2b9466334f4f` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/fall_tree.h` | 7099 | 2026-12-16 14:18 | `5335699785142fb8` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/fall_tree_model.h` | 2570 | 2026-12-16 14:05 | `da5350ee41dff7dd` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/heat.h` | 2913 | 2026-12-15 18:38 | `1723cee1f534633a` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/json_io.h` | 6059 | 2026-12-16 21:08 | `4b197e2e50e9cf16` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/motion.h` | 3681 | 2026-12-15 20:43 | `a3557d65f16cfa55` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/physio.h` | 2099 | 2026-12-15 18:59 | `2566b2e991735e46` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/ppg_hr.h` | 3823 | 2026-12-15 18:54 | `7f8daab1736b8e09` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/risk.h` | 5366 | 2026-12-16 19:31 | `bf1155c2ef666ffa` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/robot_app.h` | 2296 | 2026-12-15 18:45 | `b7a3f86e42ef4745` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/safeflow_monitor.h` | 3373 | 2026-12-16 15:41 | `39df9380070372d6` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/sensor_check.h` | 3995 | 2026-12-16 15:41 | `58c57af21d0052b9` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/sensor_decode.h` | 1375 | 2026-12-16 12:20 | `8bee574da1b5f858` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/sensor_pick.h` | 2453 | 2026-12-16 12:20 | `46bd995128470709` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/simple_body.h` | 2198 | 2026-12-16 14:29 | `74ff092444397645` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/sun_exposure.h` | 3542 | 2026-12-16 19:31 | `e9cb8bed91b960d2` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/task_core.h` | 3334 | 2026-12-16 15:41 | `073c0117664f1a84` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/task_model.h` | 2381 | 2026-12-16 15:41 | `bd38fce622af4aee` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/virtual_worker.h` | 3707 | 2026-12-16 14:30 | `2be944cfa84c7dd0` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/wear_state.h` | 2441 | 2026-12-15 18:40 | `32323ab83d01f0e8` | device logic (portable C++14, needs ArduinoJson 7) |
| `firmware/lib/core/alarm_ack.cpp` | 3578 | 2026-12-16 21:24 | `3a3fab3f8f479250` | device logic |
| `firmware/lib/core/armband_app.cpp` | 46420 | 2026-12-16 21:24 | `f61919ea53b1f470` | device logic |
| `firmware/lib/core/core_est.cpp` | 15720 | 2026-12-16 05:01 | `d1c8c1712a98309d` | device logic |
| `firmware/lib/core/core_types.cpp` | 3350 | 2026-12-16 19:31 | `4a9be5ef6bc2fa2f` | device logic |
| `firmware/lib/core/fall_flow.cpp` | 8103 | 2026-12-16 21:24 | `08a400efccf77192` | device logic |
| `firmware/lib/core/heat.cpp` | 3774 | 2026-12-15 18:38 | `ff01f798ed6ff8ea` | device logic |
| `firmware/lib/core/json_io.cpp` | 13125 | 2026-12-16 21:08 | `17a2363d49b1af47` | device logic |
| `firmware/lib/core/motion.cpp` | 5750 | 2026-12-15 18:39 | `6583748132390cbc` | device logic |
| `firmware/lib/core/physio.cpp` | 1049 | 2026-12-15 18:59 | `e39bb3966e9f7e32` | device logic |
| `firmware/lib/core/ppg_hr.cpp` | 9047 | 2026-12-15 18:55 | `86088a16dae81b45` | device logic |
| `firmware/lib/core/risk.cpp` | 8858 | 2026-12-16 19:31 | `a3f004c8bb3702f1` | device logic |
| `firmware/lib/core/robot_app.cpp` | 7512 | 2026-12-15 18:45 | `5ddeba46c9374221` | device logic |
| `firmware/lib/core/safeflow_monitor.cpp` | 1450 | 2026-12-16 15:41 | `95febbe27387a346` | device logic |
| `firmware/lib/core/sensor_decode.cpp` | 1556 | 2026-12-16 12:20 | `f3f020b8cdc13ef7` | device logic |
| `firmware/lib/core/sun_exposure.cpp` | 4194 | 2026-12-16 19:35 | `8bcac2448d03313c` | device logic |
| `firmware/lib/core/virtual_worker.cpp` | 2521 | 2026-12-16 14:30 | `3dcb8c33aadb0455` | device logic |
| `firmware/lib/core/wear_state.cpp` | 2436 | 2026-12-15 18:40 | `fb6e3cbd69b2d491` | device logic |
| `firmware/include/config.h` | 50337 | 2026-12-16 21:23 | `fc999d227faab37f` | every constant (periods, limits, pins, addresses) |
| `firmware/include/secrets.example.h` | 2167 | 2026-12-16 18:31 | `8b7614d6375c1188` | Wi-Fi / MQTT settings template |
| `firmware/platformio.ini` | 7205 | 2026-12-16 19:39 | `c1b203aa9b7598f0` | build envs and pinned library versions |
| `firmware/src/armband_main.cpp` | 5882 | 2026-12-16 19:33 | `fea619345081de13` | ESP32 armband entry: how the drivers are wired into hal.h |
| `firmware/src/drivers/actuators.cpp` | 1023 | 2026-12-15 17:08 | `af7ef06a416055d7` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/actuators.h` | 1296 | 2026-12-15 17:08 | `10ea962a6e6f0499` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/board.cpp` | 1676 | 2026-12-16 18:31 | `368f6a8e2bafc33b` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/board.h` | 735 | 2026-12-15 17:10 | `08ef8c6e2d9440a3` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/button_gpio.cpp` | 601 | 2026-12-16 14:28 | `1d7ed874aff402de` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/button_gpio.h` | 975 | 2026-12-16 14:28 | `6b4e1f1230e59a15` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/buzzer_ledc.cpp` | 755 | 2026-12-16 14:28 | `f70e45a13c03177f` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/buzzer_ledc.h` | 892 | 2026-12-16 14:28 | `9d85cb14e8969d68` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/device_id.cpp` | 961 | 2026-12-15 18:49 | `92fefcadf4c5b169` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/device_id.h` | 365 | 2026-12-15 18:49 | `bf5b171428c9a6d8` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/dht20_ambient.cpp` | 4847 | 2026-12-16 12:42 | `9cb6c3cbfc3207bf` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/dht20_ambient.h` | 2044 | 2026-12-16 12:42 | `ec93cc63c8634486` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/ds18b20_globe.cpp` | 1171 | 2026-12-15 17:02 | `e58bb8e874187eb6` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/ds18b20_globe.h` | 1016 | 2026-12-15 17:02 | `aa93b54192be4694` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/esp_clock.cpp` | 792 | 2026-12-15 17:02 | `8536d08b3018da59` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/esp_clock.h` | 697 | 2026-12-15 17:02 | `5a05fea0e93079c9` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/esp_output.cpp` | 1437 | 2026-12-15 17:10 | `b730157a99a6b5ca` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/esp_output.h` | 1029 | 2026-12-15 17:10 | `76211950d6cec6c2` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/esp_power.cpp` | 1030 | 2026-12-15 17:02 | `b2a2ba3415324054` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/esp_power.h` | 965 | 2026-12-15 17:02 | `ff5d8ea3e3cc9dd0` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/i2c_util.cpp` | 1796 | 2026-12-16 12:21 | `acf1de92063f4b67` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/i2c_util.h` | 653 | 2026-12-15 17:01 | `f98ac012c66ab6ab` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/light_adc.cpp` | 531 | 2026-12-16 19:33 | `e33228e4d500b8da` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/light_adc.h` | 746 | 2026-12-16 19:33 | `2d15b907df635c8b` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/lis3dh_imu.cpp` | 4060 | 2026-12-16 12:21 | `a1c450edecc66913` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/lis3dh_imu.h` | 1257 | 2026-12-16 12:20 | `13a4e9c4ad9762ba` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/max30102_ppg.cpp` | 4997 | 2026-12-15 18:49 | `adc8f8de7c5e073d` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/max30102_ppg.h` | 2036 | 2026-12-15 18:49 | `98811e9f6e1ec915` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/max30205_temp.cpp` | 1182 | 2026-12-15 17:01 | `d8ee85f580cde8db` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/max30205_temp.h` | 625 | 2026-12-15 17:01 | `922680e7ca2863f9` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/mpu6050_imu.cpp` | 4718 | 2026-12-15 18:48 | `a59e36a51ca607de` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/mpu6050_imu.h` | 1456 | 2026-12-15 18:48 | `f6bf029f1695149b` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/net_config.cpp` | 3102 | 2026-12-16 19:17 | `2b5caf8d0ac73001` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/net_config.h` | 1442 | 2026-12-16 18:28 | `e2a67de1c47158a7` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/net_link.cpp` | 22830 | 2026-12-16 19:19 | `e75dcd1cf417f1a6` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/net_link.h` | 5602 | 2026-12-16 19:19 | `042c276ba34906f8` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/oled_ssd1306.cpp` | 1437 | 2026-12-16 14:32 | `f144f22b09a155aa` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/oled_ssd1306.h` | 1179 | 2026-12-16 14:32 | `7c89ce3bf09ac32c` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/secrets_cfg.h` | 873 | 2026-12-16 18:31 | `6b265ef33b65620e` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/serial_lines.h` | 1143 | 2026-12-15 17:02 | `819d1f042f2ef5cd` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/sht31_ambient.cpp` | 640 | 2026-12-15 17:02 | `7c2e8082a9cd237c` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/src/drivers/sht31_ambient.h` | 734 | 2026-12-15 17:02 | `c92c07877a12ace2` | ESP32 (Arduino) drivers: sensors, Serial, Wi-Fi, MQTT, NTP |
| `firmware/lib/netcfg/netcfg.cpp` | 18880 | 2026-12-16 19:16 | `a9300aa6edb3cf76` | network settings: Serial-only netcfg commands, hub beacon parser, held events |
| `firmware/lib/netcfg/netcfg.h` | 11865 | 2026-12-16 19:16 | `882a7d649dd101de` | network settings: Serial-only netcfg commands, hub beacon parser, held events |
| `hub/hub.py` | 123834 | 2026-12-16 21:08 | `89c59ea3d69b2939` | the hub (cited for the MUST rules) |
| `hub/tools/hub_beacon.py` | 9381 | 2026-12-16 18:36 | `ee2afed9d66c18eb` | UDP beacon that tells boards the MQTT broker address (Wi-Fi run) |
| `hub/tools/band_netcfg.py` | 12544 | 2026-12-16 19:13 | `66feb713d3d58f58` | host tool for the Serial-only netcfg commands |
| `hub/run-wifi.ps1` | 22017 | 2026-12-16 19:15 | `42dcd8c6c28f2b63` | Wi-Fi run script: broker, hub, beacon, ports |
| `docs/DATA-CONTRACT.md` | 18105 | 2026-12-16 21:24 | `aee578b9a8ec0b18` | contract v1 |
| `docs/ALGORITHMS.md` | 127900 | 2026-12-16 21:08 | `87c1f503ea7f09ba` | every formula and threshold |
| `docs/ARCHITECTURE.md` | 10362 | 2026-12-16 07:30 | `3d8a77578dd85395` | core API |
| `docs/WIRING.md` | 21518 | 2026-12-16 19:38 | `b73132aca8a0d40e` | wiring, addresses, motor driver |
| `docs/HUB.md` | 56641 | 2026-12-16 19:42 | `3727738d9059d424` | hub CLI, broker setup, HTTP API |
| `docs/WIFI-RUN.md` | 7534 | 2026-12-16 20:13 | `084315f64945e8c7` | venue Wi-Fi run: MQTT, beacon, held and repeated events |
