# proxsim constants (generated from proxsim/params.py)

| name | value | unit | tag | source | note |
|---|---|---|---|---|---|
| `G` | 9.807 | m/s^2 | [std] | https://www.bipm.org/en/publications/si-brochure | standard acceleration of gravity (3rd CGPM 1901) |
| `KMH` | 0.2778 | (m/s)/(km/h) | [std] | https://www.bipm.org/en/publications/si-brochure | unit conversion km/h -> m/s |
| `V_H_WALK` | 1.6 | m/s | [std] | https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; https://arxiv.org/html/2412.10180v2 | ISO 13855 walking approach speed K = 1600 mm/s (used for S_h when healthy) |
| `V_H_REACH` | 2 | m/s | [std] | https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; https://arxiv.org/html/2412.10180v2 | ISO 13855 upper-limb approach speed K = 2000 mm/s (conservative option) |
| `A_H_DEFAULT` | 2 | m/s^2 | [est] | unverified | healthy worker accel bound for the reach disc (sudden step / dart) |
| `T_REACT_H_DEFAULT` | 1.25 | s | [paper] | https://doi.org/10.1207/STHF0203_1 | healthy worker reaction to the arm vibration (not used in S_p); = params_health.T_REACT_BASE (Green 2000 ~1.25 s unexpected signal, drivers; transfer to walkers is our estimate) |
| `C_HUMAN_BODY` | 0.5 | m | [est] | unverified | upper-arm tag to farthest body edge (other shoulder / outstretched hand) |
| `Q_ACC_WORKER` | 1 | (m/s^2)^2/Hz | [est] | https://arxiv.org/abs/1903.07933 | white-noise accel density for the CV worker model (research: 0.5-1 m/s^2 random accel) |
| `T_R_SENSE_UWB` | 0.3 | s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | UWB 10 Hz: measure + filter + send command |
| `T_R_SENSE_FTM` | 0.7 | s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | Wi-Fi FTM ~2 Hz (one FTM op ~636 ms) |
| `T_R_SENSE_BLE` | 1 | s | [est] | unverified | BLE RSSI needs averaging over several adverts |
| `TRACTOR_V_CRUISE` | 3.333 | m/s | [est] | https://core.ac.uk/download/84309799.pdf | 12 km/h field speed (field studies: ~2-11 km/h working, user says 5-12 km/h) |
| `TRACTOR_V_SLOW` | 1 | m/s | [est] | unverified | creep speed in SLOW |
| `TRACTOR_A_BRAKE` | 2.5 | m/s^2 | [est] | unverified | NO source gives a tractor decel in m/s^2 (https://rsa.ie/road-safety/road-users/agricultural/braking-laws-for-agricultural-tractors gives efficiency only). MEASURE IT |
| `TRACTOR_MU` | 0.5 | - | [est] | unverified | tyre-soil friction cap for braking (a <= mu g) |
| `TRACTOR_ACTUATOR_DELAY` | 0.2 | s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | valve / brake lag; with UWB gives T_r = 0.5 s as in research/29 |
| `TRACTOR_LENGTH` | 3.5 | m | [est] | unverified | small tractor footprint length |
| `TRACTOR_WIDTH` | 2 | m | [est] | unverified | small tractor footprint width |
| `TRACTOR_MASS` | 3000 | kg | [est] | unverified | for energy / momentum reporting |
| `TRACTOR_C_MARGIN` | 1 | m | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | implements / mirrors margin added to C |
| `ROBOT_V_CRUISE` | 0.5 | m/s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | own design speed |
| `ROBOT_V_SLOW` | 0.2 | m/s | [est] | unverified | creep speed in SLOW |
| `ROBOT_A_BRAKE` | 1 | m/s^2 | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | own design decel |
| `ROBOT_MU` | 0.6 | - | [est] | unverified | rubber wheel on concrete / packed soil |
| `ROBOT_ACTUATOR_DELAY` | 0.05 | s | [est] | unverified | relay drop-out + motor driver |
| `ROBOT_LENGTH` | 0.6 | m | [est] | unverified | footprint length |
| `ROBOT_WIDTH` | 0.5 | m | [est] | unverified | footprint width |
| `ROBOT_MASS` | 30 | kg | [est] | unverified | for energy / momentum reporting |
| `ROBOT_C_MARGIN` | 0.3 | m | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | fan / hose margin added to C |
| `LOAD_RADIUS` | 0.3 | m | [est] | unverified | half-size of a hanging load (bale, bucket) |
| `Z_SIGMA_K` | 3 | - | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | Z = Z_SIGMA_K * sigma_r + NLOS margin |
| `SIGMA_R_FLOOR` | 0.05 | m | [est] | unverified | floor on the filter sigma used in Z |
| `Z_NLOS_UWB` | 1 | m | [est] | https://arxiv.org/pdf/2104.11042 (body NLOS study; its abstract gives no metre figure: size unverified) ; https://arxiv.org/abs/2610.41799 | = uwb_twr.nlos_bias_max: worst body-block positive bias of the radio model (DW3000 unverified) |
| `Z_NLOS_FTM` | 3 | m | [est] | unverified | = wifi_ftm.nlos_bias_max: worst body-block / multipath over-read of the radio model |
| `Z_NLOS_BLE` | 1 | m | [est] | unverified | RSSI body loss (19-30 dB) multiplies the range by ~9-31: NO additive margin covers it. BLE RSSI is not a safety ranging method when the body can block the tag |
| `SLOW_FACTOR` | 1.5 | - | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | SLOW when r < SLOW_FACTOR * S_p |
| `TTC_STOP` | 1.5 | s | [paper] | FHWA-HRT-08-051, SSAM final report (Gettman et al. 2008): default TTC threshold 1.5 s (report not re-read here: unverified) ; https://arxiv.org/pdf/2010.10262 | FHWA SSAM TTC threshold; STOP also when TTC < T_r + T_s |
| `TTC_SLOW` | 4 | s | [paper] | https://arxiv.org/pdf/2010.10262 | upper end of the 1.5-4 s TTC range in the literature |
| `CLOSING_SPEED_FLOOR` | 0.01 | m/s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | TTC = gap / max(-rdot, floor) |
| `HYST_DIST` | 1 | m | [est] | https://www.nist.gov/publications/implementing-speed-and-separation-monitoring-collaborative-robot-workcells ; https://arxiv.org/pdf/2103.01818 | resume from STOP only when r > S_p + HYST_DIST ... |
| `HYST_TIME` | 2 | s | [est] | https://www.nist.gov/publications/implementing-speed-and-separation-monitoring-collaborative-robot-workcells ; https://arxiv.org/pdf/2103.01818 | ... continuously for HYST_TIME |
| `HYST_TIME_SLOW` | 1 | s | [est] | unverified | SLOW -> GO only after the GO conditions held this long (stops SLOW / GO chatter) |
| `SOURCE_TIMEOUT_UWB` | 0.5 | s | [est] | https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html | no fresh UWB range for 0.5 s (5 frames at 10 Hz) -> STOP (Nav2 default is 2.0 s) |
| `SOURCE_TIMEOUT_FTM` | 1.5 | s | [est] | https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html | 3 frames at ~2 Hz |
| `SOURCE_TIMEOUT_BLE` | 1.5 | s | [est] | https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html | several adverts |
| `GO_TIMEOUT` | 0.4 | s | [est] | https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/10278095 | actuator stops when no GO heartbeat for 0.4 s (research/29: 0.3-0.5 s) |
| `GO_HEARTBEAT_PERIOD` | 0.1 | s | [est] | unverified (own calc, research/29-human-machine-proximity-th.md) | GO sent every 100 ms |
| `DETECT_SHADOW_K` | 2 | - | [est] | unverified | guaranteed detection range of a BLE tag = range where RSSI with the worst body loss and DETECT_SHADOW_K sigma of shadowing still reaches the sensitivity (UWB / FTM: max_range) |
| `WATCH_RADIUS` | 20 | m | [est] | unverified | a worker lost while last seen inside max(WATCH_RADIUS, WATCH_SP_FACTOR * S_p) -> STOP |
| `WATCH_SP_FACTOR` | 2 | - | [est] | unverified | see WATCH_RADIUS |
| `REL_SIGMA_MAX_2D` | 1 | m | [est] | unverified | 2D check only when the vehicle-frame position 1-sigma (largest axis) is below this; a poorer fix gives no 2D test (the range-only S_p test covers every direction) |
| `SWEEP_DT` | 0.1 | s | [est] | https://docs.nav2.org/configuration/packages/collision_monitor/configuring-collision-monitor-node.html | time step of the swept footprint (Nav2 uses 0.1 s) |
| `SIM_DT` | 0.05 | s | [spec] | proximity-sim/SPEC.md (own design spec) | main loop tick |
| `VIZ_HZ` | 10 | Hz | [spec] | proximity-sim/SPEC.md (own design spec) | HTML replay frame rate (downsampled from the sim) |
| `NUISANCE_CLEAR` | 2 | m | [spec] | proximity-sim/SPEC.md (own design spec) | a STOP is a nuisance stop when the no-stop counterfactual clearance stays above this |
| `NUISANCE_HORIZON` | 8 | s | [est] | unverified | look-ahead of the no-stop counterfactual (vehicle keeps its pre-stop speed on its path) |
| `V_STOPPED` | 0.05 | m/s | [est] | unverified | vehicle counted as standing still below this |
| `FALL_DETECT_DELAY` | 1 | s | [est] | unverified | armband IMU fall detection latency (fall event after the body hits the ground) |
| `WALK_SPEED` | 1.3 | m/s | [est] | unverified | typical adult walking speed used to script workers (literature ~1.2-1.4 m/s, not re-read) |
| `SPRINT_SPEED` | 3.5 | m/s | [est] | unverified | panic run speed of an impaired worker |
| `MC_DEFAULT` | 10 | - | [est] | unverified | default Monte Carlo seeds per tech in tech_compare |
| `PENDULUM_L` | 2.5 | m | [spec] | proximity-sim/SPEC.md (own design spec) | scenario pendulum_load: hanging load length |
| `PENDULUM_PIVOT_X` | 2.5 | m | [est] | unverified | pivot of the hanging load ahead of the tractor centre (front loader boom tip) |
| `PENDULUM_A_BRAKE` | 6 | m/s^2 | [est] | unverified | brake capability in pendulum_load, so the friction cap mu g (~4.9) binds and a* < a_max shows |
| `TRACTOR_RX_INSET` | 0.1 | m | [est] | unverified | receivers mounted this far inside the footprint corners (front left / right) + rear centre |
| `TRACTOR_TURN_RADIUS` | 4 | m | [est] | unverified | min turning radius of a small tractor: path corners are rounded with this radius |
| `TURN_STEP_DEG` | 10 | deg | [est] | unverified | a rounded corner is drawn as straight steps of at most this heading change |
| `JOS3_COOL_GAP_MIN` | 10 | min | [est] | unverified | jos3_shift: 'after cooling' sample at least this long after the peak sample |
| `JOS3_COOL_DROP_M` | 0.3 | m | [est] | unverified | jos3_shift: 'after cooling' needs S_p this much below the peak, else the row is skipped |
| `JOS3_APPEAR_FACTOR` | 1.1 | - | [est] | unverified | jos3_shift crossings: worker steps out of the shed at this x the largest S_p of the shift, so every sampled minute starts outside its own ring and the ring size decides when it stops |
| `JOS3_FALL_LEAD_S` | 5 | s | [est] | unverified | jos3_shift: the extra crossing at an armband fall starts this long before the fall event |
| `V_H_BASE` | 1.6 | m/s | [std] | ISO 13855 K = 1600 mm/s walking / 2000 mm/s upper limbs (Pilz summary) https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; used as human speed in TUM SSM reachability, https://arxiv.org/html/2412.10180v2 | health: healthy, any activity -> v_h worst-case approach speed |
| `V_H_CONSERVATIVE` | 2 | m/s | [std] | ISO 13855 K = 1600 mm/s walking / 2000 mm/s upper limbs (Pilz summary) https://www.pilz.com/en-IE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855 ; used as human speed in TUM SSM reachability, https://arxiv.org/html/2412.10180v2 ; walk-run transition: https://www.wikipedia.org/wiki/Transition_from_walking_to_running , https://arxiv.org/html/2501.00720v1 | health: context only (not used in code) -> ISO 13855 upper-limb speed; also the usual walk-to-run transition ~2.0 m/s |
| `V_H_IMPAIRED_MAX` | 3 | m/s | [est] | unverified: a forensic summary gives running 1.5-4.0 m/s for pedestrians (search result, primary page not read); disoriented / irrational behaviour and hysteria are EHS signs: Casa et al. 2015, NATA position statement: exertional heat illnesses, J Athl Train 50(9):986-1000, https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891 (EHS = CNS dysfunction + core > 40.5 C; signs incl. disorientation, confusion, loss of balance, staggering, irrational behaviour, hysteria, collapse) | health: heat severity s_heat = 1 (very high strain / near heat stroke) -> v_h grows linearly to this: confused dart or panic run (a 3.5 m/s sprint, as in scenario panic_run, is OUTSIDE this envelope: there the TTC rule has to catch it) |
| `A_H_BASE` | 2 | m/s^2 | [est] | unverified (no source found for adult start-up accel) | health: healthy -> a_h worst-case start-up accel (reachable disc growth) |
| `A_H_DART_MAX` | 4 | m/s^2 | [est] | unverified | health: s_heat = 1, or cap for heat + heavy activity -> a_h grows linearly to this (sudden dart); also the cap |
| `A_H_HEAVY_ADD` | 0.5 | m/s^2 | [est] | unverified | health: act_lvl == heavy -> a_h + this (body already moving hard) |
| `T_REACT_BASE` | 1.25 | s | [paper] | Green 2000, How long does it take to stop?, Transportation Human Factors 2(3):195-216, https://doi.org/10.1207/STHF0203_1 (brake reaction ~0.75 s expected, ~1.25 s unexpected but common signal, ~1.5 s surprise; drivers, read via search summary) ; transfer from drivers to walking workers is our estimate | health: healthy -> t_react_h: vibration -> worker starts to move away |
| `T_REACT_TOUCH_SIMPLE` | 0.2 | s | [paper] | RT to touch ~155 ms, https://pmc.ncbi.nlm.nih.gov/articles/PMC6069424 ; vibrotactile ~195 ms, https://pmc.ncbi.nlm.nih.gov/articles/PMC10977079 ; tactile collision warnings beat visual (Scott & Gray 2008, Human Factors 50:264-275, numbers not read) | health: context only (not used in code) -> lab simple RT to touch / vibrotactile, best case |
| `DT_REACT_HEAT_MAX` | 0.5 | s | [est] | direction from Piil et al. 2017, Performance in complex motor tasks deteriorates in hyperthermic humans, Temperature 4(4):420-428, https://pmc.ncbi.nlm.nih.gov/articles/PMC5800368 (core ~39.5 C: complex and combined tasks impaired, simple tasks little changed) ; Hancock & Vasmatzidis 2003, Int J Hyperthermia 19(3):355-372, https://pubmed.ncbi.nlm.nih.gov/12745975/ (heat effect on cognition tracks deep body temperature; depends on task type; abstract only, no numeric threshold read) ; size unverified (simple RT may not slow) | health: s_heat = 1 -> t_react_h + this (linear in s_heat) |
| `DT_REACT_ALERT_MAX` | 1 | s | [est] | direction from Lim & Dinges 2008, Sleep deprivation and vigilant attention, https://www.med.upenn.edu/uep/assets/user-content/documents/LimDinges2008VigilantAttention.pdf ; Basner & Dinges 2011, https://pmc.ncbi.nlm.nih.gov/articles/PMC3079937 (sleep loss: slower responses, lapses = RT >= 500 ms); Dawson & Reid 1997, https://www.nature.com/articles/40775 (17 h awake ~ BAC 0.05 %) ; size unverified | health: alertness = 0 (hypothetical input) -> t_react_h + this (linear in s_alert) |
| `T_REACT_UNRESPONSIVE` | 10 | s | [est] | unverified | health: fallen, alertness <= ALERT_UNRESPONSIVE, or core_upper >= 40.5 C -> t_react_h floor (finite stand-in for 'will not react'), can_self_evade = False |
| `Q_SCALE_HEAT_MAX` | 3 | - | [est] | unverified (less predictable motion: stagger, dart, stop) | health: s_heat = 1 -> q_scale factor grows linearly 1 -> this |
| `Q_SCALE_ALERT_MAX` | 2 | - | [est] | unverified | health: alertness = 0 -> q_scale factor grows linearly 1 -> this |
| `Q_SCALE_HEAVY` | 1.25 | - | [est] | unverified | health: act_lvl == heavy -> q_scale x this |
| `Q_SCALE_FALL` | 2 | - | [est] | unverified (getting up / rolling; tag near the ground) | health: fall event in the last fall_hold_s -> q_scale floor |
| `STAGGER_MARGIN_MAX` | 0.5 | m | [est] | NATA 2015 signs 'loss of balance, staggering' (https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891); heat + workload worsen balance in workers, https://www.ncbi.nlm.nih.gov/pmc/articles/PMC4580810/ ; one field study of harvesters found no effect, https://pmc.ncbi.nlm.nih.gov/articles/PMC5912891 (no source gives a stagger distance in metres) | health: s_heat = 1 -> extra_margin grows linearly 0 -> this |
| `DROWSY_MARGIN_MAX` | 0.3 | m | [est] | unverified | health: alertness = 0 -> extra_margin grows linearly 0 -> this |
| `FALL_REACH` | 1.7 | m | [est] | height of the JOS-3 reference person (armband-system/docs/SIMULATOR.md); fall from standing reaches the ground in ~0.7 s (Hsiao & Robinovitch, as cited in https://www.frontiersin.org/articles/10.3389/fneur.2018.00986/full) = faster than any machine stop, so treated as instant reach | health: fallen, or collapse ramp near heat stroke -> extra_margin floor = body height (whole body may lie on the ground beyond the arm tag) |
| `COLLAPSE_S_ON` | 0.85 | - | [est] | s_heat 0.85 = PSI 9 / core 39.5 C; collapse is an EHS sign: Casa et al. 2015, NATA position statement: exertional heat illnesses, J Athl Train 50(9):986-1000, https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891 (EHS = CNS dysfunction + core > 40.5 C; signs incl. disorientation, confusion, loss of balance, staggering, irrational behaviour, hysteria, collapse) | health: s_heat above this -> collapse reach ramps 0 -> FALL_REACH between this and s_heat = 1 |
| `PSI_ANCHORS` | ((0.0, 2.0, 3.0, 5.0, 7.0, 9.0, 10.0), (0.0, 0.0, 0.1, 0.35, 0.6, 0.85, 1.0)) | psi -> s | [paper] | Moran, Shitzer, Pandolf 1998, Am J Physiol 275:R129-R134, doi:10.1152/ajpregu.1998.275.1.R129 (PSI 0-10; bands 0-2 none/little, 3-4 low, 5-6 moderate, 7-8 high, 9-10 very high, as quoted in armband-system/docs/ALGORITHMS.md s.5; band table itself not read: unverified); Buller 2008 'at risk' cutoff PSI 7.5 (search summary) ; the s values per band are [est] | health: psi (armband, Moran PSI) -> s_psi = interp(psi, x, y) |
| `CORE_ANCHORS` | ((37.5, 38.0, 38.5, 39.0, 39.5, 40.5), (0.0, 0.25, 0.5, 0.7, 0.85, 1.0)) | C -> s | [paper] | ACGIH TLV core limits 38.0 C (unacclimatized) / 38.5 C (acclimatized) as reproduced in NIOSH Pub. 2016-106, https://www.cdc.gov/niosh/docs/2016-106/ (via armband-system/docs/ALGORITHMS.md s.8) ; Schmit et al. 2017, Cognitive functioning and heat strain (review), https://www.springermedizin.de/cognitive-functioning-and-heat-strain-performance-responses-and-/12118552 (core ~38.5 C proposed as a 'threshold', inverted-U; other studies at 38.5 C found no impairment, https://pmc.ncbi.nlm.nih.gov/articles/PMC7797274): evidence mixed ; Piil et al. 2017, Performance in complex motor tasks deteriorates in hyperthermic humans, Temperature 4(4):420-428, https://pmc.ncbi.nlm.nih.gov/articles/PMC5800368 (core ~39.5 C: complex and combined tasks impaired, simple tasks little changed) ; Casa et al. 2015, NATA position statement: exertional heat illnesses, J Athl Train 50(9):986-1000, https://pmc.ncbi.nlm.nih.gov/articles/PMC4639891 (EHS = CNS dysfunction + core > 40.5 C; signs incl. disorientation, confusion, loss of balance, staggering, irrational behaviour, hysteria, collapse) ; the s values are [est] | health: core_upper = core + max(sqrt(core_var), CORE_SIGMA_FLOOR) -> s_core = interp(core_upper, x, y) |
| `CORE_SIGMA_FLOOR` | 0.1 | C | [spec] | same rule as the armband risk engine, armband-system/docs/ALGORITHMS.md s.8 | health: core_var missing or tiny -> min 1-sigma added to core |
| `HR_ANCHORS` | ((130.0, 160.0, 185.0), (0.0, 0.25, 0.5)) | bpm -> s | [est] | context: ACGIH sustained HR limit 180 - age (NIOSH Pub. 2016-106, https://www.cdc.gov/niosh/docs/2016-106/); HR already enters PSI, so s_hr is capped at 0.5 | health: trusted hr only (hr_ok True) -> s_hr = interp(hr, x, y) |
| `RISK_SEVERITY` | (('ok', 0.0), ('caution', 0.15), ('warning', 0.4), ('danger', 0.7)) | - | [est] | levels from the armband data contract armband-system/docs/DATA-CONTRACT.md [spec]; danger = PSI >= 7 or core >= 38.5 C there; numbers are our estimate | health: armband risk -> s_risk |
| `ALERT_OK` | 0.8 | 0..1 | [est] | unverified; alertness is a HYPOTHETICAL input, the armband has no such sensor | health: alertness >= this -> s_alert = 0 |
| `ALERT_LOW` | 0.2 | 0..1 | [est] | unverified | health: alertness <= this -> s_alert = 1 |
| `ALERT_UNRESPONSIVE` | 0.1 | 0..1 | [est] | unverified | health: alertness <= this -> can_self_evade = False |
| `STALE_MAX_S` | 60 | s | [spec] | proxsim SPEC.md / build task (armband telemetry period is 2 s) | health: no health message for longer than this -> health 'unknown' -> conservative floor |
| `S_UNKNOWN` | 0.4 | - | [est] | unverified | health: risk unknown, band removed, state 'worn' (settling), or stale -> s_heat floor (= the 'warning' level; not healthy) |
| `FALL_HOLD_S` | 30 | s | [spec] | proxsim build task (jos3_bridge default) | health: armband 'fall' event -> HealthState.fall stays True this long |
| `REF_V` | 3.33 | m/s | [spec] | proxsim SPEC.md scenario 'crossing' | health: k_total reference vehicle -> tractor speed (12 km/h) |
| `REF_A` | 2.5 | m/s^2 | [est] | unverified (guess for a loaded tractor, research/29-human-machine-proximity/raw-2) | health: k_total reference vehicle -> braking decel |
| `REF_TR` | 0.5 | s | [est] | unverified (latency + brake lag, raw-2) | health: k_total reference vehicle -> machine reaction time T_r |
| `REF_C` | 1 | m | [est] | unverified | health: k_total reference vehicle -> intrusion margin C |
| `REF_Z` | 0.8 | m | [est] | unverified (~3 sigma UWB + NLOS bias) | health: k_total reference vehicle -> position uncertainty Z |
| `EVADE_SPEED` | 1 | m/s | [est] | unverified | health: helper can_evade_in_time() -> speed of a step out of the path |
| `world.g` | 9.807 | m/s^2 | [std] | https://physics.nist.gov/cgi-bin/cuu/Value?gn | standard gravity |
| `world.actuator_delay` | 0.3 | s | [est] | unverified | FALLBACK command -> brake lag, used only when params.py has no class preset; normally the truth uses params.VEHICLE_CLASSES[kind]['actuator_delay'] so truth = what safety assumes |
| `world.a_accel` | 0.8 | m/s^2 | [est] | unverified | vehicle speed-up limit (GO after STOP) |
| `world.end_decel_frac` | 0.5 | - | [est] | unverified | vehicle eases to a stop at the end of its path with this fraction of a_brake |
| `world.pendulum_damping` | 0.2 | 1/s | [est] | unverified | c in theta'' = -(g/L) sin th - (a_x/L) cos th - c th'; ~5% damping ratio at L=2.5 m |
| `world.pendulum_substeps` | 4 | - | [est] | unverified | integration substeps per tick (numerics) |
| `world.facing_min_speed` | 0.1 | m/s | [est] | unverified | below this speed the worker keeps the last facing direction |
| `world.tag_lateral_offset` | 0.2 | m | [est] | unverified | upper-arm tag offset from the body centre, about half the shoulder width |
| `world.fall_shift_frac` | 0.5 | x height | [est] | unverified | SPEC: body centre moves up to ~height/2 when the worker falls |
| `world.fall_shift_min_frac` | 0.5 | - | [est] | unverified | actual shift = height*fall_shift_frac*U(min_frac, 1) |
| `world.fall_duration` | 0.8 | s | [est] | unverified | time from standing to lying |
| `world.fall_tag_down_prob` | 0.5 | - | [est] | unverified | after a fall the tag arm is under the body with this probability -> all links NLOS |
| `world.odom_sigma_v` | 0.05 | m/s | [est] | unverified | wheel speed white noise |
| `world.odom_scale_sigma` | 0.02 | - | [est] | unverified | per-vehicle wheel speed scale error (1 sigma) |
| `world.odom_sigma_heading` | 1 | deg | [est] | unverified | heading white noise |
| `world.odom_heading_drift` | 0.2 | deg/sqrt(s) | [est] | unverified | heading bias random walk |
| `radio.body_shadow_half_angle` | 75 | deg | [est] | https://forum.qorvo.com/t/nlos-application-experiences/2820 | link is NLOS when the receiver lies within this angle of the direction opposite the tag arm (torso between tag and receiver). SPEC says 'far side of the torso' (90 deg); a forum anecdote says the body shields <90 deg of tag view; 75 is our pick |
| `radio.min_range` | 0.1 | m | [est] | unverified | distance floor for path-loss maths |
| `uwb_twr.sigma_los` | 0.1 | m | [spec] | https://www.qorvo.com/products/p/DW3000 | Qorvo: '<10 cm' ranging accuracy; real ESP32 SS-TWR reports are worse, DS-TWR advised |
| `uwb_twr.los_bias` | 0 | m | [est] | unverified | residual LOS bias after antenna-delay calibration |
| `uwb_twr.nlos_bias_min` | 0.3 | m | [paper] | https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12073671 | body-blocked bias, positive; patent: accuracy drops to ~half a metre when a body blocks |
| `uwb_twr.nlos_bias_max` | 1 | m | [est] | https://arxiv.org/pdf/2104.11042 | body-block bias upper end, our margin. A ~0.55-0.60 m human-body mean error was quoted from arXiv 2104.11042 but the abstract has no such figure: unverified; DW3000 + upper-arm numbers unverified |
| `uwb_twr.nlos_sigma_extra` | 0.15 | m | [est] | unverified | extra per-sample noise when NLOS |
| `uwb_twr.nlos_detect_prob` | 0.7 | - | [est] | https://arxiv.org/abs/2610.41799 | first-path power test flags a real NLOS link with this probability (classifiers exist; rate unverified) |
| `uwb_twr.nlos_false_alarm` | 0.03 | - | [est] | unverified | LOS link wrongly flagged NLOS |
| `uwb_twr.nlos_inflate_sigma` | 0.6 | m | [est] | unverified | estimator adds this (in quadrature) to sigma for a flagged NLOS range |
| `uwb_twr.nlos_inflate_frac` | 0 | x r | [est] | unverified | range-proportional NLOS inflation |
| `uwb_twr.rate_hz` | 10 | Hz | [paper] | https://arxiv.org/pdf/2008.04248 | ~10 Hz TWR measured in an open stack; Pozyx forklift tag 10 updates/s: https://www.pozyx.io/solutions/industry-4-0/forklift-collision-avoidance |
| `uwb_twr.max_range` | 40 | m | [est] | https://forum.qorvo.com/t/dwm3000-poor-rssi-range-despite-verified-max-tx-power-and-correct-antenna-keep-out/25050 | forum anecdote 30-60 m LOS for DWM3000; Makerfabs board ~20 m (unverified) |
| `uwb_twr.packet_loss` | 0.03 | - | [est] | unverified | per-exchange loss probability |
| `uwb_twr.latency` | 0.02 | s | [est] | https://forum.qorvo.com/t/the-typical-turnaround-time-for-twr-in-dwm3001cdk/24502 | one DS-TWR exchange ~1-1.6 ms (forum) + processing and report link |
| `uwb_twr.latency_jitter` | 0.01 | s | [est] | unverified | uniform extra delivery delay |
| `uwb_twr.rr_rate_hz` | 2 | Hz | [est] | https://arxiv.org/pdf/2203.03893 | receiver-receiver ranging rate for the map (all-to-all ToF as in multi-robot UWB papers) |
| `wifi_ftm.sigma_los` | 1.2 | m | [paper] | https://arxiv.org/html/2401.16517v1 | ESP32-S2 outdoor LOS 40 MHz: ~90% of samples < 2 m error -> sigma ~ 2/1.645 |
| `wifi_ftm.los_bias` | 0 | m | [est] | https://www.tkn.tu-berlin.de/bib/roesler2025improving/roesler2025improving.pdf | FTM tends to over-estimate (HopFTM); offset assumed calibrated out (ftm -R -o) |
| `wifi_ftm.nlos_bias_min` | 1 | m | [est] | unverified | body-blocked positive bias, FTM |
| `wifi_ftm.nlos_bias_max` | 3 | m | [est] | https://arxiv.org/html/2401.16517v1 | indoor/multipath errors up to ~5 m (75th pct) in the same paper; body case unverified |
| `wifi_ftm.nlos_sigma_extra` | 0.8 | m | [est] | unverified | extra per-sample noise when NLOS |
| `wifi_ftm.nlos_detect_prob` | 0.3 | - | [est] | unverified | FTM gives little first-path info |
| `wifi_ftm.nlos_false_alarm` | 0.05 | - | [est] | unverified |  |
| `wifi_ftm.nlos_inflate_sigma` | 2 | m | [est] | unverified |  |
| `wifi_ftm.nlos_inflate_frac` | 0 | x r | [est] | unverified |  |
| `wifi_ftm.rate_hz` | 2 | Hz | [est] | https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md | SPEC value; ESP-IDF burst period default 2x100 ms; one FTM operation 636 ms in https://arxiv.org/html/2401.16517v1 |
| `wifi_ftm.max_range` | 30 | m | [est] | https://github.com/espressif/esp-idf/blob/master/examples/wifi/ftm/README.md | README asks RSSI >= -70 dBm; paper tested 1-20 m |
| `wifi_ftm.packet_loss` | 0.1 | - | [est] | unverified |  |
| `wifi_ftm.latency` | 0.35 | s | [est] | https://arxiv.org/html/2401.16517v1 | about half of the 636 ms operation + report link |
| `wifi_ftm.latency_jitter` | 0.1 | s | [est] | unverified |  |
| `wifi_ftm.rr_rate_hz` | 1 | Hz | [est] | unverified |  |
| `ble_rssi.p0_dbm` | -59 | dBm | [est] | unverified | RSSI at 1 m (typical calibrated beacon power) |
| `ble_rssi.path_loss_n` | 2 | - | [est] | unverified | free-space exponent is 2 (Friis); outdoor body-worn links often 2-3; estimator assumes same n |
| `ble_rssi.shadow_sigma_db` | 4 | dB | [est] | https://arxiv.org/pdf/2006.09099 | channel-dependent RSSI errors of several dB |
| `ble_rssi.shadow_tau` | 1 | s | [est] | unverified | shadowing correlation time (AR(1)) |
| `ble_rssi.body_loss_min` | 19 | dB | [paper] | https://mediatum.ub.tum.de/doc/1771287/1771287.pdf | chest-to-back attenuation 19.2 dB |
| `ble_rssi.body_loss_max` | 30 | dB | [paper] | https://arxiv.org/pdf/2005.10187 | body shadowing up to ~30 dB |
| `ble_rssi.sensitivity_dbm` | -95 | dBm | [est] | unverified | below this the packet is not heard |
| `ble_rssi.nlos_detect_prob` | 0.5 | - | [est] | https://pmc.ncbi.nlm.nih.gov/articles/PMC7085643 | body-blockage detection across 3 advertising channels; rate unverified |
| `ble_rssi.nlos_false_alarm` | 0.1 | - | [est] | unverified |  |
| `ble_rssi.nlos_inflate_sigma` | 0 | m | [est] | unverified |  |
| `ble_rssi.nlos_inflate_frac` | 1 | x r | [est] | unverified | a flagged BLE range gets sigma += 1.0*r (body loss turns 3 m into ~50 m) |
| `ble_rssi.rate_hz` | 5 | Hz | [est] | unverified | 200 ms advertising interval |
| `ble_rssi.max_range` | 60 | m | [est] | unverified |  |
| `ble_rssi.packet_loss` | 0.1 | - | [est] | unverified |  |
| `ble_rssi.latency` | 0.1 | s | [est] | unverified |  |
| `ble_rssi.latency_jitter` | 0.05 | s | [est] | unverified |  |
| `ble_rssi.rr_rate_hz` | 1 | Hz | [est] | unverified |  |
| `track.q_rel` | 2 | m^2/s^3 | [est] | https://arxiv.org/abs/1903.07933 | white-noise relative-acceleration PSD of the range CV model (CV beats CA for people); multiplied by HumanEnvelope.q_scale |
| `track.v0_sigma` | 5 | m/s | [est] | unverified | initial 1-sigma of rdot |
| `track.gate_chi2` | 9 | - | [std] | https://www.itl.nist.gov/div898/handbook/eda/section3/eda3674.htm | 1-dof chi-square, 99.73% (3 sigma) |
| `track.gate_chi2_2d` | 11.83 | - | [std] | https://www.itl.nist.gov/div898/handbook/eda/section3/eda3674.htm | 2-dof chi-square, 99.73% |
| `track.soft_reject_n` | 3 | - | [est] | unverified | after this many consecutive long outliers, retry the update as an undetected NLOS range |
| `track.reset_reject_n` | 10 | - | [est] | unverified | re-initialise after this many rejects |
| `track.manoeuvre_tau` | 1 | s | [est] | unverified | a range that is too SHORT (manoeuvre) inflates P_rr by y^2 and P_rdot by (y/tau)^2: rdot may jump by the innovation y within tau |
| `track.rel_max_age` | 0.5 | s | [est] | unverified | rel_xy older than this is not reported |
| `track.rel_tie_m` | 0.05 | m | [est] | unverified | mirror candidates closer than this in path distance are a tie -> keep continuity |
| `map.q_worker` | 0.5 | m^2/s^3 | [est] | research/29-human-machine-proximity/raw-2-prediction-safety.md (own assumption there) | CV process noise for a worker (~0.5-1 m/s^2 random accel); times q_scale |
| `map.q_vehicle_noodom` | 4 | m^2/s | [est] | unverified | vehicle random walk when odometry is missing |
| `map.q_vehicle_floor` | 0.01 | m^2/s | [est] | unverified | added vehicle process noise |
| `map.init_var_worker` | 1 | m^2 | [est] | unverified | added to the multilateration covariance at init |
| `map.init_var_v_worker` | 1 | m^2/s^2 | [est] | unverified | initial worker velocity variance |
| `map.init_buffer_age` | 1 | s | [est] | unverified | ranges kept for (re)initialisation |
| `map.rate_hz` | 2 | Hz | [est] | unverified | relative mode: MDS solve rate |
| `map.max_age` | 0.6 | s | [est] | unverified | relative mode: ranges older than this are dropped |
| `map.smacof_iters` | 60 | - | [est] | https://pmc.ncbi.nlm.nih.gov/articles/PMC7926533 | weighted SMACOF iterations after classical MDS |
| `map.lm_iters` | 20 | - | [est] | unverified | Levenberg-Marquardt polish steps after SMACOF |
| `map.rigid_sigma` | 0.01 | m | [est] | unverified | weight of known intra-vehicle receiver spacings |
