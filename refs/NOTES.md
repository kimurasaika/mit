# SafeFlow — paper notes (read 2026-12-17)

Files in this folder: full PDFs + extracted text of the two open-access papers.
ScienceDirect papers (3) were blocked by a captcha; only metadata/abstract below.

---

## 1. Ahmad, Leggieri, Caldwell, Di Natali (2026) — Hybrid multimodal method for workers' activity fatigue detection featuring human activity recognition
- Sci. Rep. 16:40108, doi 10.1038/s41598-026-69420-7 (open access). File: `Ahmad2026_sciRep_HMFEA_fatigue.pdf` / `.txt`
- **Main reference for a fatigue score.**

**Method (HMFEA, 3-stage cascade)**
1. Smart Suit: 10 IMUs (shins, thighs, pelvis, sternum, upper/lower arms), 50 Hz, Raspberry Pi 4 on the body; kinematic model -> joint angles.
2. Two feed-forward NNs (1 hidden layer, 261 neurons): activity (stand, walk, squat, stoop, kneel R/L + transitions) and load / no-load. Window 20 samples, 50 % overlap; time + frequency features, PCA 95 %. A new activity label every 0.2 s.
3. Physiological model -> **Remaining Endurance Capacity (REC), 0–100 %** ("energy bar", gamification).
   - Working: `REC(t+1) = REC(t) − K_fatigue × Δt`  (Eq. 1)
   - Resting: `REC(t+1) = REC(t) + K_recovery × Δt` (Eq. 2)
   - `K_fatigue(activity) = MET(activity) × 1.162 J kg⁻¹ s⁻¹` (Eq. 3; 1 MET = 3.5 mL O₂/kg/min = 1 kcal/kg/h = 1.162 W/kg; MET from the Compendium of Physical Activities)
   - `K_recovery = α × K_fatigue` (Eq. 4); α = 5 (recovery faster than fatigue; ISO 11228-3 / ISO 11226-3: rest 1 min per 5 min of work)
   - Coefficients normalised by initial energy IE = 1.5 W/kg × 3600 s ≈ 5.4 kJ/kg (what an average male can produce in 1 h of heavy work) -> REC in %.
   - REC below ~20 % = high fatigue; 100 % = no fatigue.
   - Table 2 (W/kg): K_fatigue lifting 12.2, lowering 12.2, squat with load 12.2, carrying 0.8, standing with load 5.8, squat no load 3.8; K_recovery walking 5.7, standing 6.8.
   - Linear accumulation/recovery assumed; population-level coefficients, **no per-person calibration**.
- Duty cycle `DC = holding time / (holding + rest) × 100`; strongly inverse to perceived endurance (slope −1.33, R² 0.94, 5 workers).

**Validation**
- Training: 14 male lab participants (not construction workers).
- Test: 5 male construction workers on a real site, 1 h hauling (bricks 10 kg ×3 trips, cement bag 25 kg, free walk; 12 m between stations).
- Ground truth: perceived-fatigue questionnaire (5 verbal levels mapped to CR-10 / Borg, scale 1–7) at start, 1/3, 2/3, end; NASA-TLX (physical demand, effort) at the end. REC_v = 100 − PFQ%.
- Results: activity accuracy 96.6 ± 1.5 % (F1 95.9), load/no-load 92.7 ± 5 %; **REC vs self-report mean absolute difference 7.1 ± 5.1 %** (end of 1 h).
- Limits: 5 workers, male only, 1 h task, one task type (hauling), coefficients not personalised, needs a 10-IMU suit.

**Use for SafeFlow:** the REC equations can run on our API fields: `act_lvl` (rest/light/moderate/heavy, from IMU) -> MET, `state` (working/resting) -> fatigue vs recovery. Mapping act_lvl -> MET is ours (Compendium values), must be labelled as derived. We have one arm IMU, not a 10-IMU suit, so no lift/stoop/load detection.

---

## 2. Nakae, Ogiso, Mori, Miura, Sugi, Haga, Nakano, Kimura, Kurata (2026) — Comparison of trajectory-integrated, stationary, and wearable methods for estimating thermal exposure of factory workers
- Sensors 26(22):7235, doi 10.3390/s26227235 (CC BY). File: `Nakae2026_sensors_trajectory_thermal_fatigue.pdf`
- **Supports the floor heatmap / position idea; does NOT give a fatigue formula.**

**Setup**: DENSO auto-parts plant, ~15,000 m², 48 workers, two summer periods 2023 (10 weekdays each), day + night shifts; furnaces -> hot zones up to ~40 °C.
- Positioning: 125 BLE beacons (2–5 m in work zones, 10–20 m in corridors) + smartphone PDR (accelerometer/gyro), particle-filter fusion; **error 3.5 ± 1.5 m** vs LiDAR reference.
- Exposure (3 methods): (a) trajectory-integrated: 75 T/RH loggers, value at worker position by **inverse-distance weighting over the smallest enclosing triangle of 3 sensors**, 1 s resolution; (b) one stationary point; (c) cap-brim iButton logger.
- Workload: walking speed -> MET (Compendium); Fitbit METs; steps; **fHRR = (HR − HR_ref)/(HR_max − HR_ref)**, HR_max = 208 − 0.7 × age (Tanaka), HR_ref = mean of the 10 lowest 5-min moving-average HRs during the shift.
- Fatigue ground truth: Japanese Brief Fatigue Inventory "current fatigue" 0–10, twice per shift (meal break, end of shift); predictors = 60 min before each questionnaire.

**Results**
- Thermal sensation rose with exposure temp for all methods (Spearman on temperature bins: trajectory 0.786 / 0.717; stationary 0.371 / 0.833; wearable 0.905 / 0.690). Trajectory method most stable across periods.
- **Fatigue was not predictable**: worker-grouped 5-fold CV chose the no-split model (RMSE ≈ 2.5 on 0–10). Exploratory trees only (e.g. fHRR ≥ 0.17 -> mean 3.9 vs 3.0; temp SD ≥ 0.375 -> 4.5 vs 3.1); authors say thresholds are hypothesis-generating, not rules.
- Mean fatigue 2.9–3.5 / 10; fHRR 0.20–0.24; Fitbit METs 3.0–3.3.

**Use for SafeFlow:** evidence that position-aware exposure maps work (our heatmap idea); fHRR formula usable with our `hr` + `profile.age` / `hr_rest`; warning that simple wearable signals did not predict self-reported fatigue in a real factory.

---

## 3. Kim & Ham (2024) — Spatio-temporal heat risk analysis in construction: digital twin-enabled monitoring
- Automation in Construction, doi 10.1016/j.autcon.2024.105805. Abstract + highlights read (after captcha); full text not accessible (institutional access; author-manuscript link returns empty).
- Framework: construction-site **digital twin** = geometric model of the site + real-time weather-station data + computational simulation -> heat-risk map over **space and time**.
- Case study: Stephenville, Texas, USA. Higher fidelity than a conventional black-globe thermometer at one point; including spatio-temporal variability improves heat-risk surveillance on jobsites.
- No fatigue model. **Use for SafeFlow:** strongest ref for the floor heatmap (one fixed sensor is not enough; map heat risk across the site and over time).

## 4. Golovina, Teizer, Pradhananga (2016) — Heat map generation for predictive safety planning: struck-by and near-miss interactions between workers-on-foot and construction equipment
- Automation in Construction, doi 10.1016/j.autcon.2016.03.008. Closed access; abstract + highlights read.
- GPS spatiotemporal data of workers-on-foot and heavy equipment -> automatic **hazard index** of near-miss proximity, shown as a **heat map** in BIM; personalised safety reports by near-miss location, environment and equipment type.
- New leading-indicator parameters, e.g. worker entering the equipment **blind spot**; builds on blind-spot measurement, real-time location tracking and proximity alerts. Experimental validation for practitioners.
- "Heat map" = spatial hazard density, not temperature. No fatigue model. **Use for SafeFlow:** ref for the Crowding / Anomaly heatmap modes (leading indicators from location data instead of counting injuries).

## 5. Ali, Rashid, Khalid (2026) — Heat stress and thermal discomfort in construction: implications for occupational safety and regulation
- Building and Environment, doi 10.1016/j.buildenv.2026.114370 (CC BY). Full text read on ScienceDirect (key sections).
- Hourly weather 2021–2024 (April–May), 8 cities in Bangladesh; heat stress as **PET**; comfort via CBE tool (PMV, SET, PPD; ASHRAE 55-2023 / EN 16798) adapted for outdoor solar radiation; stratified by working height; spatial interpolation to national maps; stakeholder feedback (academia, industry).
- Results: PET often > 41 °C in April (max up to 51 °C NW/SW); PET and PMV fall with height (R² 0.95–0.99, −0.023 to −0.029 °C/m, i.e. ~0.5–1.0 °C less at 20–30 m); humidity, not temperature, drives the worst zones; peak heat 11:00–17:00 (very high to extreme 12:00–18:00).
- Recommendations: move heavy work to 06:00–11:00 and 17:00–20:00; focus on ground-level workers (most exposed); framework adaptable to other climates, activity levels and clothing.
- Background lists heat fatigue among heat illnesses, but **no fatigue model**. **Use for SafeFlow:** ref for per-floor heat view (height matters) and scheduling/advice text.
