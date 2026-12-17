# Teammate detection models on mock data (2026-12-16)

Models from the teammate's SafeFlow-models-merge and SafeFlowBand packages, tested against our firmware (`firmware/lib/core`). Open fixes are listed at the end.

Mock data: synthetic 25 Hz upper-arm IMU (LIS3DH +-8 g, 11 Hz bandwidth, 0.5-2 mg noise, 5 seeds) and the PC simulator (SimWorld, JOS-3). No teammate datasets were used, so their claimed numbers (fall 94.6 %, ECTemp 0.33 C, forecast 73 %, task 90.3 %) are neither confirmed nor refuted.
An adversarial verifier reran all five evaluations: the outputs reproduce byte for byte, and all verdicts hold.
Raw harnesses and CSVs were kept only in a local scratch folder (not in this repo); the numbers below are the verified summary.

| Model | In band | Verdict | Key numbers |
|---|---|---|---|
| Fall (tree + our rule + FallFlow) | yes | partial | Normal falls 70/70; faints and slow collapse 1/10; false candidates 0.7-1.2 per work hour (sim shift), mostly hammering |
| Task | yes | partial | still/walking/fast 96-98 %; arm work (hammer, shovel, sweep) is called "walking", so walking is right only ~52 % in a work mix |
| Sensor check | yes | partial | 0 false flags in 680,400 sim telemetry; misses 2-reading spikes, drift, a long HR dropout; imu_stuck can flag a very quiet table |
| Heat (ECTemp, minutesTo38, HeatAdvisor) | no | fail | core 0.6-1.4 C low vs JOS-3; on the arm only ~2/3 of minutes have valid HR; warns >= 5 min ahead in 9-25 % of arm runs; fixed WBGT >= 32 gate |
| Rest (quiet minutes + tap) | no | partial, do not port | sit/drink/phone OK; eat/chat/fan broken up; standing at a machine counted as rest; tap toggle bug; any 40 ms bump starts a break |

## Fall: safety issues (shared by our path and the teammate path)
1. Faint / slow collapse is missed (peak < 1.8 g, no free fall): F06 0/5, F07 1/5. Fix: lying-posture rule (orientation change > 60 deg, then still; no impact needed).
2. Fall, then the worker gets up and walks away: HELP is still sent (walking 1-s SD ~0.19 g < 0.30 g "moved"). Fix: also cancel when the band is upright again (x near +1 g) and stepping.
3. Fall, worker down and writhing: cancelled as "moved" in 4/5 runs, so no HELP. Fix: "moved" must also need an upright posture.
4. False HELP without a button press: single jump 5/5, sit down hard 4/5, stairs down 2/5, 2.5 g hammering 3/5. Five jumps 5/5 (our rule only).
5. Demo risk: a staged fall onto a crash mat is a soft impact like F07 (caught 1/5). Test it on the real board before the demo.
6. Teammate SafeFlowBand.ino stops the machine on every fall candidate, which would mean 6-11 machine stops per simulated shift. Keep our path.

## Other notes
- Task: the tree never uses its cadence feature; trunk bend is invisible on the arm; static overhead drilling reads "still" 34 %. Keep it display-only; retrain on upper-arm recordings for real use.
- Sensor check: HR faults were tested at the check input, not through ppg_hr. Real PPG motion artifacts on the arm are untested (no PPG yet).
- Our own RiskEngine: heat-index warning flapping (5-8 warning episodes per shift in shade) was seen in the heat harness. Confirm in the full ArmbandApp.

## Open fixes (not done yet)
- FallFlow: lying-posture rule for faints; "moved" only counts with an upright posture; cancel when the worker is upright and stepping again.
- Test a staged crash-mat fall and a jump down from a step on the real band before the demo.
- Task: retrain on upper-arm recordings (teammate's `train_task.py`) before using it for anything but display.
