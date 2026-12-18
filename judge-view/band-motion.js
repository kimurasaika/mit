// One decision for Live band's skeleton, worker and text. The hub, dispatch,
// device alarms, raw telemetry and other dashboards do not consume this result.
(function(root) {
  function resolve(w, sos = false) {
    const result = (state, label, note, pose=null, task=null) => ({state,label,note,pose,task});
    const unavailable = detail => result("unknown","Unknown",detail);
    if (!w || w.online === false || w.seen_s >= 6) return unavailable("Waiting for fresh samples");
    if (sos || (w.fall_src === "button" && w.fall_st === "help"))
      return result("sos","SOS","Button pressed");
    if (w.arm_motion === "impact" && w.fall_st === "check")
      return result("impact","Impact check","No clear rotation");
    if (["check","countdown","help"].includes(w.fall_st) || w.status === "fell") {
      const test = w.fall_src === "demo";
      return result("fall", test ? "Fall test" : w.fall_st === "check" ? "Checking fall" : "Fall alert",
        test ? "Test command" : w.fall_st === "help" ? "Help requested" : "Band fall detector");
    }
    if (w.state === "removed") return unavailable("Band off arm");
    if (w.sensors?.imu === false || w.check?.includes("imu_stuck")) return unavailable("Check accelerometer");

    const modern = w.arm_motion !== undefined;
    const tilt = Number.isFinite(w.tilt) ? w.tilt : null;
    let m = w.arm_motion;
    if (!modern) {
      // Old hardware reports 2 s aggregates. No reconstruction of step cadence.
      const gait = w.task === "walking" || w.task === "fast";
      if (w.work_task === "hammer") m = "moving";
      else if (gait) {
        const conflict = w.pose === "lie" || (w.pose === "sit" && w.work_task !== "carry");
        m = conflict || (Number.isFinite(w.act) && w.act < .012) ? "moving" : "walking";
      } else if (w.task === "still") {
        if (w.pose === "lie" && (tilt === null || tilt >= 55)) m = "lie";
        else if (w.pose === "sit" && (tilt === null || tilt >= 14)) m = "sit";
        else m = "still";
      }
    }
    const source = modern ? "25 Hz · upper arm" : "Band estimate";
    switch (m) {
      case "possible_fall": return result("possible","Possible fall","Unconfirmed · no SOS",w.pose==="lie"?"lie":null);
      case "walking": return result("walking","Walking",source,null,"walking");
      case "moving": return result("moving","Moving","No clear gait");
      case "sit": return result("sit","Sitting","Arm angle · estimated","sit","still");
      case "lie": return result("lie","Lying","Arm angle · estimated","lie","still");
      case "still": return result("still","Still",source,w.pose==="stand"?"stand":null,"still");
      default: return unavailable("Insufficient motion data");
    }
  }
  root.BandMotion = { resolve };
})(typeof window === "undefined" ? globalThis : window);
