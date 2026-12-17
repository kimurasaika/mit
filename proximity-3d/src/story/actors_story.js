// story/actors_story.js - story-film tweaks on the 3D actors of one view (BUILD-SPEC 5, 4.7).
//
//   hideBands(view)        the WITHOUT side (meta.safety === false): every worker's armband and its
//                          LED (PXM roles 'armband' + 'armband_led') -> visible = false. Returns the
//                          number of objects hidden. Placeholder people (no PXM roles) are skipped.
//   showBands(view)        the reverse (a view reused for a shot with the band on).
//   setSit(view, j, on)    G8: asks worker j to sit while it stands still. Sets actor.storySit; the
//                          pose needs the gate in actors/human.js (HumanActor.STORY_SIT). Returns
//                          true only when that gate exists, else it is a no-op for the picture.
// view = a SimView of main.js ({actors: ActorSet}) or an ActorSet. Only story code calls these, so
// the farm and construction scenes are unchanged. Nothing is added to the three.js scene.

function humansOf(view) {
  const set = view && (view.actors || view);
  return (set && set.humans) || [];
}

function setBands(view, on) {
  let n = 0;
  for (const a of humansOf(view)) {
    const roles = a && a.model && a.model.userData && a.model.userData.roles;
    if (!roles) continue;
    for (const o of [...(roles.armband || []), ...(roles.armband_led || [])]) {
      if (!o) continue;
      o.visible = !!on;
      n++;
    }
  }
  return n;
}

export function hideBands(view) { return setBands(view, false); }
export function showBands(view) { return setBands(view, true); }

export function setSit(view, j, on) {
  const a = humansOf(view)[j];
  if (!a) return false;
  a.storySit = !!on;
  return !!(a.constructor && a.constructor.STORY_SIT);
}
