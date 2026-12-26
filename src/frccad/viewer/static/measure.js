// Measuring between two picked points. Corners and hole centres are snapped to; flat parallel faces also
// give the distance between the faces. Picks remember their part, so they follow it when a joint moves.

import { Vector3 } from "three";
import { length } from "./model.js";

const REACH = 12; // page pixels

/** What the pointer is on: a hole centre, a corner or a plain surface point. `near` is the part it was on last. */
export function snap(stage, x, y, near) {
  const hit = stage.pick(x, y);
  const distance = (point) => {
    const p = stage.project(point);
    return Math.hypot(p.x - x, p.y - y);
  };
  let best = null;
  for (const part of new Set([hit?.part, near].filter((p) => p && stage.isVisible(p)))) {
    const matrix = part.drawn();
    const place = (p) => p.clone().applyMatrix4(matrix);
    const consider = (local, kind, away, more = {}) => {
      if (away > REACH || (best && away >= best.away)) return;
      const point = place(local);
      if (kind === "corner" && isHidden(stage, point)) return;
      best = { part, local: local.clone(), kind, away, ...more };
    };
    for (const p of part.shape.snaps.corners) consider(p, "corner", distance(place(p)));
    for (const { center, radius, normal, rim } of part.shape.snaps.circles) {
      const rimNear = rim.filter((p) => distance(place(p)) < REACH * 2);
      const away = Math.min(distance(place(center)), ...rimNear.map((p) => distance(place(p))));
      if (rimNear.length && !rimNear.some((p) => !isHidden(stage, place(p)))) continue;
      consider(center, "hole centre", away, { diameter: 2 * radius, axis: normal });
    }
  }
  if (!best && !hit) return null;
  const pick = best ?? { part: hit.part, local: hit.point.clone().applyMatrix4(hit.part.drawn().invert()), kind: "surface" };
  if (hit && hit.part === pick.part && hit.triangle >= 0) pick.face = pick.part.shape.flatNormal(hit.triangle);
  return pick;
}

function isHidden(stage, point) {
  const p = stage.project(point);
  const front = stage.pick(p.x, p.y);
  if (!front) return false;
  const ray = stage.rayAt(p.x, p.y);
  return front.distance < point.distanceTo(ray.origin) - Math.max(0.3, stage.pixelSize);
}

/** Where a pick is drawn. In the exploded view that is not where it is on the robot. */
export const worldPoint = (pick) => pick.local.clone().applyMatrix4(pick.part.drawn());
const worldNormal = (pick) => pick.face.clone().transformDirection(pick.part.drawn());

export function describePick(pick) {
  const hole = pick.diameter ? `, Ø ${length(pick.diameter)}` : "";
  return `${pick.kind}${hole} on ${pick.part.path}`;
}

/**
 * Distances between two picks on the assembled robot, also while the parts are drawn pulled apart. `faces` is
 * null unless both are on flat faces that are parallel. `ends` is where to draw the line.
 */
export function measure(a, b) {
  const [p, q] = [a, b].map((pick) => pick.local.clone().applyMatrix4(pick.part.matrix));
  const delta = q.clone().sub(p);
  let faces = null;
  if (a.face && b.face) {
    const n = worldNormal(a);
    if (Math.abs(n.dot(worldNormal(b))) > Math.cos((0.1 * Math.PI) / 180)) faces = Math.abs(delta.dot(n));
  }
  return { ends: [worldPoint(a), worldPoint(b)], distance: delta.length(), delta: new Vector3(Math.abs(delta.x), Math.abs(delta.y), Math.abs(delta.z)), faces };
}
