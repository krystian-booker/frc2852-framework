// Measuring between two picked points. A pick is always something that is drawn: a place on the face under the
// pointer, or a hole that the pointer is in. Picks remember their part, so they follow it when a joint moves.

import { Plane, Vector3 } from "three";
import { length, matrixOf, spot } from "./model.js";

const REACH = 12; // page pixels from the pointer to what it snaps to
const ALIKE = 2; // page pixels: two places closer than this look like one
const TOUCH = 0.01; // mm
const PARALLEL = Math.cos((0.1 * Math.PI) / 180);

/**
 * What a click at a page position means, or null: a hole centre, a corner or a plain point.
 *
 * In a square view both rims of a drilled tube lie behind each other, so the page position alone does not tell them
 * apart. A click on a face takes only what lies in that face. A click inside a hole takes the rim that is nearest to
 * the eye.
 */
export function snap(stage, x, y) {
  const [hit, ray] = [stage.pick(x, y), stage.rayAt(x, y)];
  const view = { stage, x, y, hit, ray, plane: stage.cutPlane() };
  let found = [];
  for (const part of hit ? stage.partsAlong(ray).map((p) => p.part) : stage.visibleParts().filter((p) => isNear(view, p))) {
    for (const circle of part.shape.snaps.circles) found.push(...roundEdge(view, part, circle));
    if (!hit || part === hit.part) found.push(...edgePoints(view, part));
  }
  found = found.filter((c) => c.away <= REACH);
  found = found.filter((c) => !found.some((hole) => hole.depth !== null && isBehind(c, hole)));
  const drawn = (c) => c.seen.some((p) => isDrawn(stage, p));
  const best = found.sort((a, b) => a.away - b.away).find(drawn);
  if (best) {
    const alike = found.filter((c) => c.away <= best.away + ALIKE && drawn(c));
    const far = (c) => Math.round(10 * c.point.distanceTo(ray.origin)); // rounded, so that one face is one distance
    const [hole] = alike.filter((c) => c.depth !== null).sort((a, b) => a.depth - b.depth);
    return pickOf(hole ?? (hit ? best : alike.sort((a, b) => far(a) - far(b))[0]));
  }
  if (!hit) return null;
  if (hit.triangle < 0) return pickOf({ ...hit, kind: "point on the cut face", onCut: true });
  const face = hit.part.shape.faceOf(hit.triangle).normal;
  return pickOf({ ...hit, kind: face ? "point" : "point on a curved face", face, rough: !face });
}

/** `onCut` is a place that exists only while the section is where it is. `rough` is one off a curved surface. */
function pickOf({ part, point, kind, face = null, diameter = null, onCut = false, rough = false }) {
  return { part, local: point.clone().applyMatrix4(part.drawn().invert()), kind, face, diameter, onCut, rough };
}

const awayFrom = ({ stage, x, y }, point) => {
  const p = stage.project(point);
  return Math.hypot(p.x - x, p.y - y);
};
const isKept = ({ plane }, point) => !plane || plane.distanceToPoint(point) < TOUCH;

/** Whether the pointer is so close to a part that it may mean one of its corners. */
function isNear({ stage, ray }, part) {
  const middle = part.center(part.drawn());
  return ray.distanceToPoint(middle) < part.shape.min.distanceTo(part.shape.max) / 2 + REACH * stage.pixelAt(middle);
}

/** Which places of a part belong to the face under the pointer. */
function faceUnder({ hit }, part) {
  if (hit.part !== part || hit.triangle < 0) return () => false;
  const { normal, spots } = part.shape.faceOf(hit.triangle);
  if (!normal) return (local) => spots.has(spot(local));
  const level = part.shape.vertex(part.shape.index[hit.triangle * 3]).dot(normal);
  return (local) => Math.abs(local.dot(normal) - level) < TOUCH;
}

/** Whether a circle is the other end of a hole that the pointer is in, or of one in line with it. */
function isBehind(circle, hole) {
  if (!circle.diameter || circle === hole || hole.diameter > 1.5 * circle.diameter) return false;
  const between = circle.point.clone().sub(hole.point);
  return between.dot(hole.inward) > TOUCH && between.projectOnPlane(hole.inward).length() < TOUCH;
}

/**
 * The centre of a circle, when the pointer is in the hole or on the face that has the circle. `depth` is how far away
 * the pointer goes into the hole; null: it does not. `seen` are places that prove that the circle is drawn.
 */
function roundEdge(view, part, circle) {
  const { stage, hit, ray } = view;
  const matrix = part.drawn();
  const center = circle.center.clone().applyMatrix4(matrix);
  if (!isKept(view, center) || awayFrom(view, center) > REACH + (1.5 * circle.radius) / stage.pixelAt(center)) return [];
  const inward = circle.normal.clone().transformDirection(matrix);
  if (inward.dot(ray.direction) < 0) inward.negate();
  let depth = null;
  const mouth = circle.hole ? ray.intersectPlane(new Plane().setFromNormalAndCoplanarPoint(inward, center), new Vector3()) : null;
  if (mouth && mouth.distanceTo(center) < circle.radius && isKept(view, mouth)) {
    const far = mouth.distanceTo(ray.origin);
    if (!hit || hit.distance > far + TOUCH) depth = far;
  }
  if (depth === null && hit && !circle.rim.every(faceUnder(view, part))) return [];
  const rim = circle.rim.map((p) => p.clone().applyMatrix4(matrix));
  let [away, nearest] = [Infinity, null];
  rim.forEach((p, i) => {
    const next = rim[(i + 1) % rim.length];
    if (!isKept(view, p) || !isKept(view, next)) return;
    const place = onSegment(view, p, next);
    if (awayFrom(view, place) < away) [away, nearest] = [awayFrom(view, place), place];
  });
  if (!nearest) return [];
  return [{
    part, point: center, kind: circle.hole ? "hole centre" : "centre of a round edge", face: circle.face, diameter: 2 * circle.radius,
    away: Math.min(away, awayFrom(view, center)), depth, inward, seen: [nearest, ...rim.filter((p, i) => i % 3 === 0 && isKept(view, p))],
  }];
}

/** The place on a segment that is nearest to the pointer on the page. */
function onSegment({ stage, x, y }, a, b) {
  const [p, q] = [stage.project(a), stage.project(b)];
  const [dx, dy] = [q.x - p.x, q.y - p.y];
  const t = ((x - p.x) * dx + (y - p.y) * dy) / (dx * dx + dy * dy || 1);
  return a.clone().lerp(b, Math.min(Math.max(t, 0), 1));
}

/** Corners and other ends of edges: those of the clicked face, or of the whole part when no face was clicked. */
function edgePoints(view, part) {
  const { stage, hit, plane } = view;
  const matrix = part.drawn();
  const onCut = hit?.triangle < 0;
  const face = hit && !onCut ? part.shape.faceOf(hit.triangle).normal : null;
  const offer = (point, kind, more) => ({ part, point, kind, face, away: awayFrom(view, point), depth: null, seen: [point], ...more });
  const inFace = hit ? faceUnder(view, part) : () => true;
  const out = [];
  for (const { at, corner } of onCut ? [] : part.shape.snaps.points) {
    if (!inFace(at)) continue;
    const point = at.clone().applyMatrix4(matrix);
    if (isKept(view, point)) out.push(offer(point, corner ? "corner" : "point on an edge"));
  }
  const back = matrix.clone().invert();
  for (const { point, rough } of plane ? stage.cutCorners(part) : []) {
    if (onCut || inFace(point.clone().applyMatrix4(back))) out.push(offer(point, "corner of the cut face", { onCut: true, rough }));
  }
  return out;
}

/** Whether nothing stands in front of a place. */
function isDrawn(stage, point) {
  const { x, y } = stage.project(point);
  const front = stage.pick(x, y);
  return !front || front.distance > point.distanceTo(stage.rayAt(x, y).origin) - 0.1;
}

/** Whether a pick is still in the picture, after a joint moved, a part was hidden or the section changed. */
export function isShown(stage, pick) {
  const plane = stage.cutPlane();
  const beyond = plane ? plane.distanceToPoint(worldPoint(pick)) : -Infinity;
  return stage.isVisible(pick.part) && beyond < TOUCH && !(pick.onCut && beyond < -TOUCH);
}

/** Where a pick is drawn. In the exploded view that is not where it is on the robot. */
export const worldPoint = (pick) => pick.local.clone().applyMatrix4(pick.part.drawn());
const worldNormal = (pick) => pick.face.clone().transformDirection(pick.part.matrix);

const WAYS = [["x", "forward", "back"], ["y", "left", "right"], ["z", "up", "down"]];
const PLAIN = ["top", "bottom", "left", "right", "start", "end"]; // what drawings and job cards call a face

/** The name that the part itself has for a flat face, or "". */
function faceName({ part, local, face }) {
  const names = part.data.interfaces.filter(({ frame, kind }) => {
    const m = matrixOf(frame);
    const out = new Vector3().setFromMatrixColumn(m, 2);
    return ["Face", "HolePattern"].includes(kind) && out.dot(face) > PARALLEL && Math.abs(new Vector3().setFromMatrixPosition(m).sub(local).dot(face)) < TOUCH;
  }).map(({ name }) => name);
  return PLAIN.find((name) => names.includes(name)) ?? names[0] ?? "";
}

/** What was picked, in words: which hole or corner, in which face, of which part. */
export function describePick(pick) {
  const { part, kind, diameter, face } = pick;
  const what = kind + (diameter ? `, Ø ${length(diameter)},` : "");
  if (!face) return `${what} of ${part.path}`;
  const normal = worldNormal(pick);
  const at = pick.local.clone().applyMatrix4(part.matrix);
  const way = WAYS.find(([axis]) => Math.abs(normal[axis]) > PARALLEL);
  const looks = way ? `faces ${normal[way[0]] > 0 ? way[1] : way[2]}, at ${way[0].toUpperCase()} = ${length(at[way[0]])}` : "slanted";
  const name = faceName(pick);
  return `${what} in ${name ? `the ${name.replaceAll("_", " ")} face` : "a face"} of ${part.path} (${looks})`;
}

/**
 * Distances between two picks on the assembled robot, also while the parts are drawn pulled apart. When both are in
 * flat faces that are parallel, `faces` is the distance between these and `along` the distance in them; otherwise
 * both are null. `ends` is where to draw the line.
 */
export function measure(a, b) {
  const [p, q] = [a, b].map((pick) => pick.local.clone().applyMatrix4(pick.part.matrix));
  const delta = q.clone().sub(p);
  let [faces, along] = [null, null];
  if (a.face && b.face) {
    const n = worldNormal(a);
    if (Math.abs(n.dot(worldNormal(b))) > PARALLEL) {
      faces = Math.abs(delta.dot(n));
      along = delta.clone().projectOnPlane(n).length();
    }
  }
  return {
    ends: [worldPoint(a), worldPoint(b)], distance: delta.length(), delta: new Vector3(Math.abs(delta.x), Math.abs(delta.y), Math.abs(delta.z)),
    faces, along, rough: a.rough || b.rough,
  };
}
