// Measuring between two picked points. A pick is always something that is drawn: a place on the face under the
// pointer, or a hole that the pointer is in. Picks remember their part, so they follow it when a joint moves.

import { Plane, Vector3 } from "three";
import { length, matrixOf, spot } from "./model.js";

const REACH = 12; // page pixels from the pointer to what it snaps to
const ALIKE = 2; // page pixels: two places closer than this look like one
const TOUCH = 0.01; // mm
const LOOSE = 0.1; // mm: what is pressed into a hole may be this much too large, or stand out this far
const SMALLEST = 0.005; // mm: what the page shows as 0.00
const EDGE_ON = 1e-3; // a hole that is seen flatter than this is only a line on the page
const PARALLEL = Math.cos((0.1 * Math.PI) / 180);

/**
 * What a click at a page position means, or null when nothing is there: a hole centre, a corner or a plain point.
 *
 * In a square view both ends of a hole lie behind each other, so the page position alone does not tell them apart.
 * A click into a hole means its end that is nearest to the eye. A click on a face means a place in that face, and the
 * floor of a hole is a face too. A click beside the model means the nearest corner or round edge.
 */
export function snap(stage, x, y) {
  const hit = stage.pick(x, y);
  const face = hit?.triangle >= 0 ? hit.part.shape.faceOf(hit.triangle) : null; // null also on a section face
  const view = { stage, x, y, hit, face, ray: stage.rayAt(x, y), plane: stage.cutPlane() };
  const hole = holeUnder(view);
  const onFloor = hole && face?.normal && isInside(hit.part, face, hole);
  // When the middle of a wide opening is outside the picture, the click is about what is seen through it.
  if (hole && !onFloor && (!hit || isInPicture(view, hole))) return pickOf(view, hole);

  const parts = hit ? [hit.part] : stage.visibleParts().filter((p) => isNear(view, p));
  const found = parts.flatMap((p) => [...edgePoints(view, p), ...roundEdges(view, p)]).sort((a, b) => a.away - b.away);
  const isSeen = (c) => c.seen.some((p) => isDrawn(stage, p));
  const near = found.filter((c) => c.away <= REACH && isSeen(c));
  if (near.length) {
    if (face?.normal) return pickOf(view, near[0]); // all of them lie in one plane
    const far = (c) => c.point.distanceTo(view.ray.origin);
    return pickOf(view, near.filter((c) => c.away <= near[0].away + ALIKE).sort((a, b) => far(a) - far(b))[0]);
  }
  const middle = onFloor && found.find((c) => isInLine(c, hole) && isInPicture(view, c) && isSeen(c));
  if (middle) return pickOf(view, middle);
  if (!hit) return null;
  return pickOf(view, { ...hit, kind: face ? `point${face.normal ? "" : " on a curved face"}` : "point on the cut face", onCut: !face, rough: face && !face.normal });
}

/**
 * `face` is the outward normal of the flat face that a pick is known to lie in, and `flat` that of this face or of the
 * section face. `onCut` is a place that exists only while the section is where it is. `rough` is one off a curved surface.
 */
function pickOf({ hit, face: clicked, plane }, { part, point, kind, face = clicked?.normal ?? null, diameter = null, onCut = false, rough = false }) {
  const back = part.drawn().invert();
  const flat = face ?? (hit?.triangle < 0 ? plane.normal.clone().transformDirection(back) : null);
  return { part, local: point.clone().applyMatrix4(back), kind, face, flat, diameter, onCut, rough: Boolean(rough) };
}

/** How far a place is from the pointer on the page. One behind the eye is nowhere on it. */
const awayFrom = ({ stage, x, y }, point) => {
  const p = stage.project(point);
  return Math.abs(p.z) > 1 ? Infinity : Math.hypot(p.x - x, p.y - y);
};
const isKept = ({ plane }, point) => !plane || plane.distanceToPoint(point) < TOUCH;

/** Whether the pointer is so close to a part that it may mean one of its corners. */
function isNear({ stage, ray }, part) {
  const middle = part.center(part.drawn());
  const reach = part.shape.min.distanceTo(part.shape.max) / 2;
  const back = middle.clone().addScaledVector(ray.direction, reach); // where a pixel covers most
  return ray.distanceToPoint(middle) < reach + REACH * stage.pixelAt(back);
}

/** Which places of a part belong to the face under the pointer. */
function faceUnder({ hit, face }, part) {
  if (hit.part !== part || !face) return () => false;
  const { normal, spots, corners } = face;
  if (!normal) return (local) => spots.has(spot(local));
  const level = corners[0].dot(normal);
  return (local) => Math.abs(local.dot(normal) - level) < TOUCH;
}

/**
 * The hole that the pointer is in, or null. Of all holes along the line of sight it is the one that is nearest to the
 * eye. Only a narrower hole in the floor of that one, as in a counterbore, is a hole of its own.
 */
function holeUnder(view) {
  const { stage, hit, ray } = view;
  const holes = [];
  for (const { part, matrix } of stage.partsAlong(ray)) {
    for (const circle of part.shape.snaps.circles) {
      if (!circle.hole) continue;
      const inward = circle.normal.clone().transformDirection(matrix);
      const slope = inward.dot(ray.direction);
      if (Math.abs(slope) < EDGE_ON) continue;
      if (slope < 0) inward.negate();
      const point = circle.center.clone().applyMatrix4(matrix);
      const mouth = ray.intersectPlane(new Plane().setFromNormalAndCoplanarPoint(inward, point), new Vector3());
      if (!mouth || mouth.distanceTo(point) > circle.radius || !isKept(view, mouth) || !isKept(view, point)) continue;
      const depth = mouth.distanceTo(ray.origin);
      if (!hit || hit.distance > depth + TOUCH) holes.push({ part, circle, point, inward, depth, radius: circle.radius });
    }
  }
  holes.sort((a, b) => a.depth - b.depth);
  let hole = holes[0];
  for (const next of holes) {
    if (next.circle.face && isInside(next.part, next.part.shape.faceAt(next.circle.vertex), hole)) hole = next;
  }
  return hole ? { ...hole, ...roundEdge(view, hole.part, hole.circle) } : null;
}

/** Whether a whole face lies within a hole, however deep: it is the floor of the hole, or it belongs to something in it. */
function isInside(part, { corners }, hole) {
  const matrix = part.drawn();
  return corners.every((corner) => {
    const p = corner.clone().applyMatrix4(matrix).sub(hole.point);
    const depth = p.dot(hole.inward);
    return depth > -LOOSE && p.addScaledVector(hole.inward, -depth).length() < hole.radius + LOOSE;
  });
}

const isInLine = ({ diameter, point }, hole) => Boolean(diameter) && point.clone().sub(hole.point).projectOnPlane(hole.inward).length() < LOOSE;

/** Whether a student sees the middle of a round edge, or points at the edge itself. */
function isInPicture({ stage }, { point, away }) {
  const { x, y, z } = stage.project(point);
  return away <= REACH || (z <= 1 && x >= 0 && y >= 0 && x <= stage.width && y <= stage.height);
}

/** The centres of round edges: those in the clicked face, or of the whole part when no face was clicked. */
function roundEdges(view, part) {
  const inFace = view.hit ? faceUnder(view, part) : () => true;
  return part.shape.snaps.circles.filter((c) => c.rim.every(inFace)).map((c) => roundEdge(view, part, c)).filter((c) => c.seen.length && isKept(view, c.point));
}

/** The centre of a round edge. `seen` are places that prove that the edge is drawn. */
function roundEdge(view, part, circle) {
  const matrix = part.drawn();
  const point = circle.center.clone().applyMatrix4(matrix);
  const rim = circle.rim.map((p) => p.clone().applyMatrix4(matrix));
  let [away, nearest] = [Infinity, null];
  rim.forEach((p, i) => {
    const place = onSegment(view, p, rim[(i + 1) % rim.length]);
    if (place && awayFrom(view, place) < away) [away, nearest] = [awayFrom(view, place), place];
  });
  return {
    part, point, kind: circle.hole ? "hole centre" : "centre of a round edge", face: circle.face, diameter: 2 * circle.radius,
    away: Math.min(away, awayFrom(view, point)), seen: nearest ? [nearest, ...rim.filter((p, i) => i % 3 === 0 && isKept(view, p))] : [],
  };
}

/** The place on a segment that is nearest to the pointer on the page, or null when the segment is not in the picture. */
function onSegment({ stage, x, y, plane }, a, b) {
  const near = stage.camera.near * (1 + 1e-9);
  for (const inside of [(p) => stage.ahead(p) - near, ...(plane ? [(p) => -plane.distanceToPoint(p)] : [])]) {
    const [h, k] = [inside(a), inside(b)];
    if (h < 0 && k < 0) return null;
    if (h < 0) a = a.clone().lerp(b, h / (h - k));
    else if (k < 0) b = a.clone().lerp(b, h / (h - k));
  }
  const [p, q] = [stage.project(a), stage.project(b)];
  const [dx, dy] = [q.x - p.x, q.y - p.y];
  const t = Math.min(Math.max(((x - p.x) * dx + (y - p.y) * dy) / (dx * dx + dy * dy || 1), 0), 1);
  // In perspective the middle on the page is not the middle of the segment.
  const [u, v] = stage.perspective ? [t * stage.ahead(a), (1 - t) * stage.ahead(b)] : [t, 1 - t];
  return a.clone().lerp(b, u / (u + v));
}

/** Corners and other ends of edges: those of the clicked face, or of the whole part when no face was clicked. */
function edgePoints(view, part) {
  const { stage, hit, plane } = view;
  const matrix = part.drawn();
  const onCut = hit?.triangle < 0;
  const offer = (point, kind, more) => ({ part, point, kind, away: awayFrom(view, point), seen: [point], ...more });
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
  const { x, y, z } = stage.project(point);
  if (Math.abs(z) > 1) return false;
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
const worldNormal = (pick) => pick.flat.clone().transformDirection(pick.part.matrix);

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

/** What was picked, in words: which hole or corner, in which face, of which part. Without a flat face it says where. */
export function describePick(pick) {
  const { part, kind, diameter, face, rough } = pick;
  const what = kind + (diameter ? `, Ø ${length(diameter)},` : "");
  const at = pick.local.clone().applyMatrix4(part.matrix);
  const place = (axis) => `${axis.toUpperCase()} = ${length(at[axis])}`;
  if (!face) return `${what} of ${part.path} (at ${rough ? "about " : ""}${["x", "y", "z"].map(place).join(", ")})`;
  const normal = worldNormal(pick);
  const way = WAYS.find(([axis]) => Math.abs(normal[axis]) > PARALLEL);
  const looks = way ? `faces ${normal[way[0]] > 0 ? way[1] : way[2]}, at ${place(way[0])}` : "slanted";
  const name = faceName(pick);
  return `${what} in ${name ? `the ${name.replaceAll("_", " ")} face` : "a face"} of ${part.path} (${looks})`;
}

/**
 * Distances between two picks on the assembled robot, also while the parts are drawn pulled apart. When both are in
 * flat faces that are parallel, `faces` is the distance between these and `along` the distance in them; otherwise
 * both are null. `slanted` says whether the distance is neither in one face nor square to it, and null means that
 * nobody knows, because no face was clicked. `ends` is where to draw the line.
 */
export function measure(a, b) {
  const [p, q] = [a, b].map((pick) => pick.local.clone().applyMatrix4(pick.part.matrix));
  const delta = q.clone().sub(p);
  const [n, m] = [a, b].map((pick) => pick.flat && worldNormal(pick));
  const split = [n, m].filter(Boolean).map((n) => ({ faces: Math.abs(delta.dot(n)), along: delta.clone().projectOnPlane(n).length() }));
  const counts = (mm) => Math.abs(mm) > SMALLEST;
  const slanted = split.length ? split.every(({ faces, along }) => counts(faces) && counts(along)) : delta.toArray().filter(counts).length > 1 ? null : false;
  const parallel = n && m && Math.abs(n.dot(m)) > PARALLEL;
  return {
    ends: [worldPoint(a), worldPoint(b)], distance: delta.length(), delta: new Vector3(Math.abs(delta.x), Math.abs(delta.y), Math.abs(delta.z)),
    faces: parallel ? split[0].faces : null, along: parallel ? split[0].along : null, slanted, rough: a.rough || b.rough,
  };
}
