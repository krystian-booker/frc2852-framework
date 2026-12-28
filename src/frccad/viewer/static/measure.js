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
const WIDE = 3; // an opening is more than this many times as wide as a hole behind it; the holes for one screw differ less
const PARALLEL = Math.cos((0.1 * Math.PI) / 180);
const ARC = Math.PI / 3; // a floor that follows the wall of a hole at least this far belongs to the hole. A rib does not
const STEP = Math.PI / 6; // no round edge is drawn with longer straight pieces

/**
 * What a click at a page position means: a hole centre, a corner or a plain point. It is null when nothing is there,
 * and when nobody can tell which of two holes is meant.
 *
 * A click into a hole means the middle of the hole: at the height of its floor, or of the end of a screw or shaft in it,
 * when that is what was clicked, otherwise at its edge that is nearest to the eye. A click on another face means a place
 * in that face. A click beside the model means the nearest corner or round edge.
 */
export function snap(stage, x, y) {
  const view = viewAt(stage, x, y);
  const { hit, face } = view;
  const { hole, unsure } = holeUnder(view);
  if (unsure) return null;
  const inside = hole && isClicked(view, hole);
  if (hole && !inside) return pickOf(view, hole);

  // In a hole counts what lies within its wall, but no corner of a screw's socket or of a shaft.
  const filled = inside && isFilling(hit.part, hole);
  const counts = (c) => !inside || ((c.diameter || !filled) && (c.onCut || fromAxis(c.point, hole) < hole.radius - LOOSE));
  const isSeen = (c) => c.seen.some((p) => isDrawn(stage, p));
  const parts = hit ? [hit.part] : stage.visibleParts().filter((p) => isNear(view, p));
  const found = parts.flatMap((p) => [...edgePoints(view, p), ...roundEdges(view, p)]).filter(counts);
  const middle = inside && (filled || hit.part === hole.part) ? middleOf(view, hole) : null;
  if (middle) found.push(middle); // for a floor that has no round edge
  found.sort((a, b) => a.away - b.away);
  // The floor was clicked, so it is in sight, although its edge can lie exactly behind the edge of the hole.
  const floors = found.filter((c) => inside && (c.diameter || c === middle) && isInLine(c.point, hole));
  const floor = floors.find(isSeen) ?? floors[0];
  const near = found.filter((c) => c === floor || (c.away <= REACH && isSeen(c)));
  if (near.length) {
    if (face?.normal) return pickOf(view, near[0]); // all of them lie in one plane
    const far = (c) => c.point.distanceTo(view.ray.origin);
    return pickOf(view, near.filter((c) => c.away <= near[0].away + ALIKE).sort((a, b) => far(a) - far(b))[0]);
  }
  if (filled) return pickOf(view, hole);
  if (!hit) return null;
  return pickOf(view, { ...hit, kind: face ? `point${face.normal ? "" : " on a curved face"}` : "point on the cut face", onCut: !face, rough: face && !face.normal });
}

/** Whether a click takes nothing because it can mean two holes. */
export const isUnsure = (stage, x, y) => holeUnder(viewAt(stage, x, y)).unsure;

function viewAt(stage, x, y) {
  const hit = stage.pick(x, y);
  const face = hit?.triangle >= 0 ? hit.part.shape.faceOf(hit.triangle) : null; // null also on a section face
  return { stage, x, y, hit, face, ray: stage.rayAt(x, y), plane: stage.cutPlane() };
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
 * The `hole` that the pointer is in, or null, and whether the page is `unsure` that it is this one.
 *
 * Of the holes along the line of sight whose middle is in the picture, it is the nearest to the eye. A narrower one
 * behind it wins when it is a step in the floor of that one, or when that one is a wide opening and the whole edge of
 * the narrower one is in sight. The page is unsure when a wide opening hides part of the edge of a narrower hole that
 * is not in line with it.
 */
function holeUnder(view) {
  const { stage, hit, ray } = view;
  const all = [];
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
      if (!hit || hit.distance > depth + TOUCH) all.push({ ...roundEdge(view, part, circle), circle, inward, depth, radius: circle.radius });
    }
  }
  all.sort((a, b) => a.depth - b.depth);
  const isStep = (h, hole) => h.face && isInside(h.part, h.part.shape.faceAt(h.circle.vertex), hole);
  // In perspective the ends of a hole are at different places on the page. The near one counts, or a floor that was clicked.
  const nearEnd = (h) => all.find((f) => isInLine(h.point, f) && !isBehindOpening(h, f) && !isStep(h, f)) ?? h;
  const isShown = (h) => isInPicture(view, h) || (isClicked(view, h) && isInPicture(view, { point: atDepth(h, hit.point) }));
  const inPicture = all.filter((h) => isShown(nearEnd(h)));
  const isWhole = (h) => h.seen.every((p) => isDrawn(stage, p));
  const isOther = (h, hole) => h.face && isBehindOpening(h, hole) && isWhole(h);
  const [first = null, ...behind] = hit || inPicture.length ? inPicture : all;
  const hole = behind.reduce((hole, h) => (isStep(h, hole) || isOther(h, hole) ? h : hole), first);
  const unsure = hole !== null && all.some((h) => h.face && isBehindOpening(h, hole) && !isInLine(h.point, hole));
  return { hole, unsure };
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

const isBehindOpening = (hole, front) => hole.radius * WIDE < front.radius - TOUCH;
/** Whether what was clicked is a flat face within a hole. */
const isClicked = ({ hit, face }, hole) => Boolean(face?.normal) && isInside(hit.part, face, hole);
const fromAxis = (point, hole) => point.clone().sub(hole.point).projectOnPlane(hole.inward).length();
const isInLine = (point, hole) => fromAxis(point, hole) < LOOSE;
const depthOf = (point, hole) => point.clone().sub(hole.point).dot(hole.inward);
const atDepth = (hole, point) => hole.point.clone().addScaledVector(hole.inward, depthOf(point, hole));

/**
 * The middle of a hole at the height of the flat face that was clicked in it. It is null when that face has nothing to do
 * with the middle, as the top of a boss or a rib in a recess. How wide the hole is there is not known.
 */
function middleOf(view, hole) {
  const { hit: { part, point: clicked }, face } = view;
  const matrix = part.drawn();
  if (Math.abs(face.normal.clone().transformDirection(matrix).dot(hole.inward)) < PARALLEL) return null;
  const point = atDepth(hole, clicked);
  if (!covers(face, point.clone().applyMatrix4(matrix.clone().invert())) && alongWall(face, matrix, hole) < ARC) return null;
  const kind = part === hole.part ? hole.kind : "middle of the hole";
  return { part, point, kind, face: face.normal, diameter: null, away: awayFrom(view, point), seen: [] };
}

/** Whether a place in the plane of a flat face lies in the face or at its border. */
const covers = ({ normal, triangles }, place) => triangles.some((corners) => corners.every((a, i) => {
  const side = corners[(i + 1) % 3].clone().sub(a);
  return side.clone().cross(place.clone().sub(a)).dot(normal) > -LOOSE * side.length();
}));

/** How far round a face follows the wall of a hole, in radians. */
function alongWall({ corners }, matrix, hole) {
  const [u, angles] = [new Vector3(hole.inward.y, hole.inward.z, hole.inward.x).cross(hole.inward).normalize(), []];
  const v = hole.inward.clone().cross(u);
  for (const corner of corners) {
    const p = corner.clone().applyMatrix4(matrix).sub(hole.point);
    const [x, y] = [p.dot(u), p.dot(v)];
    if (Math.hypot(x, y) > hole.radius - LOOSE) angles.push(Math.atan2(y, x));
  }
  angles.sort((a, b) => a - b);
  const gaps = angles.map((a, i) => (i ? a - angles[i - 1] : a - angles.at(-1) + 2 * Math.PI));
  return gaps.filter((gap) => gap < STEP).reduce((sum, gap) => sum + gap, 0);
}

/**
 * Whether another part sits in a hole in line with it, as a screw, a bearing or a shaft does, and not only behind it.
 * That is so on the assembled robot: the exploded view pulls the screw out.
 */
function isFilling(part, hole) {
  if (part === hole.part) return false;
  const [matrix, own] = [part.drawn(), hole.part.drawn()];
  const middles = [part.center(matrix), ...part.shape.snaps.circles.map((c) => c.center.clone().applyMatrix4(matrix))];
  if (!middles.some((p) => isInLine(p, hole))) return false;
  // The hole ends at its first edge that looks away from us. A step in it looks towards us.
  const ends = hole.part.shape.snaps.circles.filter((c) => c.hole && c.face?.clone().transformDirection(own).dot(hole.inward) > PARALLEL)
    .map((c) => c.center.clone().applyMatrix4(own)).filter((p) => isInLine(p, hole)).map((p) => depthOf(p, hole)).filter((d) => d > TOUCH);
  const nearest = part.shape.extreme(hole.inward.clone().transformDirection(matrix.clone().invert()).negate()).applyMatrix4(part.matrix);
  const mouth = hole.point.clone().sub(hole.part.offset);
  return nearest.sub(mouth).dot(hole.inward) < Math.min(...ends) - LOOSE;
}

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
