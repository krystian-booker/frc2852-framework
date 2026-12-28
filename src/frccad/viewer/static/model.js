// The assembly as data: reading the GLB, finding CAD edges, posing joints, naming parts and adding mass.
// Nothing here draws. Lengths are millimetres in robot axes (+X forward, +Y left, +Z up).

import { Box3, Matrix4, Vector3 } from "three";

const MAGIC = 0x46546c67; // "glTF"
const MM_PER_INCH = 25.4;

export async function loadModel(url) {
  const answer = await fetch(url, { cache: "no-store" });
  if (!answer.ok) throw new Error(`could not load the model: ${answer.status} ${await answer.text()}`);
  return new Model(await answer.arrayBuffer());
}

/** Read the parts of glTF that `frccad.export.glb` writes: triangles with normals, and flat colours. */
function readGlb(buffer) {
  const view = new DataView(buffer);
  if (buffer.byteLength < 20 || view.getUint32(0, true) !== MAGIC) throw new Error("this is not a GLB file");
  const jsonLength = view.getUint32(12, true);
  const json = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 20, jsonLength)));
  const binary = 20 + jsonLength + 8;
  const read = (index) => {
    const a = json.accessors[index];
    const v = json.bufferViews[a.bufferView];
    const start = binary + (v.byteOffset ?? 0) + (a.byteOffset ?? 0);
    const count = a.count * (a.type === "VEC3" ? 3 : 1);
    return a.componentType === 5126
      ? new Float32Array(buffer, start, count)
      : new Uint32Array(buffer, start, count);
  };
  return { json, read };
}

/** How far a joint really moves at a value: the value itself, or the point on its curve. */
function moved(curve, value) {
  if (!curve) return value;
  let i = 1;
  while (i < curve.length - 1 && curve[i][0] < value) i += 1;
  const [[a, x], [b, y]] = [curve[i - 1], curve[i]];
  return x + (y - x) * Math.min(Math.max((value - a) / (b - a), 0), 1);
}

export class Model {
  constructor(buffer) {
    const { json, read } = readGlb(buffer);
    const extras = json.scenes?.[json.scene ?? 0]?.extras?.frccad;
    if (!extras) throw new Error("this GLB has no frccad data; write it with frccad.export.glb.write_glb");
    this.name = extras.name;
    this.design = extras.design ?? ""; // what to type to get it; empty: the file does not say
    this.notes = extras.notes ?? []; // what its author wants a person to know
    this.joints = extras.joints ?? {};
    this.configurations = extras.configurations ?? {};
    this.start = extras.pose ?? {}; // the pose that the file was written at
    this.settings = extras.settings ?? null; // parameters that somebody changed; null: the file does not say
    this.findings = extras.findings ?? null; // null: the checks were not run
    this.checks = extras.checks ?? null; // {ran: {id: things looked at}, not_run: [id]}; null: the file does not say
    this.overlays = extras.overlays ?? [];

    this.shapes = new Map(); // part key -> Shape
    const looks = new Map(); // part path -> material
    const meshOf = new Map();
    for (const node of json.nodes ?? []) {
      if (node.mesh === undefined) continue;
      const mesh = json.meshes[node.mesh];
      const primitive = mesh.primitives[0];
      if (!this.shapes.has(mesh.name)) {
        const { POSITION, NORMAL } = primitive.attributes;
        this.shapes.set(mesh.name, new Shape(mesh.name, read(POSITION), read(NORMAL), read(primitive.indices)));
      }
      meshOf.set(node.name, mesh.name);
      looks.set(node.name, json.materials[primitive.material].pbrMetallicRoughness);
    }
    this.parts = (extras.parts ?? []).map((data, index) => new Part(data, index, this.shapes.get(meshOf.get(data.path)), looks.get(data.path)));
    this.byPath = new Map(this.parts.map((p) => [p.path, p]));
    this.pose = this.resolvePose({});
  }

  /** Every joint's value from the free joints' values; followers are calculated. */
  resolvePose(values) {
    if (typeof values === "string") {
      if (values !== "home" && !this.configurations[values]) {
        throw new Error(`no configuration "${values}"; known: ${["home", ...Object.keys(this.configurations)].join(", ")}`);
      }
      values = this.freeOnly(this.configurations[values] ?? {});
    }
    for (const path of Object.keys(values)) {
      if (!this.joints[path]) throw new Error(`no joint "${path}"; known: ${Object.keys(this.joints).join(", ") || "none"}`);
      if (this.joints[path].follows) throw new Error(`joint "${path}" follows "${this.joints[path].follows}", so set that one`);
    }
    const out = {};
    const resolve = (path) => {
      const j = this.joints[path];
      out[path] ??= j.follows ? j.ratio * resolve(j.follows) + j.offset : (values[path] ?? j.home);
      return out[path];
    };
    Object.keys(this.joints).forEach(resolve);
    return out;
  }

  freeOnly(values) {
    return Object.fromEntries(Object.entries(values).filter(([path]) => this.joints[path] && !this.joints[path].follows));
  }

  /** The free joint that sets this one: itself, unless it follows another. */
  leader(path) {
    return this.joints[path].follows ? this.leader(this.joints[path].follows) : path;
  }

  /** The parts that move when this joint does, also through a joint that follows it. */
  movedBy(joint) {
    return this.parts.filter((p) => p.data.moves_with.some((path) => path === joint || this.leader(path) === joint));
  }

  /** Move every part. Each joint contributes J M(q) J^-1, as described in `frccad.export.glb`. */
  setPose(values) {
    this.pose = this.resolvePose(values);
    const steps = (this.steps = new Map());
    for (const [path, joint] of Object.entries(this.joints)) {
      const frame = matrixOf(joint.frame);
      const q = moved(joint.curve, this.pose[path]);
      const motion = joint.kind === "revolute"
        ? new Matrix4().makeRotationZ((q * Math.PI) / 180)
        : new Matrix4().makeTranslation(0, 0, q);
      steps.set(path, frame.clone().multiply(motion).multiply(frame.clone().invert()));
    }
    const chains = new Map(); // parts moved by the same joints share one matrix
    for (const part of this.parts) {
      const key = part.data.moves_with.join("\n");
      if (!chains.has(key)) {
        chains.set(key, part.data.moves_with.reduce((m, path) => m.multiply(steps.get(path)), new Matrix4()));
      }
      part.matrix.multiplyMatrices(chains.get(key), part.rest);
    }
  }

  /** Which way a joint's Z axis points now, after the joints before it have moved. */
  axisOf(path) {
    const chain = this.parts.find((p) => p.data.moves_with.includes(path))?.data.moves_with ?? [path];
    const before = chain.slice(0, chain.indexOf(path)).reduce((m, name) => m.multiply(this.steps.get(name)), new Matrix4());
    return new Vector3(0, 0, 1).transformDirection(before.multiply(matrixOf(this.joints[path].frame)));
  }

  /** Parts named by a path, a subassembly path, or a pattern with `*`. No match is an error, never a blank picture. */
  find(pattern) {
    const text = pattern.replace(/\/$/, "");
    const wild = text.includes("*")
      && new RegExp(`^${text.split("*").map((s) => s.replace(/[.+?^${}()|[\]\\]/g, "\\$&")).join(".*")}$`);
    const found = this.parts.filter((p) => (wild ? wild.test(p.path) : p.path === text || p.path.startsWith(`${text}/`)));
    if (!found.length) {
      const top = [...new Set(this.parts.map((p) => p.path.split("/")[0]))];
      throw new Error(`no part or subassembly matches "${pattern}"; top level: ${top.slice(0, 20).join(", ")}${top.length > 20 ? ", ..." : ""}`);
    }
    return found;
  }

  findAll(patterns) {
    return [...new Set((patterns ?? []).flatMap((p) => this.find(p)))];
  }

  /** Mass and centre of mass at the current pose. Reference items (game pieces, field) do not count. */
  massOf(parts = this.parts) {
    const real = parts.filter((p) => p.data.origin !== "reference");
    const known = real.filter((p) => p.data.mass_kg !== null);
    const mass = known.reduce((sum, p) => sum + p.data.mass_kg, 0);
    const center = new Vector3();
    for (const p of known) center.addScaledVector(p.massCenter(), p.data.mass_kg);
    const rough = known.filter((p) => ["estimated", "provisional", "unknown"].includes(p.data.mass_status));
    return {
      mass,
      center: mass > 0 ? center.divideScalar(mass) : null,
      counted: real.length,
      missing: real.length - known.length,
      estimated: rough.length,
    };
  }
}

export class Part {
  constructor(data, index, shape, look) {
    if (!shape) throw new Error(`the GLB lists ${data.path} but has no geometry for it`);
    this.data = data;
    this.index = index;
    this.path = data.path;
    this.shape = shape;
    this.color = look.baseColorFactor.slice(0, 3); // linear, as glTF defines it
    this.opacity = look.baseColorFactor[3];
    this.rest = matrixOf(data.frame); // every joint at zero
    this.matrix = this.rest.clone();
    this.offset = new Vector3(); // exploded-view shift, set by the stage
  }

  /** Where the part is drawn, including any exploded-view shift. */
  drawn() {
    const m = this.matrix.clone();
    m.elements[12] += this.offset.x;
    m.elements[13] += this.offset.y;
    m.elements[14] += this.offset.z;
    return m;
  }

  corners(matrix = this.drawn()) {
    const { min, max } = this.shape;
    return Array.from({ length: 8 }, (_, i) =>
      new Vector3(i & 1 ? max.x : min.x, i & 2 ? max.y : min.y, i & 4 ? max.z : min.z).applyMatrix4(matrix));
  }

  /** The space the part really fills, along the robot's axes. The turned box of a turned part is larger. */
  extent(matrix = this.matrix) {
    const m = matrix.elements;
    const rows = [0, 1, 2].map((k) => [m[k], m[k + 4], m[k + 8]]);
    if (rows.every((row) => row.some((v) => Math.abs(v) > 1 - 1e-9))) return new Box3().setFromPoints(this.corners(matrix));
    const turn = rows.join();
    if (this.turned?.turn !== turn) { // kept, because most parts do not turn from one drawing to the next
      const { position } = this.shape;
      const ends = rows.map(([x, y, z]) => {
        let [low, high] = [Infinity, -Infinity];
        for (let i = 0; i < position.length; i += 3) {
          const v = x * position[i] + y * position[i + 1] + z * position[i + 2];
          if (v < low) low = v;
          if (v > high) high = v;
        }
        return [low, high];
      });
      this.turned = { turn, low: new Vector3(...ends.map((e) => e[0])), high: new Vector3(...ends.map((e) => e[1])) };
    }
    const place = new Vector3().setFromMatrixPosition(matrix);
    return new Box3(this.turned.low.clone().add(place), this.turned.high.clone().add(place));
  }

  center(matrix = this.matrix) {
    return this.shape.min.clone().add(this.shape.max).multiplyScalar(0.5).applyMatrix4(matrix);
  }

  massCenter() {
    return new Vector3(...this.data.center_of_mass).applyMatrix4(this.matrix);
  }

  get approximate() {
    return ["simplified", "envelope", "incomplete"].includes(this.data.representation);
  }
}

/** One distinct geometry, shared by every part with the same key. */
export class Shape {
  constructor(key, position, normal, index) {
    this.key = key;
    this.position = position;
    this.normal = normal;
    this.index = index;
    this.min = new Vector3(Infinity, Infinity, Infinity);
    this.max = new Vector3(-Infinity, -Infinity, -Infinity);
    const p = new Vector3();
    for (let i = 0; i < position.length; i += 3) {
      p.fromArray(position, i);
      this.min.min(p);
      this.max.max(p);
    }
    Object.assign(this, findLines(position, normal, index)); // edges, bends, and which vertices are curved
  }

  vertex(i, out = new Vector3()) {
    return out.fromArray(this.position, i * 3);
  }

  /** Points worth snapping to: those on sharp edges, and the centres of round edges. */
  get snaps() {
    this._snaps ??= snapPoints(this);
    return this._snaps;
  }

  /**
   * The size along the part's own X, Y and Z, each with whether it is `exact`. A curved surface can bulge a
   * little beyond the triangles that draw it.
   */
  get size() {
    this._size ??= ["x", "y", "z"].map((k, axis) => ({
      mm: this.max[k] - this.min[k],
      exact: [this.min[k], this.max[k]].every((end) => this.reaches(axis, end)),
    }));
    return this._size;
  }

  /** Whether the real surface ends at this value too: at a corner, or where it is square to the axis. */
  reaches(axis, end) {
    const places = new Map(); // place -> the sum of the curved normals there; a seam has two that differ
    for (let i = 0; i < this.position.length / 3; i++) {
      if (Math.abs(this.position[i * 3 + axis] - end) > 1e-4) continue;
      const n = new Vector3().fromArray(this.normal, i * 3);
      if (Math.abs(n.getComponent(axis)) > 0.9999) return true;
      const sum = getOrAdd(places, spot(this.vertex(i)), () => new Vector3());
      if (this.curved[i]) sum.add(n);
    }
    return [...places.values()].some((sum) => !sum.lengthSq() || Math.abs(sum.normalize().getComponent(axis)) > 0.9999);
  }

  /** The corner that lies furthest in a direction, both in the part's own coordinates. */
  extreme({ x, y, z }) {
    const { position } = this;
    let [far, best] = [-Infinity, 0];
    for (let i = 0; i < position.length; i += 3) {
      const v = x * position[i] + y * position[i + 1] + z * position[i + 2];
      if (v > far) [far, best] = [v, i / 3];
    }
    return this.vertex(best);
  }

  /** For each vertex, the CAD face it belongs to. The kernel meshes each face with its own vertices. */
  get faces() {
    if (!this._faces) {
      const parent = new Uint32Array(this.position.length / 3).map((_, i) => i);
      const root = (i) => {
        while (parent[i] !== i) i = parent[i] = parent[parent[i]];
        return i;
      };
      for (let t = 0; t < this.index.length; t += 3) {
        parent[root(this.index[t + 1])] = root(this.index[t]);
        parent[root(this.index[t + 2])] = root(this.index[t]);
      }
      this._faces = parent.map((_, i) => root(i));
    }
    return this._faces;
  }

  /**
   * The CAD face that a vertex belongs to: its outward `normal` when it is flat, otherwise null, its `corners` as
   * points, the `spots` of these, and its `triangles` as three points each.
   */
  faceAt(vertex) {
    this._faceAt ??= new Map();
    return getOrAdd(this._faceAt, this.faces[vertex], () => {
      const first = new Vector3().fromArray(this.normal, vertex * 3);
      const n = new Vector3();
      const corners = [];
      let flat = true;
      this.faces.forEach((face, i) => {
        if (face !== this.faces[vertex]) return;
        corners.push(this.vertex(i));
        if (n.fromArray(this.normal, i * 3).dot(first) < 0.99999) flat = false;
      });
      const triangles = [];
      for (let t = 0; t < this.index.length; t += 3) {
        if (this.faces[this.index[t]] === this.faces[vertex]) triangles.push([0, 1, 2].map((k) => this.vertex(this.index[t + k])));
      }
      return { normal: flat ? first : null, corners, spots: new Set(corners.map(spot)), triangles };
    });
  }

  faceOf(triangle) {
    return this.faceAt(this.index[triangle * 3]);
  }
}

/**
 * Lines to draw on a solid: its real edges, and the places where a curved face might form an outline.
 *
 * Each CAD face has its own vertices, so a triangle side used only once lies on a face boundary. That finds
 * true edges without guessing from angles, so round holes stay clean. A boundary where the surface carries on
 * smoothly, such as the seam of a cylinder or the start of a fillet, counts as part of the curve.
 *
 * `edges` holds pairs of points. `bends` holds pairs of points followed by the facet normals on each side.
 */
function findLines(position, normal, index) {
  const vertices = position.length / 3;
  const dot = (i, j) => normal[i * 3] * normal[j * 3] + normal[i * 3 + 1] * normal[j * 3 + 1] + normal[i * 3 + 2] * normal[j * 3 + 2];
  const curved = new Uint8Array(vertices);
  const facet = new Float32Array(index.length); // the true normal of each triangle
  const [p, q, r] = [new Vector3(), new Vector3(), new Vector3()];
  for (let t = 0; t < index.length; t += 3) {
    const [a, b, c] = [index[t], index[t + 1], index[t + 2]];
    if (dot(a, b) < 0.99999 || dot(b, c) < 0.99999) curved[a] = curved[b] = curved[c] = 1;
    p.fromArray(position, a * 3);
    q.fromArray(position, b * 3).sub(p);
    r.fromArray(position, c * 3).sub(p);
    q.cross(r).normalize().toArray(facet, t);
  }

  // Group triangle sides by their lower vertex, so the two sides of an edge are found without a big sort.
  const starts = new Uint32Array(vertices + 1);
  const ends = (i) => [index[i], index[i % 3 === 2 ? i - 2 : i + 1]];
  for (let i = 0; i < index.length; i++) starts[Math.min(...ends(i)) + 1]++;
  for (let v = 0; v < vertices; v++) starts[v + 1] += starts[v];
  const slots = new Uint32Array(index.length);
  const next = starts.slice();
  for (let i = 0; i < index.length; i++) slots[next[Math.min(...ends(i))]++] = i;

  const edges = [];
  const bends = [];
  const bend = (a, b, one, two) => {
    const [i, j] = [one - (one % 3), two - (two % 3)];
    const turn = facet[i] * facet[j] + facet[i + 1] * facet[j + 1] + facet[i + 2] * facet[j + 2];
    if (turn > 0.99999) return;
    for (const v of [a, b]) bends.push(position[v * 3], position[v * 3 + 1], position[v * 3 + 2]);
    for (const k of [i, j]) bends.push(facet[k], facet[k + 1], facet[k + 2]);
  };
  const point = (i) => spot(p.fromArray(position, i * 3));
  const boundary = new Map(); // the edge's position in space -> [vertex a, vertex b, triangle side, sharp]
  for (let v = 0; v < vertices; v++) {
    const partner = new Map(); // higher vertex -> triangle side
    for (let s = starts[v]; s < starts[v + 1]; s++) {
      const [a, b] = ends(slots[s]);
      const high = a === v ? b : a;
      if (partner.has(high)) {
        if (curved[v]) bend(v, high, partner.get(high), slots[s]);
        partner.delete(high);
      } else partner.set(high, slots[s]);
    }
    for (const [high, side] of partner) {
      let [a, b] = [v, high];
      let [pa, pb] = [point(a), point(b)];
      if (pa === pb) continue;
      if (pa > pb) [a, b, pa, pb] = [b, a, pb, pa];
      const other = boundary.get(`${pa} ${pb}`);
      if (!other) boundary.set(`${pa} ${pb}`, [a, b, side, true]);
      // Normals on a curved face are averaged, so they may differ by one facet angle across a smooth join.
      else if (dot(a, other[0]) > (curved[a] || curved[other[0]] ? 0.94 : 0.9998)) {
        other[3] = false;
        bend(a, b, other[2], side);
      }
    }
  }
  for (const [a, b, , sharp] of boundary.values()) {
    if (sharp) for (const v of [a, b]) edges.push(position[v * 3], position[v * 3 + 1], position[v * 3 + 2]);
  }
  return { edges: new Float32Array(edges), bends: new Float32Array(bends), curved };
}

/**
 * A place as text, to the nearest 0.001 mm, so that points of different faces can be compared. The 0.3 keeps the
 * usual sizes, such as 1/16 in = 1.5875 mm, off the limit between two numbers.
 */
export const spot = (p) => `${Math.round(p.x * 1e3 + 0.3)},${Math.round(p.y * 1e3 + 0.3)},${Math.round(p.z * 1e3 + 0.3)}`;

function getOrAdd(map, key, make) {
  if (!map.has(key)) map.set(key, make());
  return map.get(key);
}

/**
 * `points` are the ends of all sharp edges that are not on a circle, each with whether it is a `corner`: a place
 * where three or more edges meet. `circles` are the round edges, each with its `center`, `radius`, `normal` and `rim`,
 * whether it is a `hole`, the outward normal of the `face` that it lies in, or null when no flat face has it, and a
 * `vertex` of that face.
 */
function snapPoints(shape) {
  const { edges, position, normal } = shape;
  const ids = new Map();
  const points = [];
  const links = [];
  const idOf = (i) => {
    const p = new Vector3().fromArray(edges, i);
    const key = spot(p);
    if (!ids.has(key)) {
      ids.set(key, points.length);
      points.push(p);
      links.push([]);
    }
    return ids.get(key);
  };
  for (let i = 0; i < edges.length; i += 6) {
    const [a, b] = [idOf(i), idOf(i + 3)];
    links[a].push(b);
    links[b].push(a);
  }
  const circles = [];
  const onCircle = new Set();
  const visited = new Set();
  points.forEach((_, start) => {
    if (visited.has(start) || links[start].length !== 2) return;
    const loop = [];
    for (let previous = -1, at = start; at !== undefined && !visited.has(at) && links[at].length === 2;) {
      visited.add(at);
      loop.push(at);
      [previous, at] = [at, links[at].find((n) => n !== previous && !visited.has(n))];
    }
    const closed = loop.length >= 8 && links[loop.at(-1)].includes(start);
    const circle = closed && fitCircle(loop.map((i) => points[i]));
    if (circle) {
      circles.push(circle);
      loop.forEach((i) => onCircle.add(i));
    }
  });
  // What the surfaces do at one point of each rim tells a hole from the end of a shaft.
  const rims = new Map(circles.map((c) => [spot(c.rim[0]), c]));
  const n = new Vector3();
  for (let i = 0; i < position.length / 3; i++) {
    const circle = rims.get(spot(shape.vertex(i, n)));
    if (!circle) continue;
    const inward = circle.center.clone().sub(n).normalize();
    n.fromArray(normal, i * 3);
    if (Math.abs(n.dot(circle.normal)) > 0.9999) Object.assign(circle, { face: n.clone(), vertex: i });
    else if (n.dot(inward) > 0.05) circle.hole = true;
  }
  return {
    circles,
    points: points.map((at, i) => ({ at, corner: links[i].length !== 2 })).filter((_, i) => !onCircle.has(i)),
  };
}

function fitCircle(points) {
  const [a, b, c] = [0, 1, 2].map((i) => points[Math.floor((i * points.length) / 3)]);
  const ab = b.clone().sub(a);
  const ac = c.clone().sub(a);
  const n = ab.clone().cross(ac);
  if (n.lengthSq() < 1e-12) return null;
  const center = n.clone().cross(ab).multiplyScalar(ac.lengthSq())
    .add(ac.clone().cross(n).multiplyScalar(ab.lengthSq()))
    .divideScalar(2 * n.lengthSq()).add(a);
  const radius = center.distanceTo(a);
  const round = points.every((p) => Math.abs(p.distanceTo(center) - radius) < 0.01);
  return round ? { center, radius, normal: n.normalize(), rim: points, hole: false, face: null, vertex: null } : null;
}

/** A row-major 3x4 list, as the GLB stores frames. */
export function matrixOf(m) {
  return new Matrix4().set(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], 0, 0, 0, 1);
}

// Text ------------------------------------------------------------------------------------------------

export const inches = (mm, places = 3) => `${(mm / MM_PER_INCH).toFixed(places)} in`;
export const length = (mm) => `${inches(mm)} (${mm.toFixed(2)} mm)`;
export const mass = (kg) => `${(kg / 0.45359237).toFixed(2)} lb (${kg.toFixed(3)} kg)`;
export const jointValue = (joint, q) => (joint.kind === "revolute" ? `${q.toFixed(1)}°` : `${inches(q, 2)} (${q.toFixed(1)} mm)`);
export const outsideLimits = (joint, q) => q < joint.lower - 1e-6 || q > joint.upper + 1e-6;
