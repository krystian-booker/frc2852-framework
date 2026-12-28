// The 3D scene. The interactive viewer and the headless renderer both draw through this one class, so an
// agent's picture and a student's screen always agree.

import {
  Box3, BoxGeometry, BufferAttribute, BufferGeometry, Color, DoubleSide, Group, InstancedBufferAttribute, InstancedMesh,
  Matrix4, Mesh, MeshBasicMaterial, OrthographicCamera, PerspectiveCamera, Plane, PlaneGeometry, Ray, Scene, ShapeUtils,
  Vector2, Vector3, WebGLRenderer,
} from "three";
import { matrixOf, spot } from "./model.js";
import { capMaterial, faceMaterial, lineMaterial, overlapMaterial, sharedUniforms } from "./shaders.js";

// Robot axes: +X forward, +Y left, +Z up. `from` points from the robot to the viewer's eye.
// The side views and the top follow the usual third-angle layout, with forward to the right.
export const VIEWS = {
  front: { from: [1, 0, 0], up: [0, 0, 1], note: "robot left is on the right" },
  back: { from: [-1, 0, 0], up: [0, 0, 1], note: "robot left is on the left" },
  left: { from: [0, 1, 0], up: [0, 0, 1], note: "forward is to the left" },
  right: { from: [0, -1, 0], up: [0, 0, 1], note: "forward is to the right" },
  top: { from: [0, 0, 1], up: [0, 1, 0], note: "forward is to the right" },
  bottom: { from: [0, 0, -1], up: [0, -1, 0], note: "forward is to the right" },
  iso: { from: [1, -1, 0.9], up: [0, 0, 1], note: "from the front right, above" },
  iso_back: { from: [-1, 1, 0.9], up: [0, 0, 1], note: "from the back left, above" },
};

export const THEMES = {
  light: { background: "#f5f7f9", ink: "#1b232c", soft: "#5b6875", halo: "#f5f7f9", select: "#1769d2" },
  dark: { background: "#14181d", ink: "#e8edf2", soft: "#9aa7b4", halo: "#14181d", select: "#5aa2ff" },
};

// Highlight colours in the order they are handed out: far apart, and distinct for colour-blind readers.
export const MARKS = ["#e0383e", "#2b7de9", "#f2a31b", "#1f9d6b", "#a259d9", "#0fa3b1"];
export const SEVERITY = { error: "#e0383e", warning: "#e08a00", unresolved: "#a259d9", info: "#2b7de9" };
export const OVERLAP = "#ffd400"; // where a section cuts two parts in the same place
export const OVERLAY = { envelope: "#0fa3b1", keep_out: "#e0383e" };

const FOV = 28;
const EDGE_WIDTH = 1.4;
const GHOST_OPACITY = 0.13;
const Z = new Vector3(0, 0, 1);

export class Stage {
  constructor(canvas) {
    this.renderer = new WebGLRenderer({ canvas, antialias: true, stencil: true, powerPreference: "high-performance" });
    this.renderer.sortObjects = false; // the layers below are already in drawing order
    this.scene = new Scene();
    this.overlap = new Mesh(new PlaneGeometry(1, 1), overlapMaterial(OVERLAP));
    this.overlap.frustumCulled = false;
    this.layers = { solid: new Group(), caps: new Group(), overlap: this.overlap, lines: new Group(), ghost: new Group(), extras: new Group() };
    this.scene.add(...Object.values(this.layers));
    this.shared = sharedUniforms();
    this.materials = {
      solid: faceMaterial(this.shared),
      caps: capMaterial(this.shared),
      ghost: faceMaterial(this.shared, { transparent: true }),
      line: lineMaterial(this.shared, EDGE_WIDTH),
      outline: lineMaterial(this.shared, EDGE_WIDTH * 1.5),
      free: lineMaterial(this.shared, 2), // for overlays, which a section never cuts
    };
    const clear = { transparent: true, depthWrite: false, side: DoubleSide };
    this.overlayFaces = {
      envelope: new MeshBasicMaterial({ color: OVERLAY.envelope, opacity: 0.035, ...clear }),
      keep_out: new MeshBasicMaterial({ color: OVERLAY.keep_out, opacity: 0.2, ...clear }),
    };
    this.persp = new PerspectiveCamera(FOV);
    this.ortho = new OrthographicCamera();
    this.camera = this.ortho;
    this.target = new Vector3();
    this.batches = [];
    this.setTheme("light");
    this.resetState();
  }

  resetState() {
    this.hidden = new Set(); // parts
    this.only = null; // when set, the only parts shown
    this.selected = new Set();
    this.marked = new Map(); // part -> colour, or null for its own
    this.ghosted = new Set(); // parts made see-through
    this.fadeOthers = false; // when parts are marked, fade the rest
    this.style = "shaded"; // shaded, xray or lines
    this.cut = null; // {axis: "x" | "y" | "z", at: mm, flip: boolean}; flip keeps the far side
    this.explode = 0;
    this.show = { edges: true, boxes: false, zones: true, limits: true };
  }

  setTheme(name) {
    this.theme = THEMES[name];
    this.renderer.setClearColor(this.theme.background);
  }

  // Model ---------------------------------------------------------------------------------------------

  setModel(model) {
    for (const kind of ["solid", "lines", "ghost"]) this.clearLayer(kind);
    this.model = model;
    const groups = Map.groupBy(model.parts, (p) => p.shape);
    this.batches = [...groups].map(([shape, parts]) => {
      const batch = {
        parts,
        solid: instanced(faceGeometry(shape, parts.length), this.materials.solid, parts.length),
        ghost: instanced(faceGeometry(shape, parts.length), this.materials.ghost, parts.length),
        lines: instanced(lineGeometry(shape.edges, shape.bends), this.materials.line, parts.length),
      };
      for (const kind of ["solid", "lines", "ghost"]) this.layers[kind].add(batch[kind]);
      return batch;
    });
    model.setPose({});
  }

  clearLayer(name) {
    for (const mesh of [...this.layers[name].children]) {
      mesh.removeFromParent();
      mesh.geometry.dispose();
      mesh.dispose?.();
    }
  }

  isVisible(part) {
    return !this.hidden.has(part) && (this.only === null || this.only.has(part));
  }

  visibleParts() {
    return this.model.parts.filter((p) => this.isVisible(p));
  }

  /** Push the current state (pose, visibility, colours, section) to the graphics card. */
  update() {
    const visible = this.visibleParts();
    this.spread(visible);
    for (const batch of this.batches) {
      const counts = { solid: 0, ghost: 0, lines: 0 };
      const put = (kind, part, matrix, tint) => {
        const mesh = batch[kind];
        const i = counts[kind]++;
        matrix.toArray(mesh.instanceMatrix.array, i * 16);
        mesh.geometry.attributes.tint.array.set(tint, i * 4);
        if (mesh.geometry.attributes.slant) mesh.geometry.attributes.slant.array[i] = part.index % 2 ? 1 : -1;
      };
      for (const part of batch.parts) {
        if (!this.isVisible(part)) continue;
        const matrix = part.drawn();
        const face = this.faceTint(part);
        put(face[3] < 1 ? "ghost" : "solid", part, matrix, face);
        if (this.show.edges) put("lines", part, matrix, this.edgeTint(part, face));
      }
      for (const kind of ["solid", "ghost", "lines"]) {
        batch[kind].count = counts[kind];
        batch[kind].visible = counts[kind] > 0;
        batch[kind].instanceMatrix.needsUpdate = true;
        batch[kind].geometry.attributes.tint.needsUpdate = true;
        if (batch[kind].geometry.attributes.slant) batch[kind].geometry.attributes.slant.needsUpdate = true;
      }
    }
    this.updateCut(visible);
    this.rebuildExtras(visible);
    const box = this.bounds(visible);
    this.sphere = { center: box.getCenter(new Vector3()), radius: Math.max(box.getSize(new Vector3()).length() / 2, 1) };
    this.refreshDepth(); // picking starts at the near plane, so this may not wait for the next drawing
  }

  faceTint(part) {
    const chosen = this.selected.has(part);
    const mark = this.marked.get(part);
    const faded = this.fadeOthers && !this.marked.has(part) && !chosen;
    let [r, g, b] = part.color;
    let opacity = part.opacity;
    if (this.style === "lines") [r, g, b] = linear(this.theme.background);
    if (faded) [r, g, b] = linear(this.theme.soft);
    if (mark) [r, g, b] = linear(mark);
    if (chosen) [r, g, b] = linear(this.theme.select).map((v, i) => 0.7 * v + 0.3 * [r, g, b][i]);
    if (this.style === "xray" || this.ghosted.has(part)) opacity = Math.min(opacity, 0.22);
    if (faded) opacity = GHOST_OPACITY;
    else if (this.style === "lines" && !this.ghosted.has(part)) opacity = 1;
    return [r, g, b, opacity];
  }

  edgeTint(part, face) {
    const faded = this.fadeOthers && !this.marked.has(part) && !this.selected.has(part);
    const brightness = 0.21 * face[0] + 0.72 * face[1] + 0.07 * face[2];
    if (this.selected.has(part)) return [...linear(this.theme.select), 1];
    const [r, g, b] = this.style === "lines" || face[3] < 0.3 ? linear(this.theme.ink) : linear(brightness < 0.06 ? "#8b98a5" : "#10161c");
    return [r, g, b, faded ? 0.28 : 1];
  }

  /** Exploded view: every part moves away from the middle in proportion to how far out it already is. */
  spread(visible) {
    const middle = new Vector3();
    if (this.explode && visible.length) this.bounds(visible, (p) => p.matrix).getCenter(middle);
    for (const p of this.model.parts) {
      if (this.explode) p.offset.copy(p.center()).sub(middle).multiplyScalar(this.explode);
      else p.offset.set(0, 0, 0);
    }
  }

  bounds(parts, matrixFor = (p) => p.drawn()) {
    const box = new Box3();
    for (const p of parts) for (const c of p.corners(matrixFor(p))) box.expandByPoint(c);
    return box.isEmpty() ? new Box3(new Vector3(-100, -100, -100), new Vector3(100, 100, 100)) : box;
  }

  // Section -------------------------------------------------------------------------------------------

  /** The removed side is where normal . p > at. By default that is the side facing the eye. */
  cutPlane() {
    if (!this.cut) return null;
    const normal = new Vector3({ x: 1, y: 0, z: 0 }[this.cut.axis], { x: 0, y: 1, z: 0 }[this.cut.axis], { x: 0, y: 0, z: 1 }[this.cut.axis]);
    // A hair off the asked position, so the cut never runs exactly through the corners of a mesh.
    const plane = new Plane(normal, -this.cut.at - 0.00137);
    return this.cut.flip ? plane.negate() : plane;
  }

  updateCut(visible) {
    const plane = this.cutPlane();
    for (const material of [this.materials.solid, this.materials.ghost, this.materials.line]) {
      if (Boolean(material.defines.CUT) === Boolean(plane)) continue;
      if (plane) material.defines.CUT = 1;
      else delete material.defines.CUT;
      material.needsUpdate = true;
    }
    this.clearLayer("caps");
    this.cuts = new Map(); // part -> where the plane crosses it
    this.overlap.visible = Boolean(plane);
    if (!plane) return;
    this.shared.cut.value.set(...plane.normal.toArray(), plane.constant);
    this.overlap.position.copy(plane.coplanarPoint(new Vector3()));
    this.overlap.quaternion.setFromUnitVectors(Z, plane.normal);
    this.overlap.scale.setScalar(1e5); // mm: larger than any field

    const outline = [];
    const faces = { position: [], tint: [], slant: [] };
    for (const part of visible) {
      const { segments, bent } = cutOutline(part, plane);
      if (!segments.length) continue;
      this.cuts.set(part, { segments, bent });
      for (const v of segments) outline.push(v.x, v.y, v.z);
      const corners = fillOutline(segments, plane.normal);
      const tint = this.faceTint(part);
      for (const v of corners) {
        faces.position.push(v.x, v.y, v.z);
        faces.tint.push(...tint.slice(0, 3), Math.max(tint[3], 0.3));
        faces.slant.push(part.index % 2 ? 1 : -1);
      }
    }
    if (faces.position.length) {
      const g = new BufferGeometry();
      g.setAttribute("position", new BufferAttribute(new Float32Array(faces.position), 3));
      const mesh = instanced(g, this.materials.caps, 1);
      mesh.setMatrixAt(0, new Matrix4());
      g.setAttribute("tint", new BufferAttribute(new Float32Array(faces.tint), 4)); // per corner, not per part
      g.setAttribute("slant", new BufferAttribute(new Float32Array(faces.slant), 1));
      this.layers.caps.add(mesh);
    }
    if (outline.length) this.layers.caps.add(this.lines(outline, this.style === "shaded" ? "#10161c" : this.theme.ink, 1, this.materials.outline));
  }

  /** Corners of a part's section face. One is `rough` beside a curved surface, because triangles only come near to it. */
  cutCorners(part) {
    const cut = this.cuts.get(part);
    if (cut) cut.corners ??= outlineCorners(cut);
    return cut?.corners ?? [];
  }

  /** One set of line segments, given as a flat list of coordinates. */
  lines(points, color, opacity, material) {
    const mesh = instanced(lineGeometry(new Float32Array(points)), material, 1);
    mesh.setMatrixAt(0, new Matrix4());
    mesh.geometry.attributes.tint.array.set([...linear(color), opacity]);
    return mesh;
  }

  // Boxes and overlays --------------------------------------------------------------------------------

  rebuildExtras(visible) {
    this.clearLayer("extras");
    if (this.show.boxes) {
      const chosen = visible.filter((p) => this.selected.has(p));
      this.layers.extras.add(this.lines((chosen.length ? chosen : visible).flatMap((p) => boxLines(p.corners())), this.theme.select, 0.7, this.materials.line));
    }
    for (const overlay of this.shownOverlays()) {
      const { size, middle, matrix } = this.overlayBox(overlay);
      const color = OVERLAY[overlay.kind] ?? OVERLAY.envelope;
      const box = new Mesh(new BoxGeometry(...size.toArray()), this.overlayFaces[overlay.kind] ?? this.overlayFaces.envelope);
      box.position.copy(middle);
      box.updateMatrix();
      box.matrixAutoUpdate = false;
      box.matrix.premultiply(matrix);
      this.layers.extras.add(box);
      this.layers.extras.add(this.lines(boxLines(overlayCorners(size, middle, matrix)), color, 0.9, this.materials.free));
    }
  }

  /** The boxes to draw. One that belongs to a part goes with that part when it is hidden. */
  shownOverlays() {
    return this.model.overlays.filter(({ kind, part }) => (kind === "keep_out" ? this.show.zones : this.show.limits)
      && (!part || !this.model.byPath.has(part) || this.isVisible(this.model.byPath.get(part))));
  }

  overlayBox(overlay) {
    const [min, max] = [new Vector3(...overlay.min), new Vector3(...overlay.max)];
    const matrix = overlay.frame ? matrixOf(overlay.frame) : new Matrix4();
    if (overlay.part) {
      const part = this.model.byPath.get(overlay.part);
      if (!part) throw new Error(`overlay "${overlay.name}" is attached to "${overlay.part}", which is not a part`);
      matrix.premultiply(part.drawn());
    }
    const size = max.clone().sub(min);
    const middle = min.clone().add(max).multiplyScalar(0.5);
    return { size, middle, matrix, corners: overlayCorners(size, middle, matrix) };
  }

  // Camera --------------------------------------------------------------------------------------------

  get perspective() {
    return this.camera === this.persp;
  }

  /** Swap projection and keep the size of things at the target. */
  setPerspective(on) {
    if (on === this.perspective) return;
    const { direction, up, height } = this.pointOfView();
    this.camera = on ? this.persp : this.ortho;
    this.aim(direction, up, height);
  }

  pointOfView() {
    const offset = this.camera.position.clone().sub(this.target);
    const height = this.perspective
      ? 2 * offset.length() * Math.tan((FOV * Math.PI) / 360)
      : (this.ortho.top - this.ortho.bottom) / this.ortho.zoom;
    return { direction: offset.normalize(), up: this.camera.up.clone(), height, target: this.target.clone() };
  }

  /** Look at the target from `direction`, showing `height` mm of it from top to bottom. */
  aim(direction, up, height) {
    if (![...direction.toArray(), ...this.target.toArray(), height].every(Number.isFinite)) throw new Error("the camera has no place to look from");
    const d = direction.clone().normalize();
    // The ortho camera uses the same distance, so that switching projection keeps the depth range sensible.
    const distance = height / 2 / Math.tan((FOV * Math.PI) / 360);
    this.camera.up.copy(up);
    this.camera.position.copy(this.target).addScaledVector(d, distance);
    if (!this.perspective) {
      const half = height / 2;
      Object.assign(this.ortho, { top: half, bottom: -half, left: -half * this.aspect, right: half * this.aspect, zoom: 1 });
    }
    this.camera.lookAt(this.target);
    this.camera.updateMatrixWorld();
    this.refreshDepth();
  }

  refreshDepth() {
    const { center, radius } = this.sphere ?? { center: this.target, radius: 1000 };
    const reach = Math.max(radius, ...this.overlayReach()) * 1.05;
    const ahead = center.clone().sub(this.camera.position).dot(this.camera.getWorldDirection(new Vector3()));
    this.camera.far = Math.max(ahead + reach, 1);
    this.camera.near = this.perspective ? Math.max(ahead - reach, this.camera.far / 5000) : ahead - reach;
    if (this.perspective) this.camera.aspect = this.aspect;
    this.camera.updateProjectionMatrix();
  }

  overlayReach() {
    if (!this.model || !this.sphere) return []; // nothing is drawn yet
    return this.shownOverlays().flatMap((o) => this.overlayBox(o).corners.map((c) => c.distanceTo(this.sphere.center)));
  }

  /**
   * Move the camera so `points` fill the space inside `inset` (fractions of the picture kept free on each
   * side). Direction and projection stay the same. Without points it stays where it is.
   */
  fit(points, inset = { top: 0.06, right: 0.06, bottom: 0.06, left: 0.06 }, smallest = 10) {
    if (!points.length) return;
    const room = { x: 2 - 2 * (inset.left + inset.right), y: 2 - 2 * (inset.top + inset.bottom) };
    const middle = { x: inset.left - inset.right, y: inset.bottom - inset.top };
    let { direction, up, height } = this.pointOfView();
    this.target.copy(new Box3().setFromPoints(points).getCenter(new Vector3()));
    height = Math.max(height, smallest);
    this.aim(direction, up, height);
    const p = new Vector3();
    for (let round = 0; round < (this.perspective ? 8 : 2); round++) {
      const lo = { x: Infinity, y: Infinity };
      const hi = { x: -Infinity, y: -Infinity };
      for (const q of points) {
        p.copy(q).applyMatrix4(this.camera.matrixWorldInverse).applyMatrix4(this.camera.projectionMatrix);
        for (const k of ["x", "y"]) {
          lo[k] = Math.min(lo[k], p[k]);
          hi[k] = Math.max(hi[k], p[k]);
        }
      }
      const grow = Math.max((hi.x - lo.x) / room.x, (hi.y - lo.y) / room.y);
      const next = Math.max(height * grow, smallest);
      const right = new Vector3().setFromMatrixColumn(this.camera.matrixWorld, 0);
      const upward = new Vector3().setFromMatrixColumn(this.camera.matrixWorld, 1);
      this.target.addScaledVector(right, ((lo.x + hi.x) / 2) * (height / 2) * this.aspect - middle.x * (next / 2) * this.aspect);
      this.target.addScaledVector(upward, ((lo.y + hi.y) / 2) * (height / 2) - middle.y * (next / 2));
      height = next;
      this.aim(direction, up, height);
    }
  }

  /** The space that parts really fill, assembled or as they are drawn now. */
  extent(parts, matrixFor = (p) => p.matrix) {
    return parts.reduce((box, p) => box.union(p.extent(matrixFor(p))), new Box3());
  }

  /** Points to fit to see everything that is shown. */
  everything() {
    const boxes = this.shownOverlays().flatMap((o) => this.overlayBox(o).corners);
    return [...this.visibleParts().flatMap((p) => p.corners()), ...boxes];
  }

  /** Points to fit for a close look at one place: enough to recognise the parts, without losing it among them. */
  closeUp(at, parts) {
    if (!at) return this.bounds(parts);
    const middle = new Vector3(...at);
    const sizes = parts.map((p) => p.shape.min.distanceTo(p.shape.max));
    const reach = Math.min(Math.max(0.35 * Math.min(...sizes, 300), 20), 110);
    return new Box3().setFromCenterAndSize(middle, new Vector3(2, 2, 2).multiplyScalar(reach));
  }

  resize(width, height, ratio) {
    this.width = width;
    this.height = height;
    this.aspect = width / height;
    this.renderer.setSize(width, height, false);
    this.setRatio(ratio);
    this.shared.pixels.value.set(width, height); // line widths are in page pixels
    const { direction, up, height: shown } = this.pointOfView();
    if (shown > 0) this.aim(direction, up, shown);
  }

  /** Drawn pixels per page pixel. Two gives the smoothest edges. */
  setRatio(ratio) {
    if (this.renderer.getPixelRatio() !== ratio) this.renderer.setPixelRatio(ratio);
    this.shared.ratio.value = ratio;
  }

  /** Page position of a world point, with `z` beyond 1 when it is behind the eye. */
  project(point) {
    const p = point.clone().project(this.camera);
    return { x: ((p.x + 1) / 2) * this.width, y: ((1 - p.y) / 2) * this.height, z: p.z };
  }

  /** Millimetres covered by one page pixel at the target. */
  get pixelSize() {
    return this.pointOfView().height / this.height;
  }

  /** How far a place is in front of the eye. */
  ahead(point) {
    return point.clone().sub(this.camera.position).dot(this.camera.getWorldDirection(new Vector3()));
  }

  /** Millimetres covered by one page pixel at any place. */
  pixelAt(point) {
    return this.perspective ? (this.pixelSize * this.ahead(point)) / this.ahead(this.target) : this.pixelSize;
  }

  draw() {
    this.refreshDepth();
    this.camera.updateMatrixWorld();
    this.shared.eye.value = this.camera.position;
    this.shared.gaze.value = this.camera.getWorldDirection(new Vector3());
    this.shared.fineness.value = Math.min(Math.max(2.2 / this.pixelSize, 0.35), 1);
    this.shared.flatness.value = this.style === "lines" ? 1 : 0;
    this.renderer.render(this.scene, this.camera);
  }

  // Picking -------------------------------------------------------------------------------------------

  rayAt(x, y) {
    const a = new Vector3((x / this.width) * 2 - 1, 1 - (y / this.height) * 2, -1).unproject(this.camera);
    const b = new Vector3((x / this.width) * 2 - 1, 1 - (y / this.height) * 2, 1).unproject(this.camera);
    return new Ray(a, b.sub(a).normalize());
  }

  /** The visible parts whose box a ray goes through, each with the ray as the part sees it. */
  partsAlong(ray) {
    const box = new Box3();
    return this.visibleParts().flatMap((part) => {
      const matrix = part.drawn();
      const local = ray.clone().applyMatrix4(matrix.clone().invert());
      return local.intersectsBox(box.set(part.shape.min, part.shape.max)) ? [{ part, matrix, local }] : [];
    });
  }

  /**
   * The first visible surface under a page position: {part, point, distance, triangle}, or null. `triangle` is -1 on a
   * section face.
   */
  pick(x, y) {
    const ray = this.rayAt(x, y);
    const plane = this.cutPlane();
    const toPlane = plane?.distanceToPoint(ray.origin) > 0 ? ray.distanceToPlane(plane) : null;
    const [a, b, c, hit] = [new Vector3(), new Vector3(), new Vector3(), new Vector3()];
    let best = null;
    for (const { part, matrix, local } of this.partsAlong(ray)) {
      const { index } = part.shape;
      let crossings = 0;
      for (let t = 0; t < index.length; t += 3) {
        part.shape.vertex(index[t], a);
        part.shape.vertex(index[t + 1], b);
        part.shape.vertex(index[t + 2], c);
        if (!local.intersectTriangle(a, b, c, false, hit)) continue;
        const distance = hit.distanceTo(local.origin); // parts are only turned and moved, so lengths agree
        const point = hit.clone().applyMatrix4(matrix);
        if (plane && plane.distanceToPoint(point) > 0) continue;
        crossings++;
        if (!best || distance < best.distance) best = { part, point, distance, triangle: t / 3 };
      }
      // Leaving a solid more often than entering it means the ray began inside: it hit the section face.
      if (toPlane !== null && crossings % 2) best = { part, point: ray.at(toPlane, new Vector3()), distance: toPlane, triangle: -1 };
    }
    return best;
  }
}

// Section faces -----------------------------------------------------------------------------------------

/** Where the plane crosses a part's surface: `segments` holds pairs of world points, and `bent` says which are on a curved face. */
function cutOutline(part, plane) {
  const matrix = part.drawn();
  const sides = part.corners(matrix).map((c) => plane.distanceToPoint(c));
  if (Math.min(...sides) > 0 || Math.max(...sides) < 0) return { segments: [], bent: [] };
  const local = plane.clone().applyMatrix4(matrix.clone().invert());
  const { position, index, curved } = part.shape;
  const height = (i) => local.normal.x * position[i * 3] + local.normal.y * position[i * 3 + 1] + local.normal.z * position[i * 3 + 2] + local.constant;
  const [segments, bent] = [[], []];
  for (let t = 0; t < index.length; t += 3) {
    const h = [height(index[t]), height(index[t + 1]), height(index[t + 2])];
    if (h[0] > 0 === h[1] > 0 && h[1] > 0 === h[2] > 0) continue;
    const ends = [];
    for (let k = 0; k < 3; k++) {
      const j = (k + 1) % 3;
      if (h[k] > 0 === h[j] > 0) continue;
      ends.push(part.shape.vertex(index[t + k]).lerp(part.shape.vertex(index[t + j]), h[k] / (h[k] - h[j])).applyMatrix4(matrix));
    }
    if (ends[0].distanceToSquared(ends[1]) > 1e-10) {
      segments.push(...ends);
      bent.push(Boolean(curved[index[t]]));
    }
  }
  return { segments, bent };
}

/** The places where an outline turns. A curve turns by 15 degrees at most from one triangle to the next. */
function outlineCorners({ segments, bent }) {
  const ends = Map.groupBy(segments.keys(), (i) => spot(segments[i]));
  return [...ends.values()].flatMap((at) => {
    const [a, b] = at.map((i) => segments[i ^ 1].clone().sub(segments[i]).normalize());
    if (!b || (at.length === 2 && a.dot(b) < -Math.cos((20 * Math.PI) / 180))) return [];
    return [{ point: segments[at[0]], rough: at.some((i) => bent[i >> 1]) }];
  });
}

/** Fill a closed outline with triangles. Returns their corners, or nothing when the part's surface has gaps. */
function fillOutline(segments, normal) {
  const u = new Vector3(normal.y, normal.z, normal.x); // the plane is always square to an axis
  const v = normal.clone().cross(u);
  const links = new Map(); // place -> the segments that end there
  const names = segments.map(spot);
  names.forEach((name, i) => links.set(name, [...(links.get(name) ?? []), i]));
  const used = new Set();
  const loops = [];
  for (let start = 0; start < segments.length; start += 2) {
    if (used.has(start)) continue;
    const loop = [];
    let i = start; // an end of a segment; its partner is i ^ 1
    while (i !== undefined && !used.has(i & ~1)) {
      used.add(i & ~1);
      loop.push(segments[i]);
      i = links.get(names[i ^ 1]).find((j) => !used.has(j & ~1));
    }
    if (loop.length < 3) continue;
    const flat = loop.map((p) => new Vector2(p.dot(u), p.dot(v)));
    loops.push({ loop, flat, area: Math.abs(ShapeUtils.area(flat)), holes: [], depth: 0 });
  }
  // Outlines alternate as they nest: the outside of the material, a hole in it, material inside the hole.
  loops.sort((a, b) => b.area - a.area);
  loops.forEach((inner, i) => {
    const around = loops.slice(0, i).filter((outer) => contains(outer.flat, inner.flat[0]));
    inner.depth = around.length;
    if (inner.depth % 2) around.at(-1).holes.push(inner);
  });
  return loops.filter((l) => l.depth % 2 === 0).flatMap(({ loop, flat, holes }) => {
    const all = [loop, ...holes.map((h) => h.loop)].flat();
    return ShapeUtils.triangulateShape(flat, holes.map((h) => h.flat)).flat().map((i) => all[i]);
  });
}

function contains(polygon, p) {
  let inside = false;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) {
    const [a, b] = [polygon[i], polygon[j]];
    if (a.y > p.y !== b.y > p.y && p.x < ((b.x - a.x) * (p.y - a.y)) / (b.y - a.y) + a.x) inside = !inside;
  }
  return inside;
}

// Geometry ----------------------------------------------------------------------------------------------

function instanced(geometry, material, count) {
  const mesh = new InstancedMesh(geometry, material, count);
  mesh.frustumCulled = false; // instances move, so the shared bounding sphere would be wrong
  geometry.setAttribute("tint", new InstancedBufferAttribute(new Float32Array(count * 4), 4));
  return mesh;
}

function faceGeometry(shape, count) {
  const g = new BufferGeometry();
  g.setAttribute("position", new BufferAttribute(shape.position, 3));
  g.setAttribute("normal", new BufferAttribute(shape.normal, 3));
  g.setIndex(new BufferAttribute(shape.index, 1));
  g.setAttribute("slant", new InstancedBufferAttribute(new Float32Array(count), 1));
  return g;
}

/**
 * Each segment becomes a thin rectangle that always faces the viewer. `bends` are extra segments inside curved
 * faces, with the normals on either side; the shader shows only those that form the outline.
 */
function lineGeometry(segments, bends = new Float32Array(0)) {
  const sharp = segments.length / 6;
  const count = sharp + bends.length / 12;
  const sideA = new Float32Array(count * 12);
  const sideB = new Float32Array(count * 12);
  const from = new Float32Array(count * 12);
  const to = new Float32Array(count * 12);
  const corner = new Float32Array(count * 8);
  const index = new Uint32Array(count * 6);
  for (let i = 0; i < count; i++) {
    const [source, start] = i < sharp ? [segments, i * 6] : [bends, (i - sharp) * 12];
    for (let k = 0; k < 4; k++) {
      from.set(source.subarray(start, start + 3), (i * 4 + k) * 3);
      to.set(source.subarray(start + 3, start + 6), (i * 4 + k) * 3);
      if (i >= sharp) {
        sideA.set(source.subarray(start + 6, start + 9), (i * 4 + k) * 3);
        sideB.set(source.subarray(start + 9, start + 12), (i * 4 + k) * 3);
      }
      corner.set([k >> 1, k & 1 ? 1 : -1], (i * 4 + k) * 2);
    }
    index.set([0, 1, 2, 2, 1, 3].map((k) => i * 4 + k), i * 6);
  }
  const g = new BufferGeometry();
  g.setAttribute("from", new BufferAttribute(from, 3));
  g.setAttribute("to", new BufferAttribute(to, 3));
  g.setAttribute("sideA", new BufferAttribute(sideA, 3));
  g.setAttribute("sideB", new BufferAttribute(sideB, 3));
  g.setAttribute("corner", new BufferAttribute(corner, 2));
  g.setIndex(new BufferAttribute(index, 1));
  return g;
}

function overlayCorners(size, middle, matrix) {
  return Array.from({ length: 8 }, (_, i) =>
    new Vector3((i & 1 ? 0.5 : -0.5) * size.x, (i & 2 ? 0.5 : -0.5) * size.y, (i & 4 ? 0.5 : -0.5) * size.z).add(middle).applyMatrix4(matrix));
}

export function boxCorners({ min, max }) {
  return Array.from({ length: 8 }, (_, i) => new Vector3(i & 1 ? max.x : min.x, i & 2 ? max.y : min.y, i & 4 ? max.z : min.z));
}

function boxLines(corners) {
  const pairs = [[0, 1], [2, 3], [4, 5], [6, 7], [0, 2], [1, 3], [4, 6], [5, 7], [0, 4], [1, 5], [2, 6], [3, 7]];
  return pairs.flatMap(([a, b]) => [...corners[a].toArray(), ...corners[b].toArray()]);
}

export function linear(hex) {
  return new Color(hex).toArray();
}
