// The interactive viewer: connects the page's controls to the shared 3D stage.

import { Vector3 } from "three";
import { OrbitControls } from "./vendor/three/OrbitControls.js";
import { Ink, markColor, massCaption } from "./annotate.js";
import { describePick, isShown, isUnsure, measure, snap, worldPoint } from "./measure.js";
import { inches, jointValue, length, loadModel, mass, outsideLimits } from "./model.js";
import { boxCorners, SEVERITY, Stage, VIEWS } from "./stage.js";
import { Tree } from "./tree.js";

const $ = (id) => document.getElementById(id);
const INSET = { top: 0.05, right: 0.05, bottom: 0.1, left: 0.05 };
const UP = new Vector3(0, 0, 1);
const ORDER = ["error", "unresolved", "warning", "info"];

const stage = new Stage($("gl"));
const ink = new Ink($("ink").getContext("2d"), stage);
matchSize();
stage.aim(directionOf("iso"), UP, 1000);
stage.show.limits = false; // they are larger than the robot, so they are drawn only when somebody asks
const controls = new OrbitControls(stage.camera, $("gl"));
controls.target = stage.target;
controls.zoomToCursor = true;
controls.enableDamping = false;
controls.addEventListener("change", redraw);

const extra = { axes: false, mass: false, interfaces: false }; // drawn by the ink layer
const measuring = { on: false, picks: [], hover: null, note: "" };
let model = null;
let finding = null; // the one being looked at
let flight = 0;

const tree = new Tree($("tree"), $("treenote"), stage, {
  select,
  toggle: (parts) => {
    const visible = parts.some((p) => stage.isVisible(p));
    for (const p of parts) {
      if (visible) stage.hidden.add(p);
      else {
        stage.hidden.delete(p);
        stage.only?.add(p);
      }
    }
    refresh();
  },
  zoom: (parts) => fit(parts),
});

// Drawing -------------------------------------------------------------------------------------------------

let waiting = false;
let settled = 0;
/**
 * Draw once before the next screen refresh. Nothing is drawn while nothing changes. On an ordinary screen the
 * picture is drawn at normal sharpness while it moves, for speed, and at double sharpness once it stops.
 */
function redraw() {
  if (waiting) return;
  waiting = true;
  requestAnimationFrame(() => {
    waiting = false;
    draw(devicePixelRatio);
    clearTimeout(settled);
    if (devicePixelRatio < 2) settled = setTimeout(() => draw(2), 150);
  });
}

function draw(sharpness = 2) {
  if (!model) return;
  stage.setRatio(Math.max(sharpness, devicePixelRatio));
  stage.draw();
  const canvas = $("ink");
  const ratio = devicePixelRatio;
  ink.c.setTransform(ratio, 0, 0, ratio, 0, 0);
  ink.c.clearRect(0, 0, canvas.width, canvas.height);
  if (extra.axes) ink.origin(stage.sphere.radius * 0.5);
  if (extra.interfaces) {
    const chosen = [...stage.selected].filter((p) => stage.isVisible(p));
    const parts = chosen.length ? chosen : stage.visibleParts();
    ink.interfaces(parts, { names: parts.length <= 12 });
  }
  ink.overlayNames();
  if (extra.mass) ink.centerOfMass();
  if (finding && !stage.explode && isPosed(finding.pose)) ink.marker(stage.closeUp(finding.at, finding.found).getCenter(new Vector3()), SEVERITY[finding.severity], finding.severity);
  if (measuring.picks.length === 2) ink.measurement(measure(...measuring.picks));
  else if (measuring.picks.length) ink.measurement({ ends: measuring.picks.map(worldPoint) });
  if (measuring.on && measuring.hover) {
    const at = stage.project(worldPoint(measuring.hover));
    ink.dot(at, measuring.hover.kind === "surface" ? 3 : 7, null, stage.theme.select);
  }
  ink.triad(54, stage.height - 48);
  ink.scaleBar(stage.width - 16, stage.height - 14, stage.width * 0.3);
}

/** Push changed state to the graphics card and the panels. */
function refresh() {
  stage.update();
  tree.draw();
  showDetails();
  measuring.hover = null;
  if (measuring.picks.some((p) => !isShown(stage, p))) dropPicks("something that it went to is no longer in the picture");
  showMeasurement();
  showCut();
  const any = stage.selected.size > 0;
  for (const id of ["hide", "isolate", "ghost"]) $(id).disabled = !any;
  $("showall").disabled = !stage.hidden.size && !stage.only && !stage.ghosted.size;
  const m = model.massOf();
  const total = m.missing === m.counted ? "unknown" : `${m.missing ? "at least " : ""}${mass(m.mass)}`;
  $("mass").textContent = m.counted ? `Mass ${total}  ·  ${massCaption(m)}` : "";
  $("mass").className = m.missing ? "bad" : "";
  redraw();
}

function matchSize() {
  const width = Math.max($("stage").clientWidth, 1);
  const height = Math.max($("stage").clientHeight, 1);
  stage.resize(width, height, devicePixelRatio);
  $("ink").width = width * devicePixelRatio;
  $("ink").height = height * devicePixelRatio;
}

new ResizeObserver(() => {
  matchSize();
  draw(); // at once: resizing clears the canvas
}).observe($("stage"));

// Camera --------------------------------------------------------------------------------------------------

function directionOf(view) {
  const d = new Vector3(...VIEWS[view].from).normalize();
  // Turning with the mouse needs one fixed "up", so straight down and straight up lean by a hair.
  return Math.abs(d.z) === 1 ? new Vector3(0, -1e-5, d.z) : d;
}

/** Glide to a new direction (or the same one) so that the given parts or points fill the view. */
function fit(what = null, direction = null) {
  const start = stage.pointOfView();
  const parts = what ?? (stage.selected.size ? [...stage.selected].filter((p) => stage.isVisible(p)) : []);
  const points = what?.isBox3 ? boxCorners(what) : parts.length ? parts.flatMap((p) => p.corners()) : stage.everything();
  stage.aim(direction ?? start.direction, UP, start.height);
  stage.fit(points, INSET);
  const end = stage.pointOfView();
  glide(start, end);
}

function glide(start, end) {
  const calm = matchMedia("(prefers-reduced-motion: reduce)").matches || document.hidden;
  const from = performance.now();
  const id = ++flight;
  const step = (now) => {
    if (id !== flight) return;
    const t = calm ? 1 : Math.min((now - from) / 280, 1);
    const k = t * t * (3 - 2 * t);
    stage.target.lerpVectors(start.target, end.target, k);
    const direction = start.direction.clone().lerp(end.direction, k);
    if (direction.length() < 0.05 || t === 1) direction.copy(end.direction);
    stage.aim(direction, UP, start.height * (end.height / start.height) ** k);
    redraw();
    if (t < 1) requestAnimationFrame(step);
  };
  step(from);
}

function setPerspective(on) {
  stage.setPerspective(on);
  controls.object = stage.camera;
  $("perspective").setAttribute("aria-pressed", on);
  redraw();
}

// Selection and visibility --------------------------------------------------------------------------------

function select(parts, add = false) {
  const already = parts.every((p) => stage.selected.has(p));
  if (!add) stage.selected.clear();
  for (const p of parts) {
    if (add && already) stage.selected.delete(p);
    else stage.selected.add(p);
  }
  refresh();
}

function isolate() {
  if (!stage.selected.size) return;
  stage.only = new Set(stage.selected);
  for (const p of stage.only) stage.hidden.delete(p);
  refresh();
  fit();
}

function hideSelected() {
  for (const p of stage.selected) stage.hidden.add(p);
  stage.selected.clear();
  refresh();
}

function toggleGhost() {
  const all = [...stage.selected].every((p) => stage.ghosted.has(p));
  for (const p of stage.selected) all ? stage.ghosted.delete(p) : stage.ghosted.add(p);
  refresh();
}

function showAll() {
  stage.hidden.clear();
  stage.ghosted.clear();
  stage.only = null;
  refresh();
}

// Panels --------------------------------------------------------------------------------------------------

function el(tag, attributes = {}, ...children) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attributes)) {
    if (k.startsWith("on")) e.addEventListener(k.slice(2), v);
    else if (v !== null && v !== undefined && v !== false) e.setAttribute(k, v === true ? "" : v);
  }
  e.append(...children.filter((c) => c !== null && c !== undefined));
  return e;
}

const words = (text) => text.replaceAll("_", " ");

function list(pairs) {
  return el("dl", {}, ...pairs.filter(([, v]) => v !== null && v !== undefined && v !== "").flatMap(([k, v]) => [el("dt", {}, k), el("dd", {}, v)]));
}

/** Lengths in inches. One that is not `exact` comes from triangles, which are up to 0.1 mm inside a curved surface. */
function sizeOf(lengths) {
  const rough = lengths.every(({ exact }) => !exact);
  const words = lengths.map(({ mm, exact }) => (exact || rough ? "" : "about ") + (mm / 25.4).toFixed(exact ? 3 : 2));
  return `${rough ? "about " : ""}${words.join(" × ")} in`;
}

const REPRESENTATION = {
  exact: "Exact",
  vendor_cad: "Manufacturer CAD",
  simplified: "Simplified shape",
  envelope: "Bounding box only",
  incomplete: "Incomplete: a size is estimated or unknown",
};

function showDetails() {
  const parts = [...stage.selected];
  if (!parts.length) {
    $("details").replaceChildren(el("p", { class: "quiet" }, "Click a part here or in the tree. Shift-click adds more."));
    return;
  }
  const m = model.massOf(parts);
  if (parts.length > 1) {
    const size = stage.extent(parts).getSize(new Vector3()).toArray().map((mm) => ({ mm, exact: false }));
    $("details").replaceChildren(
      el("p", { class: "part-name" }, `${parts.length} parts`),
      list([
        ["Mass", m.missing === m.counted ? "unknown" : m.missing ? `at least ${mass(m.mass)}; ${m.missing} without a mass` : mass(m.mass)],
        ["Overall size", sizeOf(size)],
        ["Simplified", parts.filter((p) => p.approximate).length || null],
      ]),
    );
    return;
  }
  const { data, shape } = parts[0];
  const firm = ["manufacturer_verified", "measured_from_cad", "calculated"].includes(data.mass_status);
  const badge = (text, good) => el("span", { class: `badge ${good ? "good" : "warn"}` }, text);
  const massText = data.origin === "reference" ? "not counted (reference item)"
    : data.mass_kg === null ? badge("unknown", false)
    : el("span", {}, `${mass(data.mass_kg)} `, badge(words(data.mass_status), firm));
  $("details").replaceChildren(
    el("p", { class: "part-name" }, data.name),
    list([
      ["Part ID", data.part_id],
      ["Catalog ID", data.catalog_id],
      ["Path", data.path],
      ["Kind", `${words(data.origin)} (${data.type})`],
      ["Material", data.material],
      ["Mass", massText],
      ["Geometry", badge(REPRESENTATION[data.representation] ?? data.representation, !parts[0].approximate)],
      ["Size", sizeOf(shape.size)],
      ["Moves with", data.moves_with.join(", ")],
      ["Interfaces", data.interfaces.map((i) => i.name).join(", ")],
      ["Tags", data.tags.join(", ")],
    ]),
  );
}

/** Whether every joint is at the value given here. */
const isPosed = (pose) => Object.keys(pose).every((k) => Math.abs(pose[k] - model.pose[k]) < 1e-6);

function showJoints() {
  const joints = Object.entries(model.joints);
  $("motion").hidden = !joints.length;
  const names = ["home", ...Object.keys(model.configurations).filter((n) => n !== "home")];
  $("configurations").replaceChildren(...names.map((name) => {
    return el("button", { "aria-pressed": String(isPosed(model.resolvePose(name))), onclick: () => setPose(name) }, words(name));
  }));
  $("joints").replaceChildren(...joints.map(([path, joint]) => {
    const step = joint.kind === "revolute" ? 0.5 : 0.25;
    const input = el("input", {
      // A slider moves in whole steps from its start, so it goes one step past a limit that lies between two.
      type: "range", min: joint.lower, max: joint.lower + Math.ceil((joint.upper - joint.lower) / step - 1e-6) * step, step, disabled: Boolean(joint.follows), "aria-label": path,
      oninput: () => setPose({ ...model.freeOnly(model.pose), [path]: Math.min(Number(input.value), joint.upper) }),
    });
    const follows = joint.follows ? ` · follows ${joint.follows} × ${joint.ratio}` : "";
    return el("label", { class: "slider", "data-joint": path },
      el("span", { class: "path" }, path), el("output"), input,
      el("span", { class: "limits" }, `${jointValue(joint, joint.lower)} to ${jointValue(joint, joint.upper)}${follows}`));
  }));
  updateJoints();
}

function updateJoints() {
  for (const row of $("joints").children) {
    const path = row.dataset.joint;
    const joint = model.joints[path];
    const q = model.pose[path];
    row.querySelector("input").value = q;
    const output = row.querySelector("output");
    output.textContent = jointValue(joint, q) + (outsideLimits(joint, q) ? " beyond limit" : "");
    output.className = outsideLimits(joint, q) ? "beyond" : "";
  }
}

function setPose(values) {
  model.setPose(values);
  updateJoints();
  const chips = [...$("configurations").children];
  ["home", ...Object.keys(model.configurations).filter((n) => n !== "home")].forEach((name, i) => {
    chips[i].setAttribute("aria-pressed", String(isPosed(model.resolvePose(name))));
  });
  refresh();
}

function setCut(axis, at, flip) {
  if (!axis) stage.cut = null;
  else {
    const facing = stage.pointOfView().direction[axis] >= 0;
    const turned = stage.cut?.axis !== axis;
    stage.cut = {
      axis,
      at: at ?? (turned ? stage.bounds(stage.visibleParts()).getCenter(new Vector3())[axis] : stage.cut.at),
      flip: flip ?? (turned ? !facing : stage.cut.flip), // start by removing the near half
    };
  }
  for (const b of $("cutaxis").querySelectorAll("[data-axis]")) b.setAttribute("aria-pressed", String(b.dataset.axis === (axis ?? "")));
  $("flip").disabled = $("cutat").disabled = !axis;
  refresh();
}

/** Keep the slider as long as the visible parts, which grow and shrink as joints move. */
function showCut() {
  const { cut } = stage;
  $("cutvalue").textContent = cut ? `${cut.axis.toUpperCase()} = ${length(cut.at)}${stage.explode ? " exploded" : ""}` : "off";
  if (!cut) return;
  const { min, max } = stage.bounds(stage.visibleParts());
  const [low, high] = [Math.floor(min[cut.axis]), Math.ceil(max[cut.axis])];
  Object.assign($("cutat"), { min: Math.min(low, cut.at), max: Math.max(high, cut.at), value: cut.at });
}

function setExplode(amount) {
  stage.explode = amount;
  $("explode").value = amount;
  $("explodevalue").textContent = amount ? `× ${(1 + amount).toFixed(2)}` : "off";
  refresh();
}

/** Which checks are behind the findings, because no finding means nothing when no check looked. */
function coverage({ checks }) {
  if (!checks) return el("p", { class: "note" }, "The file does not say which checks ran.");
  const ran = Object.keys(checks.ran);
  const total = ran.length + checks.not_run.length;
  if (checks.not_run.length) {
    const names = ran.slice(0, 6).join(", ") + (ran.length > 6 ? ` and ${ran.length - 6} more` : "");
    return el("p", { class: "note" }, `Only ${ran.length} of ${total} checks ran: ${names}. Nothing else was checked.`);
  }
  const looked = ran.filter((id) => checks.ran[id]).length;
  return el("p", { class: "quiet" }, `All ${total} checks ran. ${looked} of them had something to look at.`);
}

/** What nobody may make has to be plain at the top of the page, because it can look like the good one. */
const FORBIDDEN = "DO NOT MAKE";

function showNotes() {
  const { design, notes } = model;
  const forbidden = notes.filter((n) => n.startsWith(FORBIDDEN));
  const rest = notes.filter((n) => !n.startsWith(FORBIDDEN));
  $("design").textContent = [design, forbidden.length && FORBIDDEN].filter(Boolean).join(" · ");
  $("design").title = $("design").textContent;
  $("design").hidden = !$("design").textContent;
  $("design").className = forbidden.length ? "forbidden" : "";
  $("notes").hidden = !notes.length;
  $("forbidden").textContent = forbidden.join("\n");
  const details = $("said").parentElement;
  details.hidden = !rest.length;
  details.firstChild.textContent = `What the design says to its builder: ${rest.length} note${rest.length > 1 ? "s" : ""}`;
  $("said").replaceChildren(...rest.map((n) => el("p", {}, n)));
}

function showFindings() {
  const all = model.findings;
  if (!all) {
    $("findings").replaceChildren(el("p", { class: "note" }, "Not checked. No checks were run on this version."));
    return;
  }
  const sorted = [...all].sort((a, b) => ORDER.indexOf(a.severity) - ORDER.indexOf(b.severity));
  const counts = ORDER.map((s) => [s, all.filter((f) => f.severity === s).length]).filter(([, n]) => n);
  $("findings").replaceChildren(
    el("p", {}, counts.map(([s, n]) => `${n} ${s}${n > 1 && ["error", "warning"].includes(s) ? "s" : ""}`).join(", ") || "No problem was found. That does not show that the design works."),
    coverage(model),
    ...sorted.map((f) => el("button", { class: "finding", "data-severity": f.severity, "aria-pressed": "false", onclick: (e) => look(f, e.currentTarget) },
      el("b", {}, f.severity), ` ${f.message}`,
      f.fix ? el("small", {}, `Fix: ${f.fix}`) : null,
      f.parts?.length ? el("small", {}, f.parts.join(", ")) : null)),
  );
}

/** Go to a finding: its pose, its parts in colour, and the camera on the place. */
function look(f, button) {
  const again = finding?.source === f;
  leaveFinding();
  if (again) return refresh();
  const found = (f.parts ?? []).map((path) => model.byPath.get(path)).filter(Boolean);
  if (stage.explode) setExplode(0); // the place of a finding is on the assembled robot
  setPose(f.pose ? model.freeOnly(f.pose) : "home"); // one without a pose is about the robot at home
  found.forEach((p, i) => {
    stage.marked.set(p, markColor(i));
    stage.hidden.delete(p);
    stage.only?.add(p);
  });
  stage.fadeOthers = found.length > 0;
  stage.selected.clear();
  button.setAttribute("aria-pressed", "true");
  if (f.at || found.length) {
    finding = { ...f, found, source: f, pose: model.pose }; // its place means nothing in another pose
    refresh();
    fit(stage.closeUp(f.at, found));
  } else refresh();
}

function leaveFinding() {
  finding = null;
  stage.marked.clear();
  stage.fadeOthers = false;
  for (const b of $("findings").querySelectorAll(".finding")) b.setAttribute("aria-pressed", "false");
}

// Measuring -----------------------------------------------------------------------------------------------

function setMeasuring(on) {
  Object.assign(measuring, { on, picks: [], hover: null, note: "" });
  $("measure").setAttribute("aria-pressed", String(on));
  $("stage").classList.toggle("measuring", on);
  showMeasurement();
  redraw();
}

/** Forget the picks. A length that is no longer true must not stay on the page. */
function dropPicks(why) {
  measuring.note = `The measurement was cleared: ${why}.`;
  measuring.picks = [];
}

function showMeasurement() {
  $("measurement").hidden = !measuring.on;
  if (!measuring.on) return;
  const { picks } = measuring;
  const lines = picks.map((p, i) => el("p", { class: "quiet" }, `${i + 1}. ${describePick(p)}`));
  if (picks.length < 2) {
    if (measuring.note) lines.push(el("p", { class: "note" }, measuring.note));
    lines.push(el("p", {}, picks.length ? "Click the second point." : "Click the first point. Corners and hole centres snap."));
  } else {
    const m = measure(...picks);
    const say = (mm) => (m.rough ? "about " : "") + length(mm);
    lines.unshift(
      el("p", { class: "big", id: "distance" }, say(m.distance)),
      m.slanted === false ? "" : el("p", { class: "note" }, m.slanted ? "The two places are in different faces, so this is the slanted distance." : "The page does not know whether the two places are in one face. If they are not, this is the slanted distance."),
      list([
        ["Between faces", m.faces === null ? null : say(m.faces)],
        ["Along the faces", m.slanted && m.along !== null ? say(m.along) : null],
        ["Along X", say(m.delta.x)],
        ["Along Y", say(m.delta.y)],
        ["Along Z", say(m.delta.z)],
      ]),
      stage.explode ? el("p", { class: "note" }, "The parts are drawn pulled apart. These are the distances when assembled.") : "",
    );
  }
  $("measured").replaceChildren(...lines);
}

// Pointer and keys ----------------------------------------------------------------------------------------

let pressed = null;
const position = (e) => {
  const box = $("gl").getBoundingClientRect();
  return [e.clientX - box.left, e.clientY - box.top];
};

$("gl").addEventListener("pointerdown", (e) => {
  flight++; // taking hold of the model stops any glide
  pressed = e.button === 0 ? [e.clientX, e.clientY] : null;
});

$("gl").addEventListener("pointerup", (e) => {
  if (!pressed || Math.hypot(e.clientX - pressed[0], e.clientY - pressed[1]) > 4) return;
  pressed = null;
  if (measuring.on) {
    const at = position(e);
    const pick = snap(stage, ...at);
    measuring.picks = [...(measuring.picks.length === 2 ? [] : measuring.picks), ...(pick ? [pick] : [])];
    measuring.note = pick ? "" : isUnsure(stage, ...at)
      ? "The page cannot tell which hole you mean: part of the edge of the smaller one is hidden. Turn the view until you see the whole edge, or hide what is in front."
      : "There is nothing to measure at that place. Click on a part.";
    showMeasurement();
    redraw();
    return;
  }
  const hit = stage.pick(...position(e));
  if (hit) {
    select([hit.part], e.shiftKey || e.metaKey || e.ctrlKey);
    tree.reveal(hit.part);
  } else {
    leaveFinding();
    select([]);
  }
});

$("gl").addEventListener("dblclick", (e) => {
  const hit = !measuring.on && stage.pick(...position(e));
  if (hit) fit([hit.part]);
});

let moved = null;
$("gl").addEventListener("pointermove", (e) => {
  if (e.buttons || !model) return;
  if (!moved) requestAnimationFrame(() => { // at most one look-up per screen refresh
    const at = moved;
    moved = null;
    if (measuring.on) {
      measuring.hover = snap(stage, ...at);
      $("hover").textContent = measuring.hover ? describePick(measuring.hover) : "";
      redraw();
    } else {
      const part = stage.pick(...at)?.part;
      $("hover").textContent = part ? `${part.path}  ·  ${part.data.name}` : "";
    }
  });
  moved = position(e);
});

const KEYS = {
  f: () => fit(),
  p: () => setPerspective(!stage.perspective),
  m: () => setMeasuring(!measuring.on),
  h: hideSelected,
  i: isolate,
  t: toggleGhost,
  a: showAll,
  Escape: () => {
    if (measuring.on) return setMeasuring(false);
    leaveFinding();
    select([]);
  },
};
Object.keys(VIEWS).forEach((view, i) => {
  KEYS[String(i + 1)] = () => fit(null, directionOf(view));
  $("views").append(el("button", { "data-view": view, title: `${words(view)} view: ${VIEWS[view].note} (${i + 1})`, onclick: KEYS[String(i + 1)] }, words(view).replace(/^./, (c) => c.toUpperCase())));
});

document.addEventListener("keydown", (e) => {
  const typing = e.target.matches("input:not([type=range]):not([type=checkbox]), select");
  if (!model || typing || e.metaKey || e.ctrlKey || e.altKey) return;
  const action = KEYS[e.key.length === 1 ? e.key.toLowerCase() : e.key];
  if (action) {
    action();
    e.preventDefault();
  }
});

// Controls ------------------------------------------------------------------------------------------------

$("fit").onclick = KEYS.f;
$("perspective").onclick = KEYS.p;
$("measure").onclick = KEYS.m;
$("hide").onclick = hideSelected;
$("isolate").onclick = isolate;
$("ghost").onclick = toggleGhost;
$("showall").onclick = showAll;
$("search").oninput = (e) => tree.search(e.target.value);
$("style").onchange = (e) => {
  stage.style = e.target.value;
  refresh();
};
$("explode").oninput = (e) => setExplode(Number(e.target.value));
$("cutaxis").onclick = (e) => {
  if (e.target.dataset.axis !== undefined) setCut(e.target.dataset.axis || null);
};
$("flip").onclick = () => setCut(stage.cut.axis, stage.cut.at, !stage.cut.flip);
$("cutat").oninput = (e) => setCut(stage.cut.axis, Number(e.target.value), stage.cut.flip);
for (const box of $("show").querySelectorAll("[data-show]")) {
  box.onchange = () => {
    const { show } = box.dataset;
    (show in extra ? extra : stage.show)[show] = box.checked;
    refresh();
  };
}
document.addEventListener("pointerdown", (e) => {
  if (!$("show").contains(e.target)) $("show").open = false;
});

function setTheme(name) {
  document.documentElement.dataset.theme = name;
  $("theme").textContent = name === "dark" ? "Light" : "Dark";
  stage.setTheme(name);
  if (model) refresh();
}
const prefersDark = matchMedia("(prefers-color-scheme: dark)");
setTheme(localStorage.getItem("frccad-theme") ?? (prefersDark.matches ? "dark" : "light"));
prefersDark.addEventListener("change", (e) => {
  if (!localStorage.getItem("frccad-theme")) setTheme(e.matches ? "dark" : "light");
});
$("theme").onclick = () => {
  const name = document.documentElement.dataset.theme === "dark" ? "light" : "dark";
  localStorage.setItem("frccad-theme", name);
  setTheme(name);
};

// Loading and live reload ---------------------------------------------------------------------------------

/** Show a new version of the model and keep everything the person had set up, matched by part path. */
async function load() {
  const fresh = await loadModel("/model.glb");
  const keep = (parts) => new Set([...parts].map((p) => fresh.byPath.get(p.path)).filter(Boolean));
  const pose = fresh.freeOnly(model ? model.pose : fresh.start);
  const first = !model;
  leaveFinding();
  stage.hidden = keep(stage.hidden);
  stage.selected = keep(stage.selected);
  stage.ghosted = keep(stage.ghosted);
  if (stage.only) stage.only = keep(stage.only);
  if (!stage.only?.size) stage.only = null;
  const other = measuring.picks.find((p) => fresh.byPath.get(p.part.path)?.shape.key !== p.part.shape.key);
  if (other) dropPicks(`${other.part.path} has changed`);
  measuring.picks = measuring.picks.map((p) => ({ ...p, part: fresh.byPath.get(p.part.path) }));
  model = fresh;
  stage.setModel(model);
  model.setPose(pose);
  const settings = model.settings && Object.entries(model.settings).map(([k, v]) => `${k}=${v}`).join(", ");
  $("name").textContent = $("name").title = model.name;
  $("settings").textContent = settings || "normal values";
  $("settings").title = `Changed with --set: ${settings || "nothing"}`;
  $("settings").hidden = settings === null;
  document.title = [model.name, model.design, settings].filter(Boolean).join(", ");
  const limits = model.overlays.some((o) => o.kind !== "keep_out");
  $("limits").disabled = !limits;
  $("limits").nextSibling.textContent = limits ? " Size limits" : " Size limits: none in this model";
  tree.setModel(model);
  showJoints();
  showNotes();
  showFindings();
  refresh();
  if (first) {
    for (const e of document.querySelectorAll("[inert]")) e.inert = false; // now there is something to act on
    stage.fit(stage.everything(), INSET);
    redraw();
  }
}

// What the server says about the model: its `version`, when it was `built`, and the `phase`, which is "building",
// "failed" or "ready". `shown` is the version on the page. When that is not the newest, the page says so.
let state = { phase: "waiting", version: "", message: "" };
let asked = "";
let shown = "";
let loading = Promise.resolve();

function showState() {
  const { phase, version, message, built } = state;
  const current = phase === "ready" && shown === version;
  const [mark, text] = phase === "building" ? [phase, "Building…"]
    : phase === "failed" ? [phase, "Build failed"]
    : phase === "stopped" ? [phase, "Viewer stopped"]
    : !version ? ["", "Waiting for the model"]
    : current ? [phase, `Built ${new Date(built * 1000).toLocaleTimeString()}`]
    : ["", "Loading…"];
  Object.assign($("live"), { textContent: text, className: `live ${mark}` });
  const old = shown && phase !== "stopped" ? "\nWhat you see is the version before." : "";
  $("message").textContent = `${message}${old}`;
  $("message").className = phase;
  $("message").hidden = !message;
  $("findingshead").textContent = !shown || current || phase === "stopped" ? "Findings" : "Findings of the version before";
}

const events = new EventSource("/events");
events.addEventListener("state", (e) => {
  const told = JSON.parse(e.data);
  if (state.viewer && state.viewer !== told.viewer) return location.reload(); // left open from another viewer
  state = told;
  const { version } = state;
  if (version && version !== asked) {
    asked = version;
    loading = loading.then(load).then(() => { shown = version; }).catch((problem) => {
      state = { ...state, phase: "failed", message: `The new model could not be shown. ${problem.message}` };
      asked = shown; // so that it is tried again
    }).then(showState);
  }
  showState();
});
events.onerror = () => {
  state = { ...state, phase: "stopped", message: "The viewer was stopped, so this page no longer follows your changes." };
  showState();
};

// For scripts and tests: the same objects the page uses.
window.viewer = { stage, measuring, get model() { return model; }, get version() { return shown; }, get loading() { return loading; }, draw };
