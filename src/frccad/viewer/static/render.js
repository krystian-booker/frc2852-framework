// Pictures without a person: Python describes a sheet of one or more views, and this draws it to a PNG.

import { Vector3 } from "three";
import { Ink, markColor, massCaption } from "./annotate.js";
import { inches, jointValue, loadModel, outsideLimits } from "./model.js";
import { boxCorners, OVERLAP, SEVERITY, Stage, THEMES, VIEWS } from "./stage.js";

const stage = new Stage(document.getElementById("gl"));
let model = null;
let stored = []; // the overlays that came with the file

/** Read a GLB and report what is in it. */
async function load(url) {
  model = await loadModel(url);
  stage.setModel(model);
  stored = model.overlays;
  return { name: model.name, parts: model.parts.length, joints: model.joints, configurations: model.configurations };
}

/** Set the stage from a tile description. Every tile starts clean, so pictures never affect each other. */
function apply(tile) {
  stage.resetState();
  stage.setTheme(tile.dark ? "dark" : "light");
  stage.style = tile.style;
  stage.explode = tile.explode;
  stage.show.boxes = tile.show.includes("boxes");
  model.overlays = tile.overlays ?? stored;
  model.setPose(tile.pose);
  if (tile.isolate.length) stage.only = new Set(model.findAll(tile.isolate));
  stage.hidden = new Set(model.findAll(tile.hide));
  if (!stage.visibleParts().length) throw new Error("nothing is left to draw after isolate and hide");
  stage.spread(stage.visibleParts());
  tile.highlight.forEach((pattern, i) => model.find(pattern).forEach((p) => stage.marked.set(p, markColor(i))));
  if (tile.moving && !tile.highlight.length) model.movedBy(tile.moving).forEach((p) => stage.marked.set(p, null));
  stage.fadeOthers = stage.marked.size > 0 && tile.style === "shaded";
}

const focusParts = (tile) => (stage.marked.size ? [...stage.marked.keys()] : model.findAll(tile.focus.parts));

/** The points that the picture must hold. */
function framing(tile) {
  if (tile.focus) return boxCorners(stage.closeUp(tile.focus.at, focusParts(tile)));
  if (!tile.frame_poses.length) return stage.everything();
  // A travel sequence keeps one scale, so the camera must hold every pose at once.
  const all = tile.frame_poses.flatMap((pose) => {
    model.setPose(pose);
    return stage.everything();
  });
  model.setPose(tile.pose);
  return all;
}

function drawTile(context, tile, left, top, width, height) {
  apply(tile);
  const size = Math.min(Math.max(Math.min(width / 1100, height / 800), 0.8), 2.2);
  const view = typeof tile.view === "string" ? VIEWS[tile.view] : tile.view;
  if (!view) throw new Error(`no view "${tile.view}"; known: ${Object.keys(VIEWS).join(", ")}`);
  const from = new Vector3(...view.from).normalize();
  if (tile.cut) {
    const at = tile.cut.at ?? stage.bounds(stage.visibleParts()).getCenter(new Vector3())[tile.cut.axis];
    const facing = from[tile.cut.axis] >= 0; // remove the half nearest the eye
    stage.cut = { axis: tile.cut.axis, at, flip: tile.cut.flip === null ? !facing : tile.cut.flip };
  }

  const ink = new Ink(context, stage, size);
  const lines = titles(tile, view).flatMap((phrases, i) => ink.wrap(phrases, width - 28 * size, i ? 13 : 18, i ? 500 : 700));
  const head = (16 + 21 + (lines.length - 1) * 17) * size;
  const foot = 92 * size;
  stage.setPerspective(tile.perspective);
  stage.resize(width, height, 2); // twice the size, then shrunk: smooth edges on any graphics driver
  stage.update();
  stage.target.set(0, 0, 0);
  stage.aim(from, new Vector3(...view.up), 1000);
  const side = (24 * size) / width;
  stage.fit(framing(tile), { top: head / height + 0.02, bottom: foot / height, left: side, right: side });
  stage.draw();

  context.save();
  context.translate(left, top);
  context.beginPath();
  context.rect(0, 0, width, height);
  context.clip();
  context.imageSmoothingQuality = "high";
  context.drawImage(stage.renderer.domElement, 0, 0, width, height);
  ink.top = head;
  if (tile.show.includes("axes")) ink.origin(stage.sphere.radius * 0.5);
  if (tile.show.includes("interfaces")) ink.interfaces(stage.marked.size ? [...stage.marked.keys()] : stage.visibleParts());
  ink.overlayNames();
  if (tile.show.includes("mass")) ink.centerOfMass();
  if (tile.focus) ink.marker(stage.closeUp(tile.focus.at, focusParts(tile)).getCenter(new Vector3()), SEVERITY.error, tile.focus.label);
  ink.triad(54 * size, height - 48 * size);
  ink.scaleBar(width - 18 * size, height - 16 * size, width * 0.3);
  const legend = tile.highlight.slice(0, 4).map((name, i) => [markColor(i), name]);
  if (stage.cut && legend.length > 1) legend.push([OVERLAP, "both in the same place"]);
  ink.legend(legend, 112 * size, height - 16 * size);
  context.fillStyle = stage.theme.background;
  context.fillRect(0, 0, width, head);
  ink.text(lines[0], 14 * size, 19 * size, { size: 18, weight: 700, halo: false });
  lines.slice(1).forEach((words, i) => ink.text(words, 14 * size, (40 + 17 * i) * size, { size: 13, color: stage.theme.soft, halo: false }));
  context.restore();
}

/** The heading, as a title and a list of facts: which way this looks, then everything that makes the picture differ from the plain robot. */
function titles(tile, view) {
  const side = (typeof tile.view === "string" ? tile.view : tile.view.name).replaceAll("_", " ");
  const name = tile.title ?? side.toUpperCase();
  const pose = Object.entries(model.joints).map(([path, joint]) => {
    const q = model.pose[path];
    return `${path} ${jointValue(joint, q)}${outsideLimits(joint, q) ? " OUTSIDE LIMITS" : ""}`;
  });
  const how = [];
  if (stage.cut) {
    const { axis, at, flip } = stage.cut;
    how.push(`cut at ${axis.toUpperCase()} = ${inches(at)}${tile.explode ? " of the exploded view" : ""}, ${flip ? "-" : "+"}${axis.toUpperCase()} side removed`);
  }
  if (tile.explode) how.push(`exploded x${tile.explode}`);
  if (tile.style !== "shaded") how.push(tile.style);
  if (tile.perspective) how.push("perspective");
  const shown = stage.visibleParts();
  if (shown.length < model.parts.length) how.push(`${shown.length} of ${model.parts.length} parts shown`);
  const rough = shown.filter((p) => p.approximate).length;
  if (rough) how.push(`${rough} of ${shown.length} parts are simplified shapes`);
  if (tile.show.includes("mass") && model.massOf().missing) how.push(massCaption(model.massOf()));
  const poseName = tile.pose_name ? `pose "${tile.pose_name}": ` : "";
  if (pose.length) how.push(poseName + pose.slice(0, 5).join(", ") + (pose.length > 5 ? ", ..." : ""));
  const from = [tile.title && `${side} view`, view.note].filter(Boolean).join(": ");
  return [[name, model.name, tile.about].filter(Boolean), [from, ...how, tile.note].filter(Boolean)];
}

/** Draw tiles in a grid and return the PNG as base64. */
function draw({ width, height, columns, tiles }) {
  if (!model) throw new Error("load a model first");
  const rows = Math.ceil(tiles.length / columns);
  const canvas = document.createElement("canvas");
  Object.assign(canvas, { width: width * columns, height: height * rows });
  const context = canvas.getContext("2d");
  const theme = tiles[0].dark ? THEMES.dark : THEMES.light;
  context.fillStyle = theme.background;
  context.fillRect(0, 0, canvas.width, canvas.height);
  tiles.forEach((tile, i) => drawTile(context, tile, (i % columns) * width, Math.floor(i / columns) * height, width, height));
  context.fillStyle = theme.soft;
  for (let i = 1; i < columns; i++) context.fillRect(i * width - 0.5, 0, 1, canvas.height);
  for (let i = 1; i < rows; i++) context.fillRect(0, i * height - 0.5, canvas.width, 1);
  return canvas.toDataURL("image/png").split(",")[1];
}

window.frccad = { load, draw, stage };
