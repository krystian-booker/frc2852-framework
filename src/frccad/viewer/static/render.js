// Pictures without a person: Python describes a sheet of one or more views, and this draws it to a PNG.

import { Box3, Vector3 } from "three";
import { Ink, markColor, massCaption } from "./annotate.js";
import { inches, jointValue, loadModel, outsideLimits } from "./model.js";
import { boxCorners, MARKS, OVERLAP, SEVERITY, Stage, THEMES, VIEWS } from "./stage.js";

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
  if (tile.cut) {
    const { axis } = tile.cut;
    const at = tile.cut.at ?? stage.bounds(stage.visibleParts()).getCenter(new Vector3())[axis];
    const facing = new Vector3(...viewOf(tile).from)[axis] >= 0; // remove the half nearest the eye
    stage.cut = { axis, at, flip: tile.cut.flip === null ? !facing : tile.cut.flip };
  }
}

/** A cut beside everything would give an empty picture, or the whole robot under a heading that says that it is cut. */
function checkCut(tile) {
  if (!stage.cut || tile.focus) return;
  const { axis, at } = stage.cut;
  const box = new Box3();
  for (const pose of tile.frame_poses.length ? tile.frame_poses : [tile.pose]) {
    model.setPose(pose);
    stage.spread(stage.visibleParts());
    box.union(stage.extent(stage.visibleParts(), (p) => p.drawn()));
  }
  const [low, high] = [box.min[axis], box.max[axis]];
  if (at < low || at > high) {
    throw new Error(`a cut at ${axis} = ${at} mm misses everything that is shown, which goes from ${low.toFixed(1)} to ${high.toFixed(1)} mm there`);
  }
}

/** Those of these parts that are in the picture when only `isolate` is shown and `hide` is not. */
function shown(parts, isolate, hide) {
  const left = new Set(isolate.length ? model.findAll(isolate) : model.parts);
  for (const p of model.findAll(hide)) left.delete(p);
  return parts.filter((path) => model.find(path).some((p) => left.has(p)));
}

function viewOf(tile) {
  const view = typeof tile.view === "string" ? VIEWS[tile.view] : tile.view;
  if (!view) throw new Error(`no view "${tile.view}"; known: ${Object.keys(VIEWS).join(", ")}`);
  return view;
}

const focusParts = (tile) => (stage.marked.size ? [...stage.marked.keys()] : model.findAll(tile.focus.parts));

/** The points that the picture must hold, and whether they are only a part of the robot. */
function framing(tile) {
  if (tile.focus) return { points: boxCorners(stage.closeUp(tile.focus.at, focusParts(tile))), near: true };
  if (!tile.frame_poses.length) return { points: stage.everything(), near: false };
  // A travel sequence keeps one scale, so the camera must hold every pose at once. When what moves is small, such
  // as one wheel of a robot, it holds that and what stands around it.
  const moving = tile.moving ? model.movedBy(tile.moving).filter((p) => stage.isVisible(p)) : [];
  const around = new Box3();
  const points = tile.frame_poses.flatMap((pose) => {
    model.setPose(pose);
    stage.spread(stage.visibleParts());  // an exploded view moves the parts by where they are in this pose
    if (moving.length) around.union(stage.bounds(moving));
    return stage.everything();
  });
  model.setPose(tile.pose);
  const reach = (box) => box.getSize(new Vector3()).length();
  if (moving.length) around.expandByScalar(0.3 * reach(around));
  const near = moving.length > 0 && reach(around) < 0.4 * reach(new Box3().setFromPoints(points));
  return { points: near ? boxCorners(around) : points, near };
}

/** Draw the model as the tile asks, leaving these fractions of the picture free at the top and the bottom. */
function drawModel(tile, points, width, height, ratio, top, bottom, side) {
  const view = viewOf(tile);
  stage.target.set(0, 0, 0);
  stage.aim(new Vector3(...view.from), new Vector3(...view.up), 1000);
  stage.setPerspective(tile.perspective);
  stage.resize(width, height, ratio);
  stage.update();
  stage.fit(points, { top, bottom, left: side, right: side });
  stage.draw();
}

const sizeOf = (width, height) => Math.min(Math.max(Math.min(width / 1100, height / 800), 0.8), 2.2); // of the text

/** What has to be known before a tile is drawn: the points it holds, and the lines of its heading. */
function plan(context, tile, width, height) {
  apply(tile);
  checkCut(tile);
  apply(tile);
  const size = sizeOf(width, height);
  const { points, near } = framing(tile);
  const lines = titles(tile, viewOf(tile), near)
    .flatMap((phrases, i) => new Ink(context, stage, size).wrap(phrases, width - 28 * size, i ? 13 : 18, i ? 500 : 700));
  return { points, lines };
}

/** `rows` is the room for the heading, in lines. A sheet that shows movement gives each tile the same. */
function drawTile(context, tile, { points, lines }, rows, left, top, width, height) {
  apply(tile);
  const size = sizeOf(width, height);
  const ink = new Ink(context, stage, size);
  const head = (16 + 21 + (rows - 1) * 17) * size;
  const foot = 92 * size;
  // Twice the size, then shrunk: smooth edges on any graphics driver.
  drawModel(tile, points, width, height, 2, head / height + 0.02, foot / height, (24 * size) / width);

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
  const isHere = (name) => model.find(name).some((p) => stage.isVisible(p));
  const legend = tile.highlight.slice(0, 4).map((name, i) => [markColor(i), isHere(name) ? name : `${name} (not shown)`]);
  if (tile.highlight.length > 4) legend.push([null, `and ${tile.highlight.length - 4} more${tile.highlight.length > MARKS.length ? ". Some share a colour" : ""}`]);
  if (stage.cut && legend.length > 1) legend.push([OVERLAP, "both in the same place"]);
  ink.legend(legend, 112 * size, height - 16 * size);
  context.fillStyle = stage.theme.background;
  context.fillRect(0, 0, width, head);
  ink.text(lines[0], 14 * size, 19 * size, { size: 18, weight: 700, halo: false });
  lines.slice(1).forEach((words, i) => ink.text(words, 14 * size, (40 + 17 * i) * size, { size: 13, color: stage.theme.soft, halo: false }));
  context.restore();
}

/** The heading, as a title and a list of facts: which way this looks, then everything that makes the picture differ from the plain robot. */
function titles(tile, view, near) {
  const side = (typeof tile.view === "string" ? tile.view : tile.view.name).replaceAll("_", " ");
  const name = tile.title ?? side.toUpperCase();
  const how = near && !tile.focus ? ["close to what moves"] : [];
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
  const joints = Object.keys(model.joints).filter((path) => !tile.moving || model.leader(path) !== model.leader(tile.moving));
  if (joints.length) how.push((tile.pose_name ? `pose "${tile.pose_name}": ` : "") + poseWords(joints));
  const from = [tile.title && `${side} view`, view.note].filter(Boolean).join(": ");
  return [[name, model.name, tile.about].filter(Boolean), [from, ...how, tile.note].filter(Boolean)];
}

/** The joints that are not at home, because the rest look as they always do. One beyond its limits comes first. */
function poseWords(joints) {
  const home = model.resolvePose({});
  const rank = (path) => [!outsideLimits(model.joints[path], model.pose[path]), Boolean(model.joints[path].follows)];
  const moved = joints
    .filter((path) => Math.abs(model.pose[path] - home[path]) > 1e-6 || !rank(path)[0])
    .sort((a, b) => rank(a)[0] - rank(b)[0] || rank(a)[1] - rank(b)[1])
    .map((path) => `${path} ${jointValue(model.joints[path], model.pose[path])}${rank(path)[0] ? "" : " OUTSIDE LIMITS"}`);
  if (!moved.length) return `${joints.length === Object.keys(model.joints).length ? "every joint" : "the other joints"} at home`;
  return moved.slice(0, 5).join(", ") + (moved.length > 5 ? ` and ${moved.length - 5} more joints away from home` : "");
}

/** Which way a joint's axis points in this pose, in robot axes. */
function axis(joint, pose) {
  model.setPose(pose);
  return model.axisOf(joint).toArray();
}

/** For each row of tiles, how much of a small picture changes from each tile to the next. 0 is nothing. */
function motion(rows) {
  const [width, height] = [400, 300];
  const canvas = Object.assign(document.createElement("canvas"), { width, height });
  const context = canvas.getContext("2d", { willReadFrequently: true });
  return rows.map((tiles) => {
    let [before, changed] = [null, 0];
    for (const tile of tiles) {
      apply(tile);
      drawModel(tile, framing(tile).points, width, height, 1, 0.05, 0.05, 0.05);
      context.drawImage(stage.renderer.domElement, 0, 0, width, height);
      const { data } = context.getImageData(0, 0, width, height);
      for (let i = 0; before && i < data.length; i += 4) {
        if (Math.abs(data[i] - before[i]) + Math.abs(data[i + 1] - before[i + 1]) + Math.abs(data[i + 2] - before[i + 2]) > 40) changed++;
      }
      before = data;
    }
    return changed / (width * height * Math.max(tiles.length - 1, 1));
  });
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
  const plans = tiles.map((tile) => plan(context, tile, width, height));
  const most = Math.max(...plans.map(({ lines }) => lines.length));
  tiles.forEach((tile, i) => {
    const rows = tile.moving ? most : plans[i].lines.length; // so that every position is drawn at one scale
    drawTile(context, tile, plans[i], rows, (i % columns) * width, Math.floor(i / columns) * height, width, height);
  });
  context.fillStyle = theme.soft;
  for (let i = 1; i < columns; i++) context.fillRect(i * width - 0.5, 0, 1, canvas.height);
  for (let i = 1; i < rows; i++) context.fillRect(0, i * height - 0.5, canvas.width, 1);
  return canvas.toDataURL("image/png").split(",")[1];
}

window.frccad = { load, draw, axis, motion, shown, stage };
