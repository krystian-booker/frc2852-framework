// Everything written on top of the 3D picture: axes, scale bar, labels, markers and measurements.
// It is drawn on a plain 2D canvas, on screen and in rendered images alike.

import { Vector3 } from "three";
import { inches, length, matrixOf } from "./model.js";
import { MARKS, OVERLAY, SEVERITY } from "./stage.js";

const FONT = 'system-ui, -apple-system, "Segoe UI", Roboto, "Noto Sans", "DejaVu Sans", Arial, sans-serif';
const AXES = [["X", "#d6323a", [1, 0, 0]], ["Y", "#1f9d4d", [0, 1, 0]], ["Z", "#2b6fe0", [0, 0, 1]]];
const SCALE_STEPS = [0.05, 0.1, 0.25, 0.5, 1, 2, 3, 6, 12, 24, 48, 96, 240, 480]; // inches

export class Ink {
  /** `size` scales text and symbols; 1 suits a normal screen. */
  constructor(context, stage, size = 1) {
    this.c = context;
    this.stage = stage;
    this.size = size;
    this.top = 0; // labels stay below this line, clear of a heading
    context.lineJoin = "round";
    context.lineCap = "round";
  }

  text(words, x, y, { size = 13, weight = 500, color = this.stage.theme.ink, align = "left", base = "middle", halo = true } = {}) {
    const { c } = this;
    c.font = `${weight} ${size * this.size}px ${FONT}`;
    c.textAlign = align;
    c.textBaseline = base;
    if (halo) {
      c.strokeStyle = this.stage.theme.halo;
      c.lineWidth = 4 * this.size;
      c.strokeText(words, x, y);
    }
    c.fillStyle = color;
    c.fillText(words, x, y);
    return c.measureText(words).width;
  }

  /** Pack phrases into lines no wider than `width`. */
  wrap(phrases, width, size, weight = 500) {
    this.c.font = `${weight} ${size * this.size}px ${FONT}`;
    const lines = [];
    for (const phrase of phrases) {
      const longer = `${lines.at(-1)}  ·  ${phrase}`;
      if (lines.length && this.c.measureText(longer).width <= width) lines[lines.length - 1] = longer;
      else lines.push(phrase);
    }
    return lines;
  }

  line(points, color, width = 1.5, dash = []) {
    const { c } = this;
    c.beginPath();
    points.forEach((p, i) => (i ? c.lineTo(p.x, p.y) : c.moveTo(p.x, p.y)));
    c.setLineDash(dash.map((d) => d * this.size));
    c.strokeStyle = color;
    c.lineWidth = width * this.size;
    c.stroke();
    c.setLineDash([]);
  }

  dot(p, radius, fill, stroke = this.stage.theme.halo, width = 2) {
    const { c } = this;
    c.beginPath();
    c.arc(p.x, p.y, radius * this.size, 0, 2 * Math.PI);
    if (fill) {
      c.fillStyle = fill;
      c.fill();
    }
    c.strokeStyle = stroke;
    c.lineWidth = width * this.size;
    c.stroke();
  }

  /** Robot axis directions, drawn at a fixed place in the picture. */
  triad(x, y, reach = 30) {
    const { camera } = this.stage;
    const arms = AXES.map(([name, color, direction]) => {
      const v = new Vector3(...direction).transformDirection(camera.matrixWorldInverse);
      return { name, color, v };
    }).sort((a, b) => a.v.z - b.v.z); // the arm pointing at the viewer is drawn last
    const r = reach * this.size;
    for (const { name, color, v } of arms) {
      const tip = { x: x + v.x * r, y: y - v.y * r };
      const flat = Math.hypot(v.x, v.y);
      if (flat < 0.08) { // straight at or away from the viewer: the usual dot or cross
        this.dot({ x, y }, 5, v.z > 0 ? color : this.stage.theme.halo, color);
        this.text(name, x - 12 * this.size, y + 12 * this.size, { color, weight: 700, align: "center" });
        continue;
      }
      this.line([{ x, y }, tip], color, 2.5);
      const out = 1 + 0.33 / Math.max(flat, 0.35);
      this.text(name, x + v.x * r * out, y - v.y * r * out, { color, weight: 700, align: "center" });
    }
  }

  /** A bar of a round length in inches. In perspective it is true at the middle of the model. */
  scaleBar(right, y, room) {
    const { stage } = this;
    const longest = (room * stage.pixelSize) / 25.4;
    const value = SCALE_STEPS.filter((s) => s <= longest).at(-1) ?? longest;
    const width = (value * 25.4) / stage.pixelSize;
    const left = right - width;
    const tick = 5 * this.size;
    for (const [color, w] of [[stage.theme.halo, 6], [stage.theme.ink, 2]]) {
      this.line([{ x: left, y: y - tick }, { x: left, y }, { x: right, y }, { x: right, y: y - tick }], color, w);
    }
    const words = `${+value.toPrecision(3)} in (${+(value * 25.4).toPrecision(4)} mm)${stage.perspective ? " at centre" : ""}`;
    this.text(words, right, y - 14 * this.size, { align: "right", weight: 600 });
  }

  /** The robot's origin on the floor, with labelled axes. */
  origin(reach) {
    const at = this.stage.project(new Vector3());
    for (const [name, color, direction] of AXES) {
      const tip = this.stage.project(new Vector3(...direction).multiplyScalar(reach));
      if (Math.hypot(tip.x - at.x, tip.y - at.y) < 8) continue;
      this.line([at, tip], this.stage.theme.halo, 5);
      this.line([at, tip], color, 2);
      const side = tip.x > at.x + 4 ? "left" : tip.x < at.x - 4 ? "right" : "center";
      const gap = { left: 6, right: -6, center: 0 }[side] * this.size;
      this.text({ X: "+X forward", Y: "+Y left", Z: "+Z up" }[name], tip.x + gap, tip.y + (tip.y > at.y ? 9 : -9) * this.size, { color, weight: 600, align: side });
    }
    this.dot(at, 3.5, this.stage.theme.ink);
  }

  /** Small axes at each named interface: red X, green Y, and blue Z, which points out of a face or along a shaft. */
  interfaces(parts, { names = true, reach = 16 } = {}) {
    const labels = []; // interfaces at the same place share one label
    for (const part of parts) {
      const matrix = part.drawn();
      for (const { name, frame } of part.data.interfaces) {
        const m = matrix.clone().multiply(matrixOf(frame));
        const origin = new Vector3().setFromMatrixPosition(m);
        const at = this.stage.project(origin);
        AXES.forEach(([, color], axis) => {
          const direction = new Vector3().setFromMatrixColumn(m, axis).multiplyScalar(reach * this.size * this.stage.pixelSize);
          this.line([at, this.stage.project(direction.add(origin))], color, axis === 2 ? 2.5 : 1.5);
        });
        const near = labels.find((l) => Math.hypot(l.at.x - at.x, l.at.y - at.y) < 16 * this.size);
        if (!near) labels.push({ at, names: [name] });
        else if (!near.names.includes(name)) near.names.push(name);
      }
    }
    if (names) for (const l of labels) this.text(l.names.join(", "), l.at.x + 7 * this.size, l.at.y - 11 * this.size, { size: 11 });
  }

  /** The usual quartered circle, but only when every mass is known. Otherwise a hollow ring that says so. */
  centerOfMass() {
    const { model, theme } = this.stage;
    const m = model.massOf();
    if (!m.center) return;
    const at = this.stage.project(m.center);
    const r = 9 * this.size;
    const { c } = this;
    if (m.missing) {
      this.line([{ x: at.x - r, y: at.y }, { x: at.x + r, y: at.y }], SEVERITY.warning, 1.5);
      this.line([{ x: at.x, y: at.y - r }, { x: at.x, y: at.y + r }], SEVERITY.warning, 1.5);
      c.setLineDash([4 * this.size, 3 * this.size]);
      this.dot(at, 9, null, SEVERITY.warning);
      c.setLineDash([]);
    } else {
      this.dot(at, 9, "#ffffff", theme.ink, 1.5);
      c.fillStyle = "#10161c";
      for (const start of [0, Math.PI]) {
        c.beginPath();
        c.moveTo(at.x, at.y);
        c.arc(at.x, at.y, r, start, start + Math.PI / 2);
        c.fill();
      }
    }
    this.tag(massCaption(m), at.x + 15 * this.size, at.y, m.missing ? SEVERITY.warning : theme.ink);
  }

  /** A label on a solid background, for text that must stay readable over anything. */
  tag(words, x, y, color = this.stage.theme.ink) {
    const { c } = this;
    c.font = `600 ${12.5 * this.size}px ${FONT}`;
    const width = c.measureText(words).width + 12 * this.size;
    const height = 20 * this.size;
    const left = Math.min(Math.max(x, 4), this.stage.width - width - 4);
    y = Math.min(Math.max(y, this.top + height / 2 + 4), this.stage.height - height);
    c.fillStyle = this.stage.theme.background;
    c.strokeStyle = color;
    c.lineWidth = 1.2 * this.size;
    c.beginPath();
    c.roundRect(left, y - height / 2, width, height, 4 * this.size);
    c.fill();
    c.stroke();
    this.text(words, left + 6 * this.size, y + 0.5, { size: 12.5, weight: 600, color, halo: false });
  }

  /** A ring around a place that needs attention. */
  marker(point, color, words = "") {
    const at = this.stage.project(point);
    this.dot(at, 13, null, this.stage.theme.halo, 5);
    this.dot(at, 13, null, color, 2.5);
    if (words) this.tag(words, at.x + 20 * this.size, at.y - 20 * this.size, color);
  }

  overlayNames() {
    for (const overlay of this.stage.shownOverlays()) {
      const { corners } = this.stage.overlayBox(overlay);
      const top = corners.map((p) => this.stage.project(p)).sort((a, b) => a.y - b.y)[0];
      if (top.x < 0 || top.y < 0 || top.x > this.stage.width || top.y > this.stage.height) continue;
      const kind = overlay.kind === "keep_out" ? "keep out" : "limit";
      this.tag(`${overlay.name} (${kind})`, top.x + 6 * this.size, top.y - 12 * this.size, OVERLAY[overlay.kind] ?? OVERLAY.envelope);
    }
  }

  measurement(m) {
    const color = this.stage.theme.select;
    const ends = m.ends.map((p) => this.stage.project(p));
    if (ends.length === 2) {
      this.line(ends, this.stage.theme.halo, 5);
      this.line(ends, color, 2);
    }
    for (const p of ends) this.dot(p, 4.5, color);
    if (m.distance !== undefined) {
      this.tag((m.rough ? "about " : "") + length(m.distance) + (this.stage.explode ? " when assembled" : ""), (ends[0].x + ends[1].x) / 2 + 10 * this.size, (ends[0].y + ends[1].y) / 2 - 14 * this.size, color);
    }
  }

  /** Coloured squares with the names they stand for, stacked upwards from (x, y). Without a colour it is only text. */
  legend(entries, x, y) {
    const step = 19 * this.size;
    entries.forEach(([color, words], i) => {
      const at = y - (entries.length - 1 - i) * step;
      if (color) {
        this.c.fillStyle = color;
        this.c.fillRect(x, at - 5.5 * this.size, 11 * this.size, 11 * this.size);
      }
      this.text(words, x + 18 * this.size, at, { size: 12.5 });
    });
  }
}

export function massCaption(m) {
  if (!m.counted) return "no parts with mass";
  if (m.missing) return `centre of mass not known: ${m.missing} of ${m.counted} parts have no mass`;
  const [x, y, z] = m.center.toArray().map((v) => inches(v, 2));
  return `centre of mass ${x}, ${y}, ${z}${m.estimated ? ` (${m.estimated} masses estimated)` : ""}`;
}

export const markColor = (i) => MARKS[i % MARKS.length];
