// The assembly tree, built from part paths such as "intake/roller/shaft". Only the rows on screen exist as
// page elements, so thousands of parts scroll smoothly.

const ROW = 26; // px, as in app.css
const EYE = '<svg width="16" height="16" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.4"><path d="M1.5 8S4 3.5 8 3.5 14.5 8 14.5 8 12 12.5 8 12.5 1.5 8 1.5 8Z"/><circle cx="8" cy="8" r="2"/></svg>';
const EYE_OFF = '<svg width="16" height="16" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.4"><path d="M1.5 8S4 3.5 8 3.5 14.5 8 14.5 8 12 12.5 8 12.5 1.5 8 1.5 8Z" opacity=".4"/><path d="M3 13 13 3"/></svg>';
const CARET = '<svg width="10" height="10" viewBox="0 0 10 10" fill="currentColor"><path d="M3 1.5 7 5 3 8.5Z"/></svg>';

export class Tree {
  /** `on` supplies select(parts, add), toggle(parts) and zoom(parts). */
  constructor(box, note, stage, on) {
    Object.assign(this, { box, note, stage, on, open: new Set(), query: "", current: 0, rows: [] });
    box.addEventListener("scroll", () => this.draw());
    new ResizeObserver(() => this.draw()).observe(box);
    box.addEventListener("click", (e) => this.click(e));
    box.addEventListener("dblclick", (e) => {
      const row = this.rowAt(e);
      if (row) on.zoom(row.parts);
    });
    box.addEventListener("keydown", (e) => this.key(e));
  }

  setModel(model) {
    this.root = { name: model.name, path: "", children: new Map(), parts: model.parts };
    for (const part of model.parts) {
      let node = this.root;
      for (const name of part.path.split("/")) {
        if (!node.children.has(name)) {
          node.children.set(name, { name, path: node.path ? `${node.path}/${name}` : name, children: new Map(), parts: [] });
        }
        node = node.children.get(name);
        node.parts.push(part);
      }
      node.part = part;
    }
    this.layout();
  }

  search(text) {
    this.query = text.trim().toLowerCase();
    this.box.scrollTop = 0;
    this.current = 0;
    this.layout();
  }

  /** Work out the visible rows. */
  layout() {
    this.rows = [];
    if (this.query) {
      const has = (p) => [p.path, p.data.name, p.data.part_id, p.data.catalog_id, p.data.material].some((v) => v?.toLowerCase().includes(this.query));
      for (const p of this.root.parts) if (has(p)) this.rows.push({ name: p.path, path: p.path, parts: [p], part: p, level: 0, children: new Map() });
      this.note.textContent = `${this.rows.length} of ${this.root.parts.length} parts match`;
    } else {
      const add = (node, level) => {
        for (const child of node.children.values()) {
          this.rows.push({ ...child, level });
          if (this.open.has(child.path)) add(child, level + 1);
        }
      };
      add(this.root, 0);
      const rough = this.root.parts.filter((p) => p.approximate).length;
      this.note.textContent = `${this.root.parts.length} parts${rough ? `; ≈ marks ${rough} with simplified geometry` : ""}`;
    }
    this.current = Math.min(this.current, Math.max(this.rows.length - 1, 0));
    this.draw();
  }

  draw() {
    const first = Math.max(Math.floor(this.box.scrollTop / ROW) - 5, 0);
    const last = Math.min(Math.ceil((this.box.scrollTop + this.box.clientHeight) / ROW) + 5, this.rows.length);
    const { selected } = this.stage;
    const spacer = document.createElement("div");
    spacer.style.height = `${this.rows.length * ROW}px`;
    const shown = this.rows.slice(first, last).map((row, i) => {
      const chosen = row.parts.filter((p) => selected.has(p)).length;
      const visible = row.parts.some((p) => this.stage.isVisible(p));
      const e = document.createElement("div");
      e.className = `row${visible ? "" : " unseen"}${chosen && chosen < row.parts.length ? " partly" : ""}${first + i === this.current ? " current" : ""}`;
      e.style.top = `${(first + i) * ROW}px`;
      e.style.paddingLeft = `${6 + row.level * 14}px`;
      e.dataset.index = first + i;
      e.id = `row-${first + i}`;
      e.title = row.part ? `${row.path}\n${row.part.data.name}` : row.path;
      e.setAttribute("role", "treeitem");
      e.setAttribute("aria-level", row.level + 1);
      e.setAttribute("aria-selected", chosen === row.parts.length);
      if (row.children.size) e.setAttribute("aria-expanded", this.open.has(row.path));
      e.innerHTML = `<button class="caret${this.open.has(row.path) ? " open" : ""}" tabindex="-1" aria-hidden="true">${row.children.size ? CARET : ""}</button><span class="label"></span><span class="count"></span><button class="eye" tabindex="-1" aria-label="${visible ? "Hide" : "Show"}">${visible ? EYE : EYE_OFF}</button>`;
      e.querySelector(".label").textContent = row.name; // names come from the file, so never as HTML
      e.querySelector(".count").textContent = row.part ? (row.part.approximate ? "≈" : "") : row.parts.length;
      return e;
    });
    this.box.replaceChildren(spacer, ...shown);
    this.box.setAttribute("aria-activedescendant", `row-${this.current}`);
  }

  rowAt(event) {
    const e = event.target.closest(".row");
    return e ? this.rows[+e.dataset.index] : null;
  }

  click(event) {
    const row = this.rowAt(event);
    if (!row) return;
    this.current = this.rows.indexOf(row);
    if (event.target.closest(".caret") && row.children.size) this.expand(row, !this.open.has(row.path));
    else if (event.target.closest(".eye")) this.on.toggle(row.parts);
    else this.on.select(row.parts, event.shiftKey || event.metaKey || event.ctrlKey);
  }

  expand(row, on) {
    if (on) this.open.add(row.path);
    else this.open.delete(row.path);
    this.layout();
  }

  key(event) {
    const row = this.rows[this.current];
    const move = { ArrowDown: 1, ArrowUp: -1, PageDown: 10, PageUp: -10 }[event.key];
    if (move) this.go(this.current + move);
    else if (event.key === "ArrowRight" && row?.children.size) this.expand(row, true);
    else if (event.key === "ArrowLeft" && row) {
      if (this.open.has(row.path)) this.expand(row, false);
      else this.go(this.rows.findIndex((r) => r.path === row.path.slice(0, row.path.lastIndexOf("/"))));
    } else if ((event.key === "Enter" || event.key === " ") && row) this.on.select(row.parts, event.shiftKey);
    else return;
    event.preventDefault();
    event.stopPropagation();
  }

  go(index) {
    if (index < 0 && this.current === 0) return;
    this.current = Math.min(Math.max(index, 0), this.rows.length - 1);
    const top = this.current * ROW;
    if (top < this.box.scrollTop) this.box.scrollTop = top;
    if (top + ROW > this.box.scrollTop + this.box.clientHeight) this.box.scrollTop = top + ROW - this.box.clientHeight;
    this.draw();
  }

  /** Open the groups around a part and scroll to it. */
  reveal(part) {
    if (!this.query) {
      const names = part.path.split("/");
      for (let i = 1; i < names.length; i++) this.open.add(names.slice(0, i).join("/"));
      this.layout();
    }
    const index = this.rows.findIndex((r) => r.part === part);
    if (index >= 0) this.go(index);
  }
}
