# Writing code for frccad

Read `ARCHITECTURE.md` first. This page is the working checklist.

**Parts.** Stock you cut is a `MadePart`; copy `src/frccad/parts/stock.py`. Things you buy are a
`BoughtPart`; see `src/frccad/parts/bought.py`. Both are keyword-only dataclasses. Fields define the part's
key, so put every parameter that changes the shape in a field. Read bought dimensions from the catalog with
`self.dim("...")`. Never type a vendor dimension into code. If no source gives a dimension the shape needs,
name it in `guesses()`.

**Interfaces.** Face interfaces point +Z out of the material. Shafts and bores run +Z along the axis. Use
these names so assemblies read alike: `bore`, `axis`, `mount` (the face or pattern that bolts down),
`output`, `top`, `bottom`, `left`, `right`, `start`, `end`.

**Numbers.** mm, kg, N, N-m, degrees, rpm, seconds. Any other unit goes in the parameter name.

**Missing data.** Raise `MissingDataError`, or return `Sourced.unknown(...)`. Never use a silent default.

**Formulas.** The docstring gives the source, what is assumed and where it stops being valid. Test against a
worked example from an outside source, not against the code's own output.

**Checks.** Register with `@check(...)`, loop with `ctx.examine(...)`, and yield findings that name the parts,
the measured value, the limit and a fix. Every check has a test with a planted fault it must find and a good
design it must not complain about.

**Style.** Plain, short docstrings. Type annotations. No options nobody asked for. `uv run ruff check .`,
`uv run ruff format .` and `uv run pyright` must be clean.
