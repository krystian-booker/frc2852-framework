# Inventory, part lists and exported files

The **catalog** says a part exists. The **inventory** says whether the team has one. They are kept apart, so
a part in the catalog is never assumed to be on the shelf.

Nothing here buys, reserves or changes stock. The reports are advice.

## The inventory file

`team/inventory.csv` has one row per item. Open it in a spreadsheet or a text editor.

| Column | Meaning |
|---|---|
| `component_id` | the catalog id, or one of the special ids below; leave it empty for something not in the catalog |
| `part_number` | one size or version; leave it empty to cover all of them |
| `variants` | for items without part numbers: the size, such as `10-32 x 1 in`; `;` separates several |
| `description` | needed when there is no `component_id` |
| `manufacturer`, `supplier`, `location`, `note` | text |
| `state` | see below; the only column every row needs |
| `quantity` | single pieces that someone counted, of one product in one size |
| `reserved` | pieces promised to something else |
| `min_spares` | pieces to keep after the robot is built |
| `condition` | `new`, `used`, `damaged` or `unknown`; damaged parts are not counted as usable |
| `unit_cost`, `currency` | cost to replace one piece, such as `12.50` and `CAD` |
| `lead_time_days` | days from order to arrival |
| `counted_on` | date of the count, `2027-01-15` |

**Count pieces, not packs.** A full 4-pack of wheels is 4. A raw bar or sheet is 1, and so is a roll of wire.

**Say which size you counted.** Many catalog entries hold several sizes. Give the `part_number`. If the part has
none, copy the size that the procurement report prints in square brackets into `variants`: `10-32 x 1 in` for a
screw, or `ratio L2, ...` for a swerve module. `10-32 x 1/2 in`, `10-32x0.5"` and `10-32 x 12.7 mm` are the same size.
A row with only `10-32` covers every length, so use it without a quantity. Spreadsheets like to turn `10-32` into a
date: format the column as text first.

### States

| State | Use it when | Rank |
|---|---|---|
| `in_stock_verified_quantity` | someone counted them; needs a `quantity` | `IN_STOCK` 0 if enough are free, otherwise `PURCHASE` 3 |
| `in_stock_unknown_quantity` | the team has this product, but nobody counted | `LIKELY` 1 |
| `commonly_stocked` | the team keeps this kind of thing; this exact one needs checking | `COMMON` 2 |
| `available_to_purchase` | it must be bought | `PURCHASE` 3 |
| `special_order` | it can be had, but slowly | `SPECIAL_ORDER` 4 |
| `unknown`, or no row at all | nobody has recorded it | `UNKNOWN` 5 |
| `unavailable` | it cannot be had | `UNAVAILABLE` 6 |
| `prohibited` | the team or the rules do not allow it | `PROHIBITED` 7 |

A lower rank is easier to get. Plain words such as `In stock, unknown quantity` are accepted.

A row for a whole family says less about one size of it. Then `in_stock_unknown_quantity` gives `COMMON`. A counted
family gives `COMMON` while there are enough pieces in all, and `PURCHASE` when even all of them are too few.

### Special ids

- `stock.tube-1x2x0.125-6061-t6` is raw stock. The cut list prints the id for every bar it needs. Copy it from there.
  The sizes are in inches: width, height and wall for a tube, and one size for a sheet or a shaft. `2x1` is `1x2`.
  Roller tube and other stock with its own catalog entry keeps its catalog id.
- `category:belt` covers every belt that has no row of its own.

When several rows fit, the most specific wins: part number, then size, then component, then category. A `prohibited`
row for a component always wins. `REV-21-2029` and `REV-21-2029-PK4` count as the same part.

### Changing it

Edit the file, then check it:

```python
from frccad.inventory import load_inventory

print(load_inventory().problems())  # rows that match nothing, counts that name no size, too many reserved
```

Loading stops at bad rows and lists all of them with their line numbers. In a spreadsheet, save the file as
`CSV UTF-8 (comma delimited)`. To convert between CSV and JSON, load
one and save the other: `save_inventory(load_inventory(), Path("out/inventory.json"))`.

### What the file says today

It holds only what the project brief states, and **it has no counts**. Each note says what the brief leaves out,
such as a brand or an alloy. Motors, motor controllers, the MK4i modules and SystemCore have no rows: the brief
names them as the plan for the robot and does not say the team owns them. The first shop count should add them.

## Asking about one part

```python
from frccad.inventory import Rank, availability

rank = availability("rev.compliant-wheels", "REV-21-2029-PK4", quantity=6)
if rank <= Rank.COMMON:
    ...  # worth looking on the shelf first
```

Selectors use the rank to prefer what the team already has.

## Connecting another system

Write a class with a `name` and a `read` method that returns an `Inventory`. Pass the result as `inventory=`.

```python
from frccad.inventory import inventory_from_rows


class ShopApp:
    name = "shop app"

    def read(self):
        rows = fetch_from_the_app()  # your code
        return inventory_from_rows(
            (
                {"component_id": r["sku"], "state": "in_stock_verified_quantity", "quantity": r["count"]}
                for r in rows
            ),
            self.name,
        )


report = procurement_report(robot, inventory=ShopApp().read())
```

There is no write method on purpose.

## Lists and reports

```python
from pathlib import Path
from frccad.export.reports import procurement_report, write_reports

print(procurement_report(robot, robots=2).to_text())
write_reports(robot, Path("out/lists"))
```

`write_reports` writes the bill of materials, cut list, print list, hardware list, mass by subsystem and
procurement report.

- **The bill of materials and the masses are for one robot.** The other lists are for `robots=`. Each row says which.
- **An unknown mass, price or order number is written as `unknown`** and named in the totals. It is never zero.
- **Currencies are not converted**, because no exchange rate is known. Totals stay apart.
- **"At least"** in front of a price means the catalog has only a starting price for the family.
- **A clearance or sale price** gives a range up to the list price. A part that the catalog calls out of stock or
  discontinued says so on its own line.
- **Things sold by length**, such as rope, chain, wire and foam, are given in metres. A count of rolls does not say
  what is left on them, so they always need a look, and they have no total price.
- **One piece is never promised twice.** When two lines could use the same row, the second gets what the first leaves.
- **The cut list** gives lengths from long point to long point, and names the face the long point of each miter is on.
  Right is on your right when you look along the tube from its start, with the top face up. Each bar loses one saw
  kerf to square its end and one after each piece. The kerf is an assumption until
  someone measures the blade. Pass `kerf_mm=` once it is known.
- **Sheet parts are listed with their blank size, but not arranged on sheets.** The team profile has no sheet sizes.
- **Substitutes** are offered only where every size that matters is known and equal, and for wheels also the kind and
  the hardness. Someone must still check them.

## Files for other programs

```python
from frccad.export.reports import write_part_files
from frccad.export.step import write_step

print(write_step(robot, Path("out/robot.step")).describe())
write_part_files(robot, Path("out/parts"))  # one file per part the team makes or prints
```

Running `write_part_files` again removes the files it wrote earlier for parts that have changed or are gone. It
remembers them in `written-by-frccad.json`. Other files in the folder are left alone. The other hand of a mirrored
part has its own number, such as `INT-003-M`.

| Format | Use it for | What it leaves out |
|---|---|---|
| STEP | another CAD program | parameters, joints, fits, threads, materials |
| 3MF | 3D printing | exact curves, infill, supports, print direction |
| STL | slicers without 3MF | the same, and also units, name and colour |
| DXF | full-size templates and ordered plates | thickness and depth, except as notes |

Each export returns a list of what the file leaves out. Every file is checked before it is kept: STEP and DXF are
read back and compared with the design, and meshes must be closed and have the right volume. The same design
always gives the same file, byte for byte.

A DXF shows the plate from its `top` face. Measure the 100 mm line on a printed copy before using it.
