# Getting started

Build the compiler from the repository root:

```sh
cargo build --locked --release
cargo test --locked
```

## Edit an OpenSCAD hose adapter

The [hose fixtures](../tests/fixtures/hose/README.md) are three published versions of one adapter. This run changes each bore on its own branch, merges the independent edits, and checks that the recovered OpenSCAD matches the next published file.

```sh
set -eu
D=$(mktemp -d)
RW=target/release/redwood-cad

"$RW" import tests/fixtures/hose/before.scad --id hose --assume-mm --out "$D/hose.mcad"
"$RW" interface "$D/hose.mcad" --to freecad
"$RW" export "$D/hose.mcad" --to freecad --out "$D/to-freecad"
"$RW" revise "$D/hose.mcad" --set adapter_inner_diameter_saw=43.5 --out "$D/saw.mcad"
"$RW" revise "$D/hose.mcad" --set adapter_inner_diameter_vacuum=45.1 --out "$D/vacuum.mcad"
"$RW" reconcile "$D/hose.mcad" "$D/saw.mcad" "$D/vacuum.mcad" --out "$D/middle.mcad"
"$RW" delta "$D/hose.mcad" "$D/middle.mcad"
"$RW" export "$D/middle.mcad" --to original --out "$D/back"
cmp tests/fixtures/hose/mid.scad "$D/back/source/before.scad"
"$RW" unpack "$D/middle.mcad" --out "$D/tree"
"$RW" verify "$D/tree" --replay
"$RW" pack "$D/tree" --out "$D/repacked.mcad"
cmp "$D/middle.mcad" "$D/repacked.mcad"
```

To edit the same model in FreeCAD, open `$D/to-freecad/design.FCStd`. In `Spreadsheet`, set B1 to 43.5 mm and recompute, then B2 to 45.1 mm and recompute again. Save in place and leave `export.json` beside the document.

```sh
"$RW" revise "$D/hose.mcad" --from "$D/to-freecad" --out "$D/returned.mcad"
"$RW" export "$D/returned.mcad" --to original --out "$D/recovered"
cmp tests/fixtures/hose/mid.scad "$D/recovered/source/before.scad"
```

## Edit a FreeCAD spacer in OpenSCAD

```sh
"$RW" import tests/fixtures/reprap/spacer-7mm.FCStd --id reprap/spacer --out "$D/spacer.mcad"
"$RW" interface "$D/spacer.mcad" --to openscad
"$RW" export "$D/spacer.mcad" --to openscad --out "$D/to-openscad"
```

In `to-openscad/interface.scad`, change `rw_inner_radius` from 2.25 to 2.5 and `rw_outer_radius` from 5 to 5.5. Render after each change. Save the source and keep the receipt alongside it.

```sh
"$RW" revise "$D/spacer.mcad" --from "$D/to-openscad" --out "$D/larger.mcad"
"$RW" export "$D/larger.mcad" --to original --out "$D/to-native"
"$RW" export "$D/larger.mcad" --to step --out "$D/neutral"
"$RW" verify-export "$D/larger.mcad" "$D/neutral"
```

See the [RepRap fixtures](../tests/fixtures/reprap/README.md) for the upstream files and license.
