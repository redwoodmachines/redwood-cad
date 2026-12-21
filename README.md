# Redwood CAD

[![License: MITNC-1.0](https://img.shields.io/badge/License-MITNC--1.0-red.svg)](LICENSE)

`redwood-cad` is a Rust compiler for mechanical CAD. It reads a native authoring file, records the design intent it can prove, and writes a `.mcad` revision that Git can store. Supported edits can move between OpenSCAD, FreeCAD and a few other mechanical formats without discarding the original source.

The practical question is which edits survive a change of application. An archive can restore an entire file even if the compiler understands none of its features. A STEP export can reproduce a shape while losing the sketch that drives it. This project measures those outcomes separately from editing and later recomputation.

## Quick start

Requires Rust 1.89 or newer, Cargo and Git.

```sh
cargo build --locked --release
cargo test --locked
```

The first build downloads locked dependencies. Output paths must be new.

```sh
D=$(mktemp -d)
RW=target/release/redwood-cad

"$RW" import tests/fixtures/hose/before.scad --id hose --assume-mm --out "$D/hose.mcad"
"$RW" describe "$D/hose.mcad"
"$RW" interface "$D/hose.mcad" --to freecad
"$RW" export "$D/hose.mcad" --to freecad --out "$D/to-freecad"
"$RW" revise "$D/hose.mcad" --set adapter_inner_diameter_saw=43.5 --out "$D/saw.mcad"
"$RW" export "$D/saw.mcad" --to original --out "$D/back"
```

A longer hose and spacer walkthrough is in [docs/getting-started.md](docs/getting-started.md). Command details are in [docs/cli.md](docs/cli.md).

## What the compiler does

| Stage | Work |
| --- | --- |
| Read | Preserve source bytes and observe objects, features, geometry, dimensions and external references. |
| Lift | Bind numeric owners to sketch constraints, spreadsheet cells, source spans, feature history or assembly placements. |
| Represent | Store typed parameters, units, rules, dependencies and the native complement. |
| Lower | Generate a recipient document and a receipt. Inspect which fields that recipient can edit. |
| Read back | Reproduce the issued view, verify protected fields and compute the edits. |
| Reconcile | Combine independent child revisions and reject stale, conflicting or lossy merges. |

See [docs/architecture.md](docs/architecture.md) and [docs/format.md](docs/format.md).

## Supported routes

| Origin | Editable scope | Limit |
| --- | --- | --- |
| OpenSCAD | Checked assignments, modules, supported booleans, transforms, patterns and extrusions into FreeCAD | Arbitrary code and general free-form geometry stay outside the evaluator. |
| FreeCAD | Dimension sheets, linked panels, annular sketches, selected pads, pockets, shells, datums and Assembly4 paths | A native solve may migrate face names or discard presentation metadata. |
| SolidCraft | Selected parameterized histories and OpenSCAD projections | A valid literal can still break a native blend. |
| Fusion and SOLIDWORKS | Read history where available and import a supported projection | Original F3D and SLDPRT files stay unchanged. Native write-back is not claimed. |
| STEP, BREP, STL, 3MF | Measured geometry, mesh and placement exchange where checks succeed | Design history cannot be inferred from geometry alone. Unitless inputs need `--assume-mm`. |

Use `describe` before choosing a route. Use `interface` to see which edits can return. `--allow-lossy` permits a declared partial export. `--allow-unmeasured` permits an otherwise blocked STEP review copy. Neither upgrades the measured result.

## Repository layout

```
src/                 compiler library and CLI
src/bin/             redwood-github collector
tests/               integration tests
tests/fixtures/      offline CAD fixtures
docs/                user and developer documentation
research/            internal notes
```

## Fixtures and third-party files

The hose adapter fixtures come from [Moritz Firsching](https://github.com/mo271/models) under the MIT license. The RepRap spacer fixtures come from [jand1122/RepRap-XY](https://github.com/jand1122/RepRap-XY) under CC BY-SA 4.0. See [tests/fixtures](tests/fixtures).

## Native verification

Most compiler work is offline. Some FreeCAD edits depend on the host solver: pads, shells, drills and similar features. A saved solid can look unchanged while the sketch that drives it is broken. For those graphs, `revise` and `check-in` need a local FreeCAD runtime.

That check lives in a separate repository: [redwood-native-check](https://github.com/redwoodmachines/redwood-native-check). It opens a reviewed document in FreeCAD, recomputes it, saves, reopens and reports the result. The compiler launches it only when you pass `--freecad-runner`. The path must be absolute. A CAD file cannot choose or download a runner.

```sh
redwood-cad revise design.mcad --from edited-export \
  --freecad-runner /absolute/path/to/redwood-native-check \
  --out next.mcad
```

Use only reviewed documents and a trusted host installation. Inspect source, linked objects and scripts before opening third-party CAD in a native application.

## License

Original work in this repository is licensed under the [MIT + NO CLAUDE License (MITNC-1.0)](LICENSE). See [the-shop/mitnc](https://github.com/the-shop/mitnc) for the license text and application notes.

CAD fixtures under `tests/fixtures` keep their upstream licenses. See [THIRD_PARTY_LICENSES](THIRD_PARTY_LICENSES).
