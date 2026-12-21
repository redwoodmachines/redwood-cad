# Redwood CAD

`redwood-cad` is a Rust compiler for mechanical CAD. It reads a native authoring file, records the design intent it can prove, and writes a `.mcad` revision that Git can store. Supported edits can move between OpenSCAD, FreeCAD and a few other mechanical formats without discarding the original source.

This repository is a work in progress. The table below is the current compatibility record.

## Quick start

Requires Rust 1.89 or newer, Cargo and Git.

```sh
cargo build --locked --release
cargo test --locked
```

## Progress

Compatibility is per application and per operation. A file can be readable, measurable, or editable. Those are separate results.

| Software | Read | Editable work so far | Still open |
| --- | --- | --- | --- |
| OpenSCAD | Source inventory and supported programs | Checked assignments, modules, booleans, transforms, patterns and extrusions can move to FreeCAD and return | Arbitrary OpenSCAD code and general free-form geometry |
| FreeCAD | `.FCStd` documents, references, sheets and selected feature graphs | Dimension sheets, linked panels, annular sketches, selected pads, pockets, shells, datums and Assembly4 paths | Broader feature coverage. Solver-backed graphs need a native recompute |
| SolidCraft | Selected parameterized histories | OpenSCAD projections of supported histories. `rebuild` can check a trusted CLI evaluation on macOS | Native write-back beyond the supported histories. A valid literal can still break a blend |
| Fusion 360 | History where the `.f3d` reader can see it | `describe` and `import --feature` for a supported derived projection | Native Fusion write-back. Original `.f3d` files stay unchanged |
| SOLIDWORKS | History where the `.sldprt` / `.sldasm` reader can see it | `describe` and `import --feature` for a supported derived projection | Native SOLIDWORKS write-back. Original files stay unchanged |
| STEP / STP | Measured solids where the reader succeeds | Export when the measured checks pass | Design history cannot be recovered from STEP alone |
| BREP | Measured geometry when units are known or `--assume-mm` is set | Exchange where checks succeed | Authoring history |
| STL | Mesh measurement when units are known or `--assume-mm` is set | Mesh export where checks succeed | Authoring history |
| 3MF | Mesh and assembly measurement | Mesh or assembly export where checks succeed | Authoring history |

`describe` reports the routes available for one design. `interface` reports which edits can return to OpenSCAD, FreeCAD or a spreadsheet.

Solver-backed FreeCAD graphs use [redwood-native-check](https://github.com/redwoodmachines/redwood-native-check), a separate FreeCAD host verifier.

## Licenses

Original work in this repository is licensed under the [MIT + NO CLAUDE License (MITNC-1.0)](LICENSE). MITNC-1.0 grants MIT-style permissions to copy, modify, publish, distribute and sell the work, and excludes Anthropic, PBC and its affiliates from those rights. The full terms are in [LICENSE](LICENSE). The license text and application notes are at [the-shop/mitnc](https://github.com/the-shop/mitnc). GitHub classifies MITNC-1.0 as a custom license.

Third-party CAD fixtures keep their upstream licenses:

| Files | Author | License |
| --- | --- | --- |
| [`tests/fixtures/hose/`](tests/fixtures/hose/) | Moritz Firsching, [mo271/models](https://github.com/mo271/models) | [MIT](tests/fixtures/hose/LICENSE) |
| [`tests/fixtures/reprap/`](tests/fixtures/reprap/) | jand1122, [RepRap-XY](https://github.com/jand1122/RepRap-XY) | [CC BY-SA 4.0](tests/fixtures/reprap/LICENSE) |

[THIRD_PARTY_LICENSES](THIRD_PARTY_LICENSES) lists the same fixture notices.
