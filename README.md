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

✅ supported · 🟡 in progress or experimental · ❌ not supported · `-` not applicable

| Software | Preserve source | Inspect | Measure | Read history | Edit parameters | Return edits | Native write-back | STEP export | Mesh export |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| OpenSCAD | ✅ | ✅ | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 |
| FreeCAD | ✅ | ✅ | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 |
| SolidCraft | ✅ | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | ❌ |
| Fusion 360 | ✅ | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | ❌ | 🟡 | 🟡 |
| SOLIDWORKS | ✅ | 🟡 | 🟡 | 🟡 | 🟡 | 🟡 | ❌ | 🟡 | 🟡 |
| STEP / STP | ✅ | ✅ | 🟡 | ❌ | ❌ | - | - | 🟡 | 🟡 |
| BREP | ✅ | ✅ | 🟡 | ❌ | ❌ | - | - | 🟡 | 🟡 |
| STL | ✅ | ✅ | 🟡 | ❌ | ❌ | - | - | ❌ | 🟡 |
| 3MF | ✅ | ✅ | 🟡 | ❌ | ❌ | - | - | ❌ | 🟡 |

Solver-backed FreeCAD graphs use [redwood-native-check](https://github.com/redwoodmachines/redwood-native-check), a separate FreeCAD host verifier.

## Licenses

Original work in this repository is licensed under the [MIT + NO CLAUDE License (MITNC-1.0)](LICENSE). MITNC-1.0 grants MIT-style permissions to copy, modify, publish, distribute and sell the work, and excludes Anthropic, PBC and its affiliates from those rights. The full terms are in [LICENSE](LICENSE). The license text and application notes are at [the-shop/mitnc](https://github.com/the-shop/mitnc). GitHub classifies MITNC-1.0 as a custom license.

Third-party CAD fixtures keep their upstream licenses:

| Files | Author | License |
| --- | --- | --- |
| [`tests/fixtures/hose/`](tests/fixtures/hose/) | Moritz Firsching, [mo271/models](https://github.com/mo271/models) | [MIT](tests/fixtures/hose/LICENSE) |
| [`tests/fixtures/reprap/`](tests/fixtures/reprap/) | jand1122, [RepRap-XY](https://github.com/jand1122/RepRap-XY) | [CC BY-SA 4.0](tests/fixtures/reprap/LICENSE) |

[THIRD_PARTY_LICENSES](THIRD_PARTY_LICENSES) lists the same fixture notices.

## Notes

- **Preserve source** keeps the exact input bytes in the `.mcad` revision, even when later columns are yellow or red.
- **Inspect** means the compiler can inventory the file and report objects, references, parameters or diagnostics. `describe` shows the routes available for one design.
- **Measure** is conditional. STEP, BREP, STL and 3MF need a successful reader. Unitless STL and BREP need `--assume-mm`. A measured shape is not the same as editable history.
- **Read history** covers authored features, sketches, sheets and parameters. OpenSCAD history is the supported program subset. FreeCAD covers selected graphs. Fusion and SOLIDWORKS history is read where the codec can see it.
- **Edit parameters** and **return edits** are limited to supported scopes. `interface` reports which edits can return to OpenSCAD, FreeCAD or a spreadsheet. OpenSCAD currently covers checked assignments, modules, booleans, transforms, patterns and extrusions. FreeCAD currently covers dimension sheets, linked panels, annular sketches, selected pads, pockets, shells, datums and Assembly4 paths.
- **Native write-back** means the compiler can write a new native file for that application. OpenSCAD, FreeCAD and SolidCraft have partial write-back. Fusion and SOLIDWORKS can produce an editable derived projection with `import --feature`. The original `.f3d`, `.sldprt` and `.sldasm` files stay unchanged.
- **SolidCraft** can project supported histories to OpenSCAD. `rebuild` can check a trusted CLI evaluation on macOS. Edited SolidCraft source withholds STEP until an independent native rebuild. Mesh export is not a SolidCraft route.
- **STEP export** requires a successful solid readback. `--allow-unmeasured` can emit an otherwise blocked review copy. That copy is not a measured pass.
- **Mesh export** covers STL and 3MF where the mesh checks succeed. `--allow-lossy` permits a declared partial or approximate export.
- Arbitrary OpenSCAD code, general free-form geometry, and FreeCAD graphs outside the current subset remain open work.
- A native FreeCAD solve may migrate face names, alter topology or discard presentation metadata. Use only reviewed documents and a trusted host installation.
