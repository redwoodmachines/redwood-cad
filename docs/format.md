# `.mcad` format

A `.mcad` revision has two encodings of the same member map:

- a deterministic ZIP for transfer
- an unpacked directory for Git

`design.json` records member hashes, routes, drivers, limits and the parent revision. `source.bin` preserves the input bytes.

Other members appear when applicable:

| Member | Role |
| --- | --- |
| `program.json` | Lifted editable program |
| `formulas.json` | Bound formulas and drivers |
| `csg.json` | Constructive solid operations |
| `master.FCStd` | Linked FreeCAD master document |
| `working.FCStd` | Working FreeCAD document |
| `observations.json` | Reader observations |
| `interface.scad` | Generated OpenSCAD view |
| dependency blobs | Linked source files |

Derived measurements that vary by machine are recomputed on export. `verify --replay` checks a package. `verify-export` checks an untouched output. `revise --from` imports intentional edits.

An unpacked tree is a single compiled design. A snapshot from `capture` is a source inventory of a directory. Keep an edited `.mcad` in Git when a native project cannot contain recipient-only code.
