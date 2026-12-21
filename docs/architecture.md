# Architecture

`redwood-cad` is a compiler, not a geometry converter. A `.mcad` revision keeps the exact authoring file, the supported design intent, linked inputs and the limits of each writer.

## Pipeline

1. **Read.** Preserve source bytes. Observe objects, features, geometry, dimensions and external references. Keep failures visible.
2. **Lift.** Recognize editable programs. Bind numeric owners to sketch constraints, spreadsheet cells, source spans, feature history or assembly placements. Unsupported state stays in the original document.
3. **Represent.** Store typed parameters, units, rules, dependencies, optional constructive operations and native complements. A design ID survives changes. A revision identifies a sealed state. A source digest identifies exact bytes.
4. **Lower.** Generate a specific document and issue its receipt. Inspect the recipient fields, consumers, omissions and limits.
5. **Read back.** Reproduce the issued view, verify protected fields and compute the edits. Patch the owning inputs and lift the result again. Solver-backed graphs need [redwood-native-check](https://github.com/redwoodmachines/redwood-native-check), which runs FreeCAD on a disposable copy.
6. **Reconcile.** Reconstruct each child from its base, combine independent edits and recheck coupled invariants. Reject stale inputs, divergent local source, conflicting values and edits whose other data would be lost.

## Crates and binaries

| Target | Role |
| --- | --- |
| `redwood-cad` library | Readers, design model, emitters and revision operations |
| `redwood-cad` binary | Command-line compiler |
| `redwood-github` binary | Fetch pinned GitHub CAD trees without checking out or running project scripts |

Solver-backed FreeCAD graphs use the separate [redwood-native-check](https://github.com/redwoodmachines/redwood-native-check) binary.

## Storage

Git stores either a `.mcad` file or its unpacked tree. The [format notes](format.md) list the members. Content digests detect changes. They do not confer signer identity or trust.

Import and inspection work offline. Native sessions are explicit capabilities. A file cannot choose a runner.
