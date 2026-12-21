# CLI

Build with `cargo build --locked --release`. The compiler binary is `target/release/redwood-cad`. The collector binary is `target/release/redwood-github`.

Run `redwood-cad --help` or `redwood-cad <command> --help` for the current flags.

## Design commands

| Command | Purpose |
| --- | --- |
| `import` | Package one CAD source and its supported views in a `.mcad` design |
| `describe` | Show exposed inputs, routes, checksums and limits |
| `interface` | Trace writable inputs to recipient cells or literals |
| `export` | Emit a view with a receipt in a new directory |
| `revise` | Apply `KEY=NUMBER` inputs or accept a previously exported directory. Solver-backed FreeCAD graphs need `--freecad-runner` |
| `delta` | Compare two `.mcad` revisions of one design |
| `reconcile` | Merge compatible edits from two children of a common revision |
| `refresh` | Preview an upstream dimension-sheet revision |
| `verify-export` | Check an unedited export against its design |
| `rebuild` | Rebuild a SolidCraft source in a trusted native CLI |

## Revision storage

| Command | Purpose |
| --- | --- |
| `unpack` | Write `.mcad` members to a new Git-ready directory |
| `pack` | Pack a verified Git representation into a new `.mcad` file |

## Snapshots and projects

| Command | Purpose |
| --- | --- |
| `capture` | Capture a directory into a new Git working tree |
| `verify` | Check hashes and links. `--replay` re-runs readers |
| `restore` | Restore original bytes into a new directory |
| `checkout` | Package a source and its recorded dependencies from a snapshot |
| `check-in` | Preview or write a snapshot update from a checked-out edit |
| `dependencies` | Check CAD references against exact Git paths |
| `impact` | Trace captured file references and spreadsheet alias uses |
| `mates` | Inspect or change Assembly4 attachments and linked panels |
| `history` | Compare two committed snapshots without changing the checkout |

## Inspection

| Command | Purpose |
| --- | --- |
| `inspect` | Read a file without running its design code |
| `diff` | Compare bindings, measured bodies, references and placements |
| `pairs` | Compare entire sets of files inside a snapshot |
| `audit` | Screen declared exports for volume disagreements |
| `suggest` | List geometry candidates for human review |
| `check-mesh` | Compare a STEP solid's edge samples against an STL |

## Collector

```sh
redwood-github DEST --repo OWNER/REPO --commit FULL_SHA [--under DIR]
```

The collector fetches Git objects only. It does not check out a project or run repository scripts. Each `index.tsv` records the upstream path, commit, Git blob ID, SHA-256 and size.
