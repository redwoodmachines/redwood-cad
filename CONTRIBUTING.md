# Contributing

Thanks for looking at Redwood CAD.

## Development

```sh
cargo test --locked
cargo build --locked --release
```

Solver-backed FreeCAD checks use [redwood-native-check](https://github.com/redwoodmachines/redwood-native-check). That project is a separate repository.

## Pull requests

- Keep changes focused.
- Add or update tests when behavior changes.
- Do not commit `target/` or other build output.
- Preserve upstream license notices on third-party fixtures.

By contributing, you agree that your original contributions are licensed under [MITNC-1.0](LICENSE).
