# Published OpenSCAD hose adapter

These unmodified sources are [Moritz Firsching's hose adapter](https://github.com/mo271/models/tree/15973c65cf905bb11ef58b56e09af3f771a87e2a/hose_adapter) under the [upstream MIT license](LICENSE). Each file comes from the same path in one of three consecutive Git commits. The links include the matching published STL.

| Local source | GitHub revision | Saw bore, mm | Vacuum bore, mm | Boolean overlap, mm | Published STL volume, mm³ |
| --- | --- | ---: | ---: | ---: | ---: |
| [Before](before.scad) | [e20f39b](https://github.com/mo271/models/tree/e20f39b747bd4062775f46651a0ae8adf1405a24/hose_adapter) | 43 | 44.4 | 0.015 | 18,728.91649 |
| [Middle](mid.scad) | [c0cd166](https://github.com/mo271/models/tree/c0cd1663c8d55d08b7feefc727de3b2dc28121c4/hose_adapter) | 43.5 | 45.1 | 0.015 | 19,314.72797 |
| [After](after.scad) | [15973c6](https://github.com/mo271/models/tree/15973c65cf905bb11ef58b56e09af3f771a87e2a/hose_adapter) | 37.16 | 45.1 | 0.025 | 28,149.36219 |

The [regression test](../../scad_source.rs) applies two input changes at each transition and compares the entire resulting source with the next published version. It also checks the 200-sided sections against the upstream mesh volumes assuming millimetres. The 22 mm saw-side cut extends slightly into the 35 mm wider bore, so the extra overlap removes no additional material. This history was chosen as a development case.
