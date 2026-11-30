# Source provenance and third-party notices

This source snapshot was prepared from the SolidCraft NC1 plugin v0.3.8 sources and the test package from the [public v0.3.8 release](https://github.com/DCB-ENG/solidcraft-nc1-plugin/releases/tag/v0.3.8). The [MIT licence](LICENSE) covers original DCB-ENG source and documentation. The terms below apply to the corresponding third-party material.

| Files | Origin and scope |
| --- | --- |
| `converter/plugin`, `converter/browse` | Plugin commands, Windows picker, analytic command templates and host tests. The SolidCraft WIT interface follows the SolidCraft plugin contract. Test payloads and icons were copied from the checksum-verified public v0.3.8 package. |
| `native-integration/nc1/crates/io` | Standalone bounded Rust NC1 reader used by the plugin. Its checked-in fixture has analytic dimensions. |
| `converter/core` | Rust STEP/DXF to DSTV core. It includes a writer port derived from the author's earlier FusionDSTV work, later analytic geometry checks, and documented compatibility modes. The snapshot retains that provenance. |
| `converter/core/src/i_sections.json` | SteelInfo Australian UB and UC dimension records. The data terms permit inclusion in software. This data retains its [SteelInfo source terms](https://steelinfo.au/terms/). |
| `native/solidcraft` | Geometry and kernel dependencies from SolidCraft v0.23.0 at `7770f8982de8bf00cabfe421b7f563b34c7af90f`, with local changes in `crates/kernel/src/body.rs`, `lib.rs` and `section_curves.rs`. The copied vendor files match the pinned checkout. The staged workspace manifest lists the two required crates. Dependency notices remain in this directory. [SolidCraft source](https://github.com/tangency-labs/solidcraft/tree/v0.23.0) |

The bundle includes synthetic examples and the files required to build and package the plugin.

The SolidCraft-derived portions, including the WIT interface in `converter/plugin/wit`, retain SolidCraft's MIT OR Apache-2.0 terms. Individual vendored crates carry their own licences. The original SolidCraft and binding notices are under `native/solidcraft` and `converter/plugin/package/notices` in this source package and under `notices` in the built plugin ZIP.

This plugin repository and the official SolidCraft project have separate contribution rules. Submitting code to SolidCraft upstream would also require meeting its independence requirements. [SolidCraft contribution guide](https://github.com/tangency-labs/solidcraft/blob/main/CONTRIBUTING.md#rules-that-arent-negotiable)
