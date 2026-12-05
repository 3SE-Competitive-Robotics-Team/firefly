# Repository license references

Full license texts, copyright notices and upstream provenance are collected under
this directory. [File-level notices](source-notices.md) map source files to their
applicable declarations; package SPDX expressions remain in their Cargo manifests.
Source distributions include this directory and the repository README.

| Package or component | License metadata | License text |
| -- | -- | -- |
| `apps/firefly/rootslam` | BSD-3-Clause | [RootSLAM](apps/rootslam/LICENSE) |
| ZipDepth ONNX and A733 models | MIT | [license](apps/zipdepth/LICENSE), [upstream checkpoint](https://github.com/fabiotosi92/ZipDepth/tree/91f3fd21e131641f51e8d35736d1958350180e3a/checkpoints) |
| `firefly-basalt` | BSD-3-Clause, MPL-2.0, MIT | [summary](crates/firefly-basalt/LICENSE), [BSD-3-Clause](crates/firefly-basalt/LICENSE-BSD-3-Clause), [MPL-2.0](crates/firefly-basalt/LICENSE-MPL-2.0), [MIT](crates/firefly-basalt/LICENSE-MIT) |
| `firefly-camera-models` | BSD-3-Clause, MIT | [BSD-3-Clause](crates/firefly-camera-models/LICENSE), [Pangolin MIT](crates/firefly-camera-models/LICENSE-MIT-PANGOLIN) |
| `firefly-opengv` | BSD-style license and MPL-2.0 | [OpenGV notice](crates/firefly-opengv/License.txt) |
| `firefly-rootslam-mapping` | BSD-3-Clause, MIT | [BSD-3-Clause](crates/firefly-rootslam-mapping/LICENSE), [MIT](crates/firefly-rootslam-mapping/LICENSE-MIT) |
| `firefly-map` | MIT OR Apache-2.0 for the map core, GPL-3.0-only for the optional `depth` module and its EGO reference | [EGO-Planner-v2](crates/firefly-map/LICENSE-EGO) |
| `firefly-imu-propagation` | BSD-3-Clause | [OKVIS-derived propagation attribution](third-party-notices.md#okvis2-x) |
| Other translated or derived components | Component-specific notices | [Additional license texts and attributions](third-party-notices.md) |
| nusb | MIT OR Apache-2.0 | [MIT](../../vendor/nusb/LICENSE-MIT), [Apache-2.0](../../vendor/nusb/LICENSE-APACHE). Firefly uses the [upstream 0.2.9 source](https://github.com/kevinmehall/nusb/tree/5dfee4c1f82a1fdf019c3b5935ee4cd887908093) with a macOS synchronous bulk IN method in `src/device.rs` and `src/platform/macos_iokit/device.rs`. |

The notice document includes full license texts and component attributions.
