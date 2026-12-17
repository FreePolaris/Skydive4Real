# Components and provenance

Skydive4Real is an independent project. No project-wide license has been selected. The notices below cover their respective components. Review the driver and model rights before public distribution.

## Files in this repository

| Files | Origin and scope |
| --- | --- |
| [UR5e collision and visual meshes](models/ur5e/meshes) | All 14 files match the [Universal Robots UR5e meshes](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/d2d53bb3dd80ff343852c01464474fd2aee18453/meshes/ur5e) at commit `d2d53bb`. See the [upstream license notes](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/d2d53bb3dd80ff343852c01464474fd2aee18453/README.md#license) and the [included BSD-3-Clause notice](models/ur5e/meshes/LICENSE). |
| [UR5e assembly and fingers](models/ur5e) | The URDF and estimated finger meshes come from `WorldBot/assets/ur5e_live`. Mesh paths are relative. The preview contains joint and link names, joint positions and link poses from a reference frame. The mesh license above does not establish the terms for the assembly, fingers or preview. |
| [Hardware adapters](drivers) | Four files were adapted from `RoboLOOP_1_linux/runtime/integrations/ur5e_workbench`. See the [original file hashes](drivers/SOURCE.sha256) and [integration notes](drivers/README.md). Distribution terms for these adaptations still need confirmation. |
| [Console demonstration](docs/assets/ur5e-sim.gif) | Captured locally from the UR5e simulator with scripted browser clicks. The two camera views are rendered from the simulation. |

## Dependencies installed separately

- [Freefall v0.4.2](https://github.com/colonelpanic8/freefall/tree/v0.4.2) provides the optional Linux desktop client. [MIT license](https://github.com/colonelpanic8/freefall/blob/v0.4.2/LICENSE), copyright 2026 Ivan Malison. The [installer](scripts/freefall-runtime.sh) checks the archive and extracted binaries and keeps the upstream license alongside them.
- [skydive-in-robotics](https://github.com/619lyz/skydive-in-robotics/tree/1922f532b2a61caf34e44682e7cc1214b6f3741d) provides the Panda demonstration and web rendering dependencies. [MIT license](https://github.com/619lyz/skydive-in-robotics/blob/1922f532b2a61caf34e44682e7cc1214b6f3741d/LICENSE), copyright 2026 619lyz. Its [asset and library notices](https://github.com/619lyz/skydive-in-robotics/tree/1922f532b2a61caf34e44682e7cc1214b6f3741d/web/licenses) apply separately.
- The [Python lockfile](requirements.lock) and [browser test lockfile](scripts/browser/package-lock.json) list additional dependencies. Each package retains its own license.
