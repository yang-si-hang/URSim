# Socket asset

The source files are stored in [table30-assets `Assets/socket`](http://gitlab.mp/wei.bai/table30-assets/-/tree/main/Assets/socket?ref_type=heads). The user confirms this is their own constructed asset and authorizes its use in this project; the link records the source location. This repository pins a project-derived socket version. The cover mesh scaling/normals and the matching visual offsets described below are intentional parts of this version. Its source version is not represented as unchanged data. The current collision-corrected asset is locked by [SHA256SUMS](SHA256SUMS). The earlier preview baseline was retired after the collision correction.

No separate third-party asset license is required for this user-created model's use in this project. In the derived `socket.xml`, the root body is named `socket` to match this repository's asset registry. The visual and collision representations of the three bottom foot pads are excluded from the runtime model. Their original `V_suction_cup.obj` file is retained unchanged in the asset directory but has no runtime reference. The switch starts at its positive travel limit; the assembly is fixed in place, and its rocker switch is the only articulated part.

## Rear panel detail

`V_socket_main_black` is a separate visual mesh with its own black material assignment. Its mesh bounds span 5 mm along the local Y axis, so the modeled thickness of this rear detail is 5 mm. This is the thickness represented in the asset mesh, not a verified manufacturer specification.

## Cover dimensions

`assets/V_socket_cover.obj` has its local Y extent scaled from 50 mm to 35 mm (scale factor 0.7) at the user's request. Vertex normals were adjusted for the nonuniform scale.

## Visual fit

After the cover scaling, the cover and main-shell visual meshes had a 7.5196 mm gap along Y. In `socket.xml`, `V_socket_main`, its separate black-material overlay, and the rocker switch body are shifted 7.52 mm toward +Y. This closes the measured gap while keeping the details aligned.

## Collision geometry

`C_socket_main_000`–`C_socket_main_003` form the fixed front-shell ring beside the rocker opening. Their Y center and 9 mm thickness match the `V_socket_main` shell mesh bounds; each box keeps its existing X/Z extents. This leaves the rocker face exposed beyond the fixed-shell collision boundary. `C_socket_main_004` retains the rear-body collision envelope. `C_socket_switch` remains sized to the rocker and follows the articulated switch body. The adjustment is limited to this project-derived socket description; source visual meshes are unchanged.

## Runtime mesh files

The MotrixSim viewer command loads `socket.xml` and its four referenced visual meshes: `assets/V_socket_cover.obj`, `assets/V_socket_main.obj`, `assets/V_socket_main_black.obj`, and `assets/V_socket_switch.obj`. `V_suction_cup.obj` and the three `V_socket_nut_*.obj` files remain on disk but are not referenced by the runtime description.

## Frozen accepted version

The corrected project-derived asset is protected by [`SHA256SUMS`](SHA256SUMS), which covers every other file in this directory, including this README. Light switch scene loading and `check/check_quality.sh` verify both file contents and the exact file set; any drift fails closed. To review the accepted snapshot, run `uv run --no-sync python -m check.verify_socket_asset`. Do not regenerate or update the manifest as part of normal runtime or automated code changes. A deliberate asset revision requires the design/plan workflow, review of collision-to-visual fit, refreshed simulation evidence, and an explicit new checksum baseline.
