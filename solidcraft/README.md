# neck_diff rev7 (24T:20T, m0.8, CD 17.6) — SolidCraft assembly

Built with SolidCraft 0.49.1 (official GitHub release, SHA256 verified). Also opens and solves in 0.54.0 with identical joint values.

## Open
SolidCraft desktop → File → Open → `neck_diff_rev7.sc`. On open, the imported STEP geometry rebuilds (about 3–4 s, shown as a "model cache" note).
Saved view: `neck_iso`. Motion study: `sweep` (neutral → pitch+30 → +yaw45 → yaw45 → pitch−30/yaw−45 → neutral).

## Drive it (important)
Change the **parameters** `servo_R` and `servo_L` (deg, marked as favorites). Everything follows:
- thetaR = −servo_R·20/24, thetaL = +servo_L·20/24 (input bevels, about +X)
- pitch = (thetaR+thetaL)/2  (+ = head top tilts backward, toward −Y)
- yaw   = (thetaL−thetaR)/2  (+ = CCW seen from above)
- Inverse: servo_R = −1.2·(pitch − yaw), servo_L = 1.2·(pitch + yaw)

Do **not** use "Drive joint" on pitch/yaw/servo_gear joints. It replaces the expression, which breaks the differential coupling. If you do, use Undo.

| pose | servo_R | servo_L |
|---|---|---|
| neutral | 0 | 0 |
| pitch +30 | −36 | 36 |
| yaw +45 | 54 | 54 |
| pitch +30, yaw +45 | 18 | 90 |
| pitch −30, yaw −45 | −18 | −90 |

Limits: servo gears ±150° (SCS0009); pitch ±50° (rev7 clearance limit; ±55° touches output gear vs base, 0.09 mm³).

## Joints
frame (grounded: base, axle, caps) · servo_R/L rigid · servo_gear_R/L revolute (servo axes) · input_R/L revolute on axle, driven by joint.gear links (−20/24, +20/24) · pitch: frame→carrier revolute (+X) · yaw: carrier→head revolute (+Z).
SolidCraft motion links cannot express the differential: with two links into one joint, only the most recently moved driver applies. So pitch and yaw use parameter expressions. The gear links (servo→input) are real links.

## Files
- `neck_diff_rev7.sc`: the assembly
- `build_neck_sc.py`, `neck_rev7_build_full.json`: reproducible build (`solidcraft-cli run neck_rev7_build_full.json --script-relative --save neck_diff_rev7.sc`); `export_parts_rev7.py` → `parts_rev7/*.step`
- `poses/`: pose scripts plus clearance results (0 overlaps in all 5 poses)
- `renders/`: pose images and contact sheet; `anim/neck_sweep.gif` and `.mp4`
- `export/urdf/neck_diff_rev7.urdf`: URDF definition. The URDF STL meshes and `export/neck_diff_rev7_solidcraft.step` are not stored here (size / duplicate). Regenerate before using the URDF, from `solidcraft/`: `mkdir -p export/urdf && solidcraft-cli run export_cmds.json --in neck_diff_rev7.sc --script-relative`. input_R/L are mimic joints of the servo gears. pitch/yaw are independent joints, because URDF mimic cannot express (a+b)/2. Effort and velocity are set for the servo gears only (0.226 N·m, 10.47 rad/s); the other joints use defaults. Collision meshes are full-resolution and heavy (servo ≈ 19 MB STL), so decimate them before simulation.
