> [!IMPORTANT]
> **Archived / Migrated to Monorepo**: This repository has been migrated into [`syswonder/robonix`](https://github.com/syswonder/robonix/tree/dev) (`dev` branch) and is frozen for archival. All future development, bug fixes, and issues are tracked in the monorepo.
>
> - **New location**: [`robots/jaka-mini-tg9801/`](https://github.com/syswonder/robonix/tree/dev/robots/jaka-mini-tg9801/)
> - **Merged PR(s)**: [#465](https://github.com/syswonder/robonix/pull/465) (`ac1d5cfdf1`, robot migration), [#489](https://github.com/syswonder/robonix/pull/489) (`a7567d4c94`, Robonix Hub meshes URL)
> - **Last standalone version**: `main` @ `8226fefa00`
>
> **How to switch**:
> ```bash
> git clone -b dev https://github.com/syswonder/robonix.git
> cd robonix
> export ROBONIX_SOURCE_PATH="$(pwd -P)"
> # Download URDF meshes from Robonix Hub
> bash "robots/jaka-mini-tg9801/scripts/fetch_meshes.sh"
> rbnx build -f "$ROBONIX_SOURCE_PATH/robots/jaka-mini-tg9801/robonix_manifest.yaml"
> ```

# robot-jaka-mini_with_tg9801_gripper — JAKA Mini Robonix deployment

Robonix deployment for the fixed-base **JAKA Mini** 6-DOF arm with a
**TG-9801** adaptive gripper (end RS485), an overhead **Orbbec Gemini 336L**
RGBD camera, and a USB audio path. The arm and gripper are driven by the
[primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx](https://github.com/syswonder/primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx)
package over TCP to the controller (jkrc SDK); it serves the
`robonix/primitive/arm/*` contracts, the standard
`robonix/primitive/gripper/*` contracts (`state`, `info`, `grip`, `open`),
and the pick-stack MCP contracts. `gripper_joint` in `joint_states` stays as
the compatibility view the URDF consumes.

Picking is handled by the vendor-neutral **pick stack** — detection →
grasp planning → arm manipulation, orchestrated by the `pick` skill. The
skill reaches the arm, gripper and camera only through standard Atlas
contracts, so it contains no JAKA code.

![JAKA Mini 6-DOF arm with the TG-9801 gripper](assets/robot.jpg)

## Hardware & platform

| item | value |
|---|---|
| arm | JAKA Mini, controller at `10.5.5.100` (config `jaka_arm.ip`) |
| gripper | TG-9801, RS485 via controller end channel |
| camera | Orbbec Gemini 336L (USB `2bc5:0807`), overhead/fixed — 1280×720 MJPG, depth disabled in this deploy |
| audio | USB UGREEN CM564 (ALSA card 0), 16 kHz over `plughw` in both directions |
| platform | Jetson Orin, JetPack 6 (aarch64), ROS 2 Humble + `rmw_zenoh_cpp`, docker-free |
| base | fixed (no mobile base, no navigation) |

## Packages

The committed manifest references packages by `url:` + `branch:` (fetched
into `rbnx-boot/cache/` at boot); the speech service comes from the Robonix
source tree via `path:`.

| component | repo | role |
|---|---|---|
| `jaka_arm` | [syswonder/primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx](https://github.com/syswonder/primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx) | Arm + gripper primitive: `robonix/primitive/arm/*`, `robonix/primitive/gripper/*`, and the pick-stack arm MCP contracts |
| `orbbec_camera` | [syswonder/primitive-orbbec-camera-rbnx](https://github.com/syswonder/primitive-orbbec-camera-rbnx) | Camera primitive: `camera/{rgb,depth,camera_info}`, preview `snapshot`/`depth_snapshot`, and full-resolution `calibrated_snapshot` |
| `object_detect_for_arm` | [syswonder/service-object-detect-for-arm-rbnx](https://github.com/syswonder/service-object-detect-for-arm-rbnx) | Detection service (`main`): calibrated frame → open-vocabulary bbox |
| `grasp_planning` | [syswonder/service-grasp-planning-rbnx](https://github.com/syswonder/service-grasp-planning-rbnx) | Grasp/place planning (`main`) from observation, detection, calibration and profile |
| `arm_manipulation` | [syswonder/service-arm-manipulation-rbnx](https://github.com/syswonder/service-arm-manipulation-rbnx) | Arm motion service (`main`) over the standard arm contracts |
| `pick` | [syswonder/skill-pick-rbnx](https://github.com/syswonder/skill-pick-rbnx) | Skill (`main`): `robonix/skill/pick/{pick,place,home,status,cancel,destinations}` |


On the deploy machine a gitignored `robonix_manifest.local.yaml` (same
content, `path:` instead of `url:` for packages with sibling checkouts)
makes `build.sh` / `start.sh` build and boot local sources directly — no
GitHub fetch, unpushed edits take effect.

> **Primitive dependencies.** The pick-stack arm contracts
> (`arm/state_snapshot`, `native_move_*`, `gripper/state_snapshot`) and the
> calibrated-camera interface (`calibrated_snapshot`, K/D fingerprint) were
> added by primitive PRs #1 in `primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx`
> and `primitive-orbbec-camera-rbnx`. Ensure `rbnx-boot/cache/` (and any local
> `path:` checkouts) are refreshed past those merge commits before booting or
> relying on `detect` / `pick`.
>
> **Pick-stack branches track `main`.** The four pick-stack packages are pinned
> to their `main` branches; `start.sh` uses `--no-update-check` and the pre-boot
> freshness check only reports. Run `rbnx update` (needs network) to refresh
> the cache after upstream changes.

## Pick stack

The `pick` skill orchestrates one asynchronous operation through these
contracts:

1. **detect** — `object_detect_for_arm` resolves the camera provider and
   captures a full-resolution calibrated frame through
   `robonix/primitive/camera/capture` (`camera_protocol: standard`), then runs
   the configured backend (`vlm`: open vocabulary, image sent to
   `DETECT_VLM_BASE_URL`). This deploy disables depth and uses the planar
   2D path, so detection needs no `rgbd` calibration.
2. **plan** — `grasp_planning` combines the observation, detection,
   `config/grasp/calibration.json` and the `tabletop` profile into TCP grasp
   candidates (approach / grasp / retreat).
3. **move** — `arm_manipulation` (`move_to_pose` / `move_to_joints` /
   `move_to_named`) drives `jaka_arm`'s `native_move_*` contracts and verifies
   arrival from measured `state_snapshot`.
4. **grip** — the skill calls `robonix/primitive/gripper/grip` / `open` and
   reads `robonix/primitive/gripper/get_state` over gRPC
   (`gripper_feedback_transport: grpc`) for the grasp verdict, avoiding a
   ROS message dependency in the skill process.

Execution policy lives under `profiles.<id>.execution` in
`config/manipulation/grasp_profiles.yaml`: `auto_place: false`,
`auto_enable_arm: false`, `arm_enable_timeout_s: 10.0` and
`default_place_destination: 白纸` (inactive while `auto_place` is false).
`end_effector_provider_id: jaka_arm` remains in `skill: name: pick` (one
provider serves both arm and gripper contracts). Calling `home` while holding
an object is rejected; place the object first.

Invoke through Pilot, which plans the skill call:

```bash
rbnx ask '抓西红柿'
```

or call `robonix/skill/pick/pick` directly from any MCP client with
`{"object_description": "...", "request_id": "<new UUID>"}`. Use
`robonix/skill/pick/destinations` to list configured place locations and
aliases before asking for a non-default destination.

Placement currently supports configured named destinations
(`place_locations.json`, default `白纸`) and explicit `pose_json`. Free-text
visual placement would require a `placement.release_offset_m` in the grasp
profile and is not configured in this deployment.

### Deployment configuration

| file | contents |
|---|---|
| `config/manipulation/workcell.yaml` | `frame_id: base`, calibration / ready-pose / place-location paths, named poses, workspace bounds, `maximum_speed_scale: 0.8`, `motion_timeout_s: 120`, tolerances |
| `config/manipulation/grasp_profiles.yaml` | `tabletop` profile: `strategy: planar_top`, vertical approach, `approach_height_m: 0.06`, `retreat_distance_m: 0.11`, speed scale 0.8, `jaw_axis_offset_deg: -90`, gripper tolerance 5 mm, max calibration error 10 mm |
| `config/grasp/calibration.json` | `jaka-planar-handeye-v1`: `pixel_to_xy` (3×3, **mm**), `camera_key`, `z_mm`, orientation, valid pixel polygon, `max_error_mm` |
| `config/grasp/ready_pose.json` | `home`/`observe` pose: all-zero joints, TCP `[0, -6, 767.5] mm` |
| `config/grasp/place_locations.json` | Named release locations (`白纸`: `[-150, 180] mm`, 60 mm release height) |

The workcell `workspace_m` gates all motion and its y-min is `-0.05` m so the
home/observe TCP at y = `-0.006` m stays inside it. The calibrated pick area is
narrower — x[-0.20, 0.20], y ≈ 0.12–0.40 m at z = 125 mm — and is gated by
`valid_pixel_polygon` in `calibration.json` (a conservative approximation of
the inverse-homography image of that rectangle, slightly inset at two corners).

The camera primitive derives its `camera_key` from the actual device (serial,
intrinsics, resolution, format, processing) at activation and compares it with
the manifest's `expected_camera_key`; a mismatch fails activation. That value
must equal `camera_key` in `calibration.json`, and the frame carries the actual
K/D/metadata back to consumers. The pick stack *rejects* a calibration image
mode it cannot reproduce rather than silently using different pixels.

## Calibration

`config/grasp/calibration.json` is measured on site with the in-tree bench
under `tools/calibration/` — a cv2-GUI tool (served as a browser page on
headless machines) for this JAKA Mini + Gemini 336L pair. The arm side
reuses the arm primitive's `JakaDriver` (probed from the sibling checkout or
`rbnx-boot/cache/`), so the tool ships no jkrc/gripper code and no SDK
binaries; the intrinsics (`camera_matrix` / `dist_coeffs`) are supplied by
the operator as `tools/calibration/intrinsics-data/*.npy` (gitignored),
rebuilt from `calibration.json`'s `camera.K/D` after a camera change.
`dist_coeffs.npy` may hold 5 or 8 coefficients; the deployment JSON keeps 8
(`k1, k2, p1, p2, k3, 0, 0, 0`).

Run it with robonix **stopped** (the camera and the controller are
single-owner), workspace clear, estop at hand:

```bash
bash tools/calibration/setup_venv.sh
cd tools/calibration && .venv/bin/python calibrate_handeye_2d.py            # default: calibrate
cd tools/calibration && .venv/bin/python calibrate_handeye_2d.py --mode test
```

Then convert the `.npy` artifacts into the deployment JSON:

```bash
cd tools/calibration && .venv/bin/python export_calibration.py
```

The converter reads `artifacts/2d_homography.npy` (metres), writes
`pixel_to_xy` in **millimetres** (`diag(1000,1000,1) @ H`), copies K/D from
`intrinsics-data/` (normalizing D to 8 coefficients), reads `z_mm` from
`tools/calibration/config.yaml`'s `default_desktop_height`, and recomputes
`max_error_mm` from the matching image/robot point artifacts (inlier RANSAC
error, same as the calibration tool). `accepted` is set from that error
against `--max-error-mm` (default 10 mm, matching the tabletop profile), and
is cleared when the error cannot be recomputed. Orientation metadata is
preserved; `valid_pixel_polygon` is remapped through the old/new homographies
when the matrix changes. `camera_key` is only preserved while K/D are
unchanged: after a camera or intrinsics change pass `--camera-key <sha256>`
(the actual fingerprint printed by the camera activation error) and update
`expected_camera_key` in the manifest (the converter warns if they differ);
`--image-size WIDTH HEIGHT` updates the resolution metadata. The matrix is
only valid at 1280×720 on
undistorted frames — the tool pins the stream and warns loudly on any
fallback; the camera primitive in `robonix_manifest.yaml` pins the same image
mode through `expected_camera_key` (which must equal this file's
`camera_key`). Full flow and gotchas:
`tools/calibration/README.md` (Chinese).

## Voice

The voice loop is `mic → asr_stream → voiceprint (absent → degraded) →
pilot → tts`, driven by Liaison (`system.liaison`):

- `audio_driver` binds the robot's USB codec at 16 kHz (`plughw:CARD=Audio,DEV=0`)
  for both capture and playback; `speaker_sample_rate` is pinned to 16 kHz so
  TTS is not played 1.5× fast.
- `audio_client_bridge` optionally exposes the operator PC's mic/speaker
  through the same contracts. It uses `transport: reverse` (robot listens on
  `0.0.0.0:60002`, the client dials out) and has **no TLS/auth** — keep it on
  a trusted LAN or Tailscale.
- `speech` provides ASR/TTS. Credentials live only in the environment
  (`TENCENTCLOUD_SECRET_ID` / `TENCENTCLOUD_SECRET_KEY`, `TENCENT_ASR_APPID`),
  sourced from `.vlmkey` by `start.sh`; the manifest forwards
  `TENCENT_ASR_APPID` and pins the region/voice. Both `env.SPEECH_BACKEND` and
  the service's `speech_backend` are `tencent`; missing credentials leave
  ASR/TTS unavailable (the speech log names the missing variable).

## Estop recovery

After the emergency stop is released (pendant knob pulled up; the controller
is usually powered off), `tools/jaka_estop_recover.py` resets it over raw
jkrc: clear error → power on → enable → confirmation → slow move to Home
(all-zeros) → disable and power off. It reuses the calibration bench's
plumbing (arm package probe, `arm_port` from `tools/calibration/config.yaml`,
the Python 3.10 venv) and bypasses the runtime's `motion_enabled` gate — run
it with robonix **stopped**:

```bash
tools/calibration/.venv/bin/python tools/jaka_estop_recover.py
```

## URDF

`urdf/robot.urdf` is the JAKA app export of the real JAKA Mini
(with `meshes/`). It is consumed by Soma (`urdf.path` in `soma.yaml`),
which serves the raw XML to `robot_description` via `get_urdf`.

The export was post-processed for this deployment: the 6 arm joints were
renamed `link_002_joint..link_007_joint` → `joint_1..joint_6` so
`robot_state_publisher` matches the `joint_states` names published by the
`jaka_arm` provider. The bare two-finger model was replaced on 2026-11-03 by
the flange + drive disc + connecting rods + jaws chain (`gripper_flange` …
`gripper_finger_r`): `gripper_joint` is now a real URDF joint and the second
jaw follows it through `<mimic>`. The provider publishes the **two-finger
gap** (full stroke 0.098 m) on `gripper_joint`; the URDF limit is per-finger
travel (0.049 m), so a viewer shows twice the finger travel unless it halves
the value. Re-apply both changes if the URDF is re-exported from the JAKA app
(see the note in `soma.yaml`).

## Prerequisites

- Robonix tooling: `make install` from a cloned `syswonder/robonix` checkout,
  then `rbnx setup <robonix source dir>` (`ROBONIX_SOURCE_PATH` must point at
  it for the in-tree `speech` service).
- One-time host setup (installs `robot_state_publisher` + nav/sensor msgs and
  the systemd-owned Zenoh router):

  ```bash
  sudo bash setup-native-boot.sh
  ```

  The ROS 2 runtime also needs `ros-humble-rclpy` and
  `ros-humble-rmw-zenoh-cpp`; install them if missing:

  ```bash
  sudo apt install ros-humble-rclpy ros-humble-rmw-zenoh-cpp
  ```

- Camera C++ build deps (native Orbbec driver) — once per machine, needs sudo:
  `bash ../primitive-orbbec-camera-rbnx/scripts/install_deps.sh`
- Secrets in `.vlmkey` (copy `.vlmkey.example`): `VLM_BASE_URL` /
  `VLM_API_KEY` / `VLM_MODEL` for Pilot; `DETECT_VLM_BASE_URL` /
  `DETECT_VLM_API_KEY` / `DETECT_VLM_MODEL` for object detection; optional
  Tencent speech keys.
- First-time build: `bash build.sh` (the boot-time inline-build fallback does
  not prepare the codegen interpreter).

## Build

```bash
bash build.sh
```

`build.sh` prepares the deployment venv (grpcio 1.80.0 / protobuf 6.33.6 /
grpcio-tools 1.76.0, `--system-site-packages` so system `rclpy` is visible),
exports `RBNX_CODEGEN_PYTHON` so package codegen uses that interpreter, and
builds every package in the local manifest (or the committed one) with
`--no-update-check`, so builds stay offline.

> **Camera build note (native):** the Orbbec driver colcon-builds the
> vendored `OrbbecSDK_ROS2`, which needs ROS 2 C++ deps (`rclcpp`,
> `image_transport`, `cv_bridge`, `camera_info_manager`, `tf2_ros`, …) absent
> from this Jetson's minimal `/opt/ros/humble`. Install them once with the
> `install_deps.sh` command above; the camera build fails fast with that
> pointer. The arm-only stack builds without them.

## Boot

```bash
# standard entry — sources .vlmkey, owns the Zenoh router, boots the local or
# committed manifest
bash start.sh

# bare boot (requires .vlmkey vars in the shell and a running Zenoh router)
rbnx boot

# offline / pinned cache: skip the pre-boot per-package `git fetch`
rbnx boot --no-update-check
```

The manifest's `env:` block sets `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION:
rmw_zenoh_cpp`, and the deployment venv on `PATH`. Boot from this directory:
`${PWD}` is expanded by `rbnx boot`.

**Safety gate.** The committed manifest has
`jaka_arm.config.motion_enabled: true`, enabled 2026-12-17 for live pick
after confirming the cell was clear and the arm stationary. While it is
`false`, all motion commands — topics, `native_move_*`, and gripper
`grip`/`open` — are rejected; only feedback and metadata are available. For
read-only bring-up or after moving the cell, set it to `false`, boot to
verify feedback and estop, then re-enable (see the arm primitive's
`config.spec`). `move_timeout_s: 70` keeps moves under the arm service's
75 s client timeout; `shutdown_home_joints` opens the gripper and parks the
arm on teardown.

The pre-boot freshness check only *reports*; it never pulls. When it marks a
package behind, run `rbnx update` (needs network) before booting.

## Acceptance record

| stage | command | expected |
|---|---|---|
| static | `bash build.sh` | all packages built; codegen uses the deploy venv interpreter |
| unit | `cd ../primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx && .venv/bin/python -m unittest jaka_arm.tests.test_driver jaka_arm.tests.test_gripper jaka_arm.tests.test_gripper_contract` | all tests pass |
| read-only arm | `motion_enabled: false`, `bash start.sh` | `joint_states`/`end_pose` stream; `gripper_joint` open/unknown sane (~0.3 Hz refresh) |
| single joint | `motion_enabled: true`, publish a small delta on `/jaka/joint_command` | joints follow, limits hold, estop works |
| gripper | `ros2 service call /jaka/gripper/info gripper/srv/GetGripperInfo`; `grip` + `open`; MCP `gripper/state_snapshot` | info reports 0-0.098 m, no effort; grip/open dispatch; state shows holding/not-holding |
| camera | `bash start.sh`, `rbnx caps -v` | `orbbec_camera` ACTIVE; `camera/rgb` 1280×720; `calibrated_snapshot` returns full-resolution JPEG + `camera_key` |
| detection | `robonix/service/perception/object_detect_for_arm/detect` with a VLM description | bbox in the calibrated image, fresh frame |
| pick (dry) | `motion_enabled: false`, ask Pilot to pick a visible object | detect + plan resolve; motion refuses with the `motion_enabled` hint |
| pick (live) | `motion_enabled: true`, calibrated | arm descends on the detected object, closes, lifts; `gripper/state_snapshot` reports holding |
| voice | `bash start.sh`, talk to Liaison (`rbnx chat`) | ASR → Pilot → TTS round trip; voiceprint absent degrades cleanly |
| shutdown | Ctrl-C | gripper opens, arm returns to `shutdown_home_joints` (all-zeros), motion stops, arm powered off, logs clean |

Fill in the robot revision, Robonix commit (`git -C <robonix> rev-parse HEAD`)
and measured gripper open reading here after acceptance.
