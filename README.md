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

Picking is handled by the vendor-neutral **pick stack v0.2.0** — detection →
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
| `object_detect_for_arm` | [syswonder/service-object-detect-for-arm-rbnx](https://github.com/syswonder/service-object-detect-for-arm-rbnx) | Detection service (`v0.2.0`): calibrated frame → open-vocabulary bbox |
| `grasp_planning` | [syswonder/service-grasp-planning-rbnx](https://github.com/syswonder/service-grasp-planning-rbnx) | Grasp/place planning (`v0.2.0`) from observation, detection, calibration and profile |
| `arm_manipulation` | [syswonder/service-arm-manipulation-rbnx](https://github.com/syswonder/service-arm-manipulation-rbnx) | Arm motion service (`v0.2.0`) over the standard arm contracts |
| `pick` | [syswonder/skill-pick-rbnx](https://github.com/syswonder/skill-pick-rbnx) | Skill (`v0.2.0`): `robonix/skill/pick/{pick,place,home,status,cancel,destinations}` |


On the deploy machine a gitignored `robonix_manifest.local.yaml` (same
content, `path:` instead of `url:` for packages with sibling checkouts)
makes `build.sh` / `start.sh` build and boot local sources directly — no
GitHub fetch, unpushed edits take effect.

## Pick stack

The `pick` skill orchestrates one asynchronous operation through these
contracts:

1. **detect** — `object_detect_for_arm` resolves the camera provider and
   captures a full-resolution `robonix/primitive/camera/calibrated_snapshot`
   frame, then runs the configured backend (`vlm`: open vocabulary, image
   sent to `VLM_BASE_URL`). This deploy disables depth and uses the planar
   2D path, so detection needs no `rgbd` calibration.
2. **plan** — `grasp_planning` combines the observation, detection,
   `config/grasp/calibration.json` and the `tabletop` profile into TCP grasp
   candidates (approach / grasp / retreat).
3. **move** — `arm_manipulation` drives `jaka_arm` through
   `native_move_pose` / `native_move_joints` / `move_to_named` and verifies
   endpoint arrival against measured feedback.
4. **grip** — the skill calls `robonix/primitive/gripper/grip` / `open` and
   reads `gripper/state_snapshot` for the grasp verdict
   (`gripper_feedback_transport: snapshot`), avoiding a ROS message
   dependency in the skill process.

Deployment switches (in `skill: name: pick`): `auto_place: false`,
`auto_home: false`, `auto_enable_arm: false`,
`default_place_destination: 白纸`, `end_effector_provider_id: jaka_arm`
(one provider serves both arm and gripper contracts).

Invoke through Pilot, which plans the skill call:

```bash
rbnx ask '抓西红柿'
```

or call `robonix/skill/pick/pick` directly from any MCP client with
`{"object_description": "...", "request_id": "<new UUID>"}`. Use
`robonix/skill/pick/destinations` to list configured place locations and
aliases before asking for a non-default destination.

### Deployment configuration

| file | contents |
|---|---|
| `config/manipulation/workcell.yaml` | `frame_id: base`, calibration / ready-pose / place-location paths, named poses, workspace bounds, `maximum_speed_scale: 0.2`, `motion_timeout_s: 120`, tolerances |
| `config/manipulation/grasp_profiles.yaml` | `tabletop` profile: `strategy: planar_top`, vertical approach, `approach_height_m: 0.06`, speed scale 0.2, `jaw_axis_offset_deg: -90`, gripper tolerance 5 mm, max calibration error 10 mm |
| `config/grasp/calibration.json` | `jaka-planar-handeye-v1`: `pixel_to_xy` (3×3, **mm**), `camera_key`, `z_mm`, orientation, valid pixel polygon, `max_error_mm` |
| `config/grasp/ready_pose.json` | `home`/`observe` pose: all-zero joints, TCP `[0, -6, 767.5] mm` |
| `config/grasp/place_locations.json` | Named release locations (`白纸`: `[-150, 180] mm`, 10 mm release height) |

The `calibrated_camera_key` in the camera manifest block must equal
`camera_key` in `calibration.json`; the manifest's `undistort_k` /
`undistort_d` must be the same K/D the planar matrix was solved with. The
pick stack *rejects* a calibration image mode it cannot reproduce rather
than silently using different pixels.

## Calibration

`config/grasp/calibration.json` is measured on site with the in-tree bench
under `tools/calibration/` — a cv2-GUI tool (served as a browser page on
headless machines) for this JAKA Mini + Gemini 336L pair. The arm side
reuses the arm primitive's `JakaDriver` (probed from the sibling checkout or
`rbnx-boot/cache/`), so the tool ships no jkrc/gripper code and no SDK
binaries; the intrinsics (`camera_matrix` / `dist_coeffs`) are supplied by
the operator as `tools/calibration/intrinsics-data/*.npy` (gitignored),
rebuilt from the manifest's K/D after a camera change.

Run it with robonix **stopped** (the camera and the controller are
single-owner), workspace clear, estop at hand:

```bash
bash tools/calibration/setup_venv.sh
cd tools/calibration && .venv/bin/python calibrate_handeye_2d.py            # default: calibrate
cd tools/calibration && .venv/bin/python calibrate_handeye_2d.py --mode test
```

The tool prints the fitted 3×3 matrix as ready-to-paste YAML rows. The
deployment stores it in `config/grasp/calibration.json` as `pixel_to_xy`
in **millimetres** (scale the tool's metre matrix by 1000) together with
`camera_key`, `z_mm` and the tool orientation; keep `calibrated_camera_key`
and `undistort_k` / `undistort_d` in `robonix_manifest.yaml` in sync. The
matrix is only valid at 1280×720 on undistorted frames — the tool pins the
stream and warns loudly on any fallback. `desktop_height` / `z_mm` is
measured by hand, not produced by the tool. Full flow and gotchas:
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
  sourced from `.vlmkey` by `start.sh`; the non-secret AppID/region/voice are
  in the manifest. The manifest's `env.SPEECH_BACKEND` is `tencent` while
  the speech service block still says `speech_backend: mock` — confirm which
  one the service honors before relying on voice.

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
  `VLM_API_KEY` / `VLM_MODEL` (Pilot + detection), optional Tencent speech
  keys and `YOLO_MODEL_PATH`.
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

**Safety gate.** The committed manifest currently has
`jaka_arm.config.motion_enabled: true` (operator-enabled 2026-09-24, demo
branch). While it is `false`, all motion commands — topics, `native_move_*`,
and gripper `grip`/`open` — are rejected; only feedback and metadata are
available. Boot read-only first, verify feedback and estop, then enable (see
the arm primitive's `config.spec`). `move_timeout_s: 70` keeps the slow
0.2-scaled moves under the arm service's 75 s client timeout;
`shutdown_home_joints` opens the gripper and parks the arm on teardown.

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
