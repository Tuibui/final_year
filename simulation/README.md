# Rack simulation

Open [rack.usdc](rack.usdc) in Isaac Sim and press Play. The scene is self-contained. Select `/World/Overview` for the full assembly, `/World/Hikvision` for the single-image estimate or `/World/Overhead` for the original downward pinhole. The GL-R and GL-V curves under `/World/Beams` have USD guide purpose to keep them out of camera renders. Enable guide display to inspect them.

The 50 s sequence runs at 30 fps. Every 60 frames the probe enters a different bay, holds, withdraws, then moves outside the optical plane. Frames 0–1199 visit the 20 monitored cells row by row. Frames 1200–1499 visit the five rightmost bays from top to bottom. Frame 24 is inside R1C1, 624 inside R3C3, 1164 inside R5C4 and 1224 inside R1C5.

## Run from the repository root

The development workstation uses Isaac Sim 6.3 in the Isaac Lab Python 3.12 environment on Ubuntu 24.04. See [environment notes](../docs/PROJECT_CONTEXT.md#simulation-development-environment). Isaac Lab training is not required. Use a fresh terminal with ROS 2 Jazzy for the system ROS libraries. Keep real drivers off.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
PYTHON="$HOME/IsaacLab/.venv/bin/python"
"$PYTHON" -B simulation/preview.py --gui
# Or render selected frames headlessly under runtime/simulation/
"$PYTHON" -B simulation/preview.py --frame 7 24 624 1164 1224
# Empty-rack view matching the supplied 753 × 423 still
"$PYTHON" -B simulation/preview.py --reference --frame 0
```

To rebuild the USD after edits, run `"$PYTHON" -B simulation/build_scene.py` with SolidCraft CLI on PATH. This replaces `simulation/rack.usdc` from [the GL-VM40HP assembly](../cad/rack_gl_vm40hp.sc) and the motion in [rack.py](rack.py). Save manual stage edits separately. The OBJ, MTL and JSON are temporary exports under `runtime/simulation/`. The builder expects the 154 named parts, compact triangulation and globally indexed OBJ from SolidCraft 0.68.

## Replay through the ROS mapper

Use the same shell setup. Build the isolated overlay once and rebuild after changing the ROS package.

```bash
colcon --log-base runtime/simulation/ros/log build \
  --base-paths main_workspace/src/light_curtain \
  --build-base runtime/simulation/ros/build --install-base runtime/simulation/ros/install \
  --packages-select light_curtain
source runtime/simulation/ros/install/local_setup.bash
python3 -B -m unittest discover -s main_workspace/src/light_curtain/test
"$PYTHON" -B simulation/replay.py
```

[replay.py](replay.py) opens the USD offline and reads the animated hand, its eight ellipsoids and 92 finite segments. Each segment is tested against each ellipsoid after scaling to a unit sphere. The calculation assumes the authored axis-aligned parts and untranslated parent frames outside the moving hand. The expected bay is taken from the script only for scoring and the pick plan. It never selects blocked beams.

The replay runs the installed `ShelfMapperNode` with the project YAML, advances `/clock` and sends healthy `CurtainStatus` samples on `/gl_r/status` and `/gl_v/status`. It checks `/shelf/hands` and `/shelf/pick_status` in one process with ROS discovery disabled. It does not stream from the GUI or require an active ROS bridge. Expect 20 credits on withdrawal and a complete set, then five deliberate unconfirmed-reach errors with no additional credit. The last state is `ERROR` by design. The success criterion is the final `PASS` line. In `runtime/simulation/replay.csv` the bit strings start at raw beam index 0. The target names the scheduled bay even during transit. Use the bits to identify contact.

## Two-arm operator

Open [human.usdc](human.usdc) next to `rack.usdc`. It uses a relative USD sublayer, disables the original probe locally and adds a clothed operator, two independently animated arms and `/World/OperatorView`. Press Play or scrub to a frame below. The operator wears a sky-blue uniform with a white left glove and a black right glove. The video uses separate amber and cyan labels for left and right beam data so both stay legible against the dark background. Select `/World/Hikvision` to check the camera view. The 21-second sequence runs at 30 Hz.

| Hold frame | Time window (s) | Left target | Right target | Scenario |
|---:|---:|---|---|---|
| 40 | 0–3 | R1C2 | — | Left only |
| 130 | 3–6 | — | R2C3 | Right only |
| 220 | 6–9 | R1C2 | R2C3 | Simultaneous |
| 310 | 9–12 | R1C3 | R2C2 | Crossed |
| 400 | 12–15 | R2C2 | R2C3 | Shared row |
| 490 | 15–18 | R1C3 | R2C3 | Left glove obscures the right palm centre |
| 584 | 18–21 | R1C2 | R2C3 | Right starts 300 ms later |

Use the same workstation terminal and isolated Jazzy overlay described above.

```bash
"$PYTHON" -B simulation/human.py
"$PYTHON" -B simulation/test_human.py
"$PYTHON" -B simulation/human_truth.py
"$PYTHON" -B simulation/replay.py --human
"$PYTHON" -B simulation/preview.py --human --gui --frame 310
# Optional headless renders and side-by-side MP4
"$PYTHON" -B simulation/preview.py --human --frame 220 310 490
"$PYTHON" -B simulation/preview.py --sequence
python3 -B simulation/human_video.py
```

- [human.py](human.py) solves the elbow position for fixed 318 mm and 270 mm links. Stance, proportions and open gloves are illustrative. The motion is scripted. There is no object grasp, force simulation, full mesh collision solver or learned policy.
- [human_truth.py](human_truth.py) reads the posed glove ellipsoids from USD, intersects each beam in each part's local coordinates and writes `runtime/simulation/human/ground_truth.csv`. It records joint positions in metres, left/right beam masks, their unions, and counts of hands breaking beams. Targets describe the whole trial. Contact is determined by the masks. Occlusion tests the line from the camera to a palm centre against the opposite glove only. Other obstructions, image boundaries and detector confidence are outside this label.
- The mapper receives only the two aggregate masks and a fixed manual plan. In one-hand mode the first two reaches earn credit and each two-hand trial should trigger a multiple-hands error. `mapper.csv` records its responses. At the hold frames of the simultaneous and crossed trials the two aggregate masks match exactly despite different targets. No camera inference is fed into picking.
- The optional video export reads the two CSVs and alternate frames rendered at 960 × 540. Use **system Python** with Pillow, DejaVu Sans and H.264-enabled OpenCV for the final command. It produces `runtime/simulation/human/operator.mp4` and the unobstructed 960 × 540 camera stream `hikvision_only.mp4` at 15 fps. Video frame n corresponds to CSV frame 2n. Regenerate the CSVs and frames together when changing the motion.

## Vision evaluation

Offline scoring of the deployed hand detector. It reads the model and real stills from `~/tao` and writes only under ignored `runtime/simulation/human/vision/`. Labels never reach the mapper.

```bash
"$PYTHON" -B simulation/vision_labels.py   # Isaac Sim, about one minute once shaders are cached
"$PYTHON" -B simulation/vision_infer.py    # --source mp4, --canvas pad, --model PATH
"$PYTHON" -B simulation/vision_eval.py --overlay 0 220 310 490
"$PYTHON" -B simulation/vision_real.py     # labelled real camera stills
"$PYTHON" -B simulation/test_vision.py
```

Labels are visible instance masks at 960 × 540. Extent `hand` covers fingers and palm, matching the boxes the model draws. Extent `whole` adds wrist and cuff. Full shapes come from projecting the posed parts and agree with isolated renders at IoU 0.94 or better on 21 frames. Hands below 150 visible pixels are ignored. Invalid frames count as unknown, never as zero hands. Regenerate labels whenever the motion or camera changes. See [results](../docs/CLAUDE_HANDOFF.md).

## Fusion policy

`fusion_env.py` generates the five integrated-test scenarios of the thesis on the GPU, using the measured rack, beam and fitted camera geometry. `fusion_train.py` trains a confirm-or-wait policy with the PPO in Isaac Lab (`rsl_rl`) and compares it with the thesis AND rule. It does not step Isaac Sim, since no physics is involved.

```bash
"$PYTHON" -B simulation/test_fusion.py
"$PYTHON" -B simulation/fusion_train.py --wide --seed 0   # about 40 s, writes runtime/simulation/fusion/
```

To watch a full-body operator pick from all 25 openings in random order, one hand at a time, with the detection box, beams and three decisions, run this in a terminal on the workstation desktop. It needs `policy_wide_seed0.pt` and its report from training. `--speed 0.5` is half speed and `--check` prints the decisions without a window. `--hand-only` shows the floating hand instead.

```bash
"$PYTHON" -B simulation/fusion_watch.py
```

The operator scene is prebuilt from seed 0. For a different take, change the seed and rebuild the visible glove boxes (about 90 s):

```bash
"$PYTHON" -B simulation/human_pick.py --seed 1
"$PYTHON" -B simulation/pick_labels.py
```

The seed draws the order, hand, standing spot, stoop or squat, tempo, approach path, wrist roll, grasp and hesitation. The motion is procedural, not motion capture. Boxes come from rendered glove visibility, not from the real hand model.

Sensor delays, dropouts and detector errors are assumed ranges in `Sensors`. The detector is idealised from the true hand position, not run on images. A hard limit refuses confirmation unless both curtains are healthy and the target cell was seen within 0.6 s. Monitoring only.

## Camera reference

The supplied 753 × 423 still replaces the old desktop capture as the reference. The actual frame shows open shelves. The `--reference` option hides the hand, divider panels and their guide rails in the session layer and uses frontal lighting for edge contrast. It writes `reference_overhead_0.png` and `reference_hikvision_0.png` at the reference resolution. Ordinary previews keep all geometry and also write `hikvision_<frame>.png` at 2688 × 1520. The camera fit does not move the mount, curtain beams or hand.

[fit_camera.py](fit_camera.py) holds 37 image samples on the leading edges of the four white shelf boards. It predicts the vertical pixel coordinate at each observed horizontal coordinate. The camera centre, nominal FOVs and centred principal point stay fixed. SciPy fits three effective rotations and one angular distortion term using the OpenCV fisheye projection. This mathematical model approximates the observed curvature. The lens type and physical tilt cannot be inferred uniquely from one image.

To reproduce, run `"$PYTHON" -B simulation/fit_camera.py` to regenerate [hikvision.json](hikvision.json), then rebuild the scene and render both reference views. If the mounting or shelf geometry changes, recheck `LENS`, `HEIGHTS`, the board depth and the sample points against the new reference. Rotation values use OpenCV image axes, in extrinsic xyz order, applied after converting the downward camera to +X right, +Y down, +Z forward. The USD builder converts the pose and authors the Isaac Sim lens distortion schema. Generic USD viewers can ignore that schema.

| Test at 753 × 423 | Mean absolute vertical error | Maximum |
|---|---:|---:|
| Original pinhole | 15.93 px | 30.96 px |
| Fitted, same samples | 0.47 px | 1.28 px |
| Fit three board edges, predict the fourth, repeat four times | 0.78 px | 2.14 px |

These scores describe white board edges in a single image. They do not measure horizontal accuracy, absolute depth or registration of the lower crossbar and GL-V housing, which still show visible offsets. Validate with independent points across the actual beam plane before combining camera and curtain positions.

## Calibration and limits

- World coordinates are metres, +X right, +Y into the rack and +Z up. The origin is on the floor at the centre of the full front frame. GL-V runs between the matched 40 pairs of circular features on the imported GL-VM40HP parts. The builder checks the rings, 20 mm pitch, coplanarity and upper/lower orientation. The simulated plane is at Y = 38 mm, with X = −500.925 to 279.075 mm and Z endpoints 1313.45 and 226.55 mm. GL-R heights are assumed at 260–1280 mm above the floor with 20 mm pitch. See [CAD assumptions](../cad/README.md).
- The lens face is 370 mm above the upper rail and its axis projects 210 mm forward. With the post flush to the front of the rail and centred, the lens is at world (0, −0.210, 1.680) m. These reference and centring assumptions need verification. The [SolidCraft model](../cad/README.md) drives the camera position through the optical glass geometry.
- The [Hikvision DS-2CD2046G2-I datasheet](https://assets.hikvision.com/prd/public/all/doc/sm000059213/DS-2CD2046G2-IU-C_Datasheet_V5.5.112_20230217.pdf#page=2) gives 103° horizontal and 55° vertical for 2.8 mm. The baseline pinhole approximates these two angles independently. Its preview renders at 2688 × 1113, then resamples to 2688 × 1520. The fitted camera renders directly at 2688 × 1520. A 16:9 viewport can fit the camera differently. The 640 × 480 centre crop is only for comparison with the old video. The actual stream crop and physical lens intrinsics remain unverified.
- For a downward pinhole, the simulated top-row centre on the beam plane is 248 mm behind and 481 mm below the lens. This projects about 7 pixels from the top of a 1520-pixel frame at 55° vertical FOV. The fitted camera instead projects this point near (370, 19) px at 753 × 423. Both predictions ignore occlusion. Check the actual stream, tilt and beam depth before using that boundary for hand detection.
- This is a kinematic test probe. There is no collision response, object pickup, optical noise, transport delay, hand detection or camera fusion. All beams are sampled simultaneously at 30 Hz. Passing the replay validates the synthetic cases only. Use the real installation to measure alignment, occlusion and latency before tuning. Monitoring only. Never use this data for safety control.
