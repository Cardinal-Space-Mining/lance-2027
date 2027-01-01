# 2027 KSC practice

A 15-minute practice match on the KSC arena layout: zone markers, the corner reflector, a clock and a score estimate. With `--layout` it runs in that layout's zones, the UCF halves included ([Layouts](layouts.md)).

In the launch menu of `lunasim live`, a random arena and a KSC 2026 bed are both this match, and so is the test scene **Practice bed, KSC size**, with obstacles placed by hand. **4** shows the zone boundaries and target. **R** repeats the same seed and start. **Space** or a drive key starts the 15-minute simulation clock. The menu and the side panel can turn the clock off, or set another length. **W + E** cuts forward. Back into the blue zone and hold **Q** to raise the hopper and unload from the rear. The red rectangle is the scoring area.

```sh
lunasim live
# Straight in, without the clock or motors that trip when hot
lunasim live --scene KSC --untimed --no-thermal-cutoff
# Watch one complete scripted practice cycle
lunasim live --autoplay
# Record a short sample including sensors and score.json
lunasim run runs/ksc-sample --plan ksc27.json --seconds 5
```

[The 2027 guidebook](https://www.amfcse.org/s/Lunabotics-Guidebook-2027-10-12-27-a8bh.pdf) gives the field dimensions in Figure 9, the berm center in §11.2 and scoring in §§16–17. Check [AMF's season page](https://www.amfcse.org/lunabotics) for revisions. Coordinates in metres start where the two starting walls meet. The arena spans 6.88 × 5.00 m. The zero is the inner face of the ducts, 0.16 m inside the arena wall that the guidebook measures the berm from ([the berm's box](calibration.md#the-berms-box)).

| Area | X (m) | Y (m) |
|---|---|---|
| Start inside excavation | 0–2 | 0–2 |
| Excavation | 0–2.50 | 0–5 |
| Traverse | 2.50–6.88 | Full width except construction |
| Construction | 4–6.88 | 0–1.50 |
| Scored berm | 4.12–6.32 | 0.29–1.19 |

The fixed scene uses the registered 2026 Run 2 start (1.002, 1.138, yaw 94.53°), six approximate rock centers and one crater from the LiDAR map ([as scanned](calibration.md#the-craters)). The remaining two craters and local surface detail are estimates. The two LiDAR fiducial boards are csm-sim's `lfd_boards` model: 0.7112 m (28 in) squares, 4 mm thick, standing on the floor against the start-corner walls (`fiducial_side_m` and `fiducial_thickness_m` in the venue file). The walls and column come from csm-sim's arena meshes; the three to five divider rocks are procedural, drawn for each seed ([Driving](driving.md#the-cad-and-the-arena)). The guidebook calls for randomized obstacles in competition. The practice commands in `lunasim/scenarios/ksc27.json` are a new open-loop example for seed 7. They mine for 33 s, cross above the divider, reverse and unload. The original bag replay remains separate.

The two 0.85 m wide, 1.2 m high corner panels use the structure class. LiDAR hits carry the boolean `reflective` flag in `raw.npz`. Turn toward the origin to see both faces. At spawn the scanner faces away and the robot occludes many beams. The colored map overlay only appears in the observer. For closed-loop experiments, replace the scripted action below with a controller and use the sensor outputs as inputs. Keep ground truth and score for evaluation.

```python
import numpy as np
from lunasim.gpu import cuda_backend
from lunasim.sensors.scene import Scene, camera, intrinsics, scan
from lunasim.viewer.live import load_scene

cuda_backend.enable()
a, actions = load_scene('KSC')
rng = np.random.default_rng(7)
for action in actions:
    previous = a.R, a.base
    a.step(*action)  # left/right m/s, cut depth m, unload flag, 50 ms per step
    scene = Scene(a)
    cloud = scan(scene, previous, rng)
    image = camera(scene, intrinsics(640, 360, 90), 640, 360, rng)
    if a.match.finished:
        break
print(a.match.report(a))
```

Digging and dumping work in every zone. The zone indicators and surveyed scoring region remain active. The timer stops physics at 900 simulated seconds. Each reset starts one run. Four red and white rods mark the berm target corners. Their appearance follows Run 2 footage. They are camera and LiDAR landmarks with estimated dimensions (16 mm diameter and 1.05 m tall) and do not stop the chassis.

The berm is scored by volume from LiDAR scans before and after, as in competition. An independent virtual LiDAR surveys the target at setup and again for the live and final scores. It assumes an overhead scanner traversing a 1 cm raster at 2.55 m height, with vertical rays, 0.1 mm range rounding and the robot cleared from the survey. This is an idealized measurement model: the competition scanner mount, noise and processing are unknown. The score integrates signed height changes on valid paired returns, with half weights on edges and quarter weights at corners, so ruts and compaction from driving over the berm subtract from raised material. The final volume has a zero floor. The report includes scan coverage, signed net change, positive-only volume, a direct terrain-grid check and cumulative landed hopper output in litres. Only the scan volume drives productivity and the autonomy multiplier. Repeated reads reuse the previous scan if the surface has not changed. Recorded practice runs save the registered surveys in `berm_scans.npz` with metres, square-metre weights and NaN for occluded samples.

The panel estimates BCP mass for a 61 kg robot using the guidebook formula. Pass `energy_wh` and `robot_kg` to `report` for measured values. Obstacle estimates count separate traversal rock contacts and belt incursions into circular crater rims, capped at 100 penalty points. The autonomy multiplier saturates at 25 L. Judged autonomy, energy measurements, bandwidth, inspections, dust and cumulative two-run scoring remain external.

Run 2 scored 122.55 L over five unloads and about 253 s of active cutting. The 0.485 scored L/s average includes transport, hopper overflow, discharge and scoring losses. Individual buckets now determine instantaneous pickup. The assisted and scripted LANCE-2 practice cuts use the assisted mining position of 0.10 (76.83 mm). See [Calibration](calibration.md#ladder-pickup). Prior calibration reports predate this change.
