# FusionInspector

An Unreal Engine 4.27 C++/Slate tool for inspecting multi-sensor fusion output frame by frame, with every signal named after **ISO 23150:2023** (Annex A).

It plays a rendered bird's-eye-view (BEV) video of nuScenes scene-0796 at 20 FPS, where one frame is one 50 ms fusion cycle. Pause the video and click a fused object to see:

- its **PMOI** (potentially moving object interface) signals for that cycle,
- its **track history**,
- every **sensor-level row** that the fusion linked to it (radar RDI detections, camera CDI detections, or BEVFusion objects). Those rows are also drawn on top of the video.

Two data sets are included, so you can compare a classic object-level pipeline with a learned BEV detector:

| Data set | Folder | Inputs to the tracker | Detection tabs |
|---|---|---|---|
| **BEVFusion + radar** (default) | `Data/BEVFusion` | BEVFusion 3D objects (6 cameras + LiDAR, 2 Hz keyframes), plus radar Doppler as a velocity-only update | RDI radar · BEVFusion objects · CDI camera (reference only) |
| **Classic** | `Data/Classic` | LiDAR clusters (object level) + radar RDI + YOLOv8n camera CDI from all 6 cameras | RDI radar · CDI camera |
| **TruckScenes** | `Data/TruckScenes` | MAN TruckScenes, 2 minutes of highway and city: LiDAR clusters (6 LiDARs) + six 4D radars + YOLOv8n on 4 cameras | RDI radar · CDI camera |

The CDI tab lists the YOLOv8n detections of **all 6 cameras** (front, front-left, front-right, back, back-left, back-right); the Sensor ID column names the camera. The camera panel of the video (top right) is a **360° surround view** of all 6 cameras: a cylindrical stitch in two rows of 180° (row 1: left → front → right; row 2: left → rear → right, a mirror view like a rear-view mirror, so the left side of the car is on the left in both rows and the rear images appear mirrored), with azimuth ticks and the camera names at their optical axes. The YOLOv8n CDI boxes of every camera are drawn on it, and the overlay highlights the CDI rows of any camera. The stitch assumes all cameras sit at one point, so very close objects can show a small seam where two cameras overlap.

In the BEVFusion data set the camera images go into BEVFusion itself, so the YOLOv8 CDI detections are **not** a tracker input. They are listed for reference only. Each one is linked to the fused object whose projected 3D box overlaps it most (IoU ≥ 0.2).

![BEVFusion + radar](docs/bevfusion_frame.png)

## Results (scene-0796, 40 keyframes, GT within 50 m, 2 m centre match)

| Pipeline | Recall | Precision | CSI | MOTA | Pos. error | Vel. error | ID switches |
|---|---|---|---|---|---|---|---|
| LiDAR only | 0.30 | 0.48 | 0.23 | −0.03 | 0.77 m | 0.87 m/s | 2 |
| LiDAR + radar | 0.41 | 0.67 | 0.35 | 0.21 | 1.14 m | 0.53 m/s | 0 |
| Classic: LiDAR + radar + front camera | 0.44 | 0.62 | 0.35 | 0.17 | 1.15 m | 0.64 m/s | 1 |
| **Classic: LiDAR + radar + 6 cameras** | 0.58 | 0.57 | 0.40 | 0.14 | 0.99 m | 0.67 m/s | 5 |
| **BEVFusion + radar** | **0.77** | **0.85** | **0.68** | **0.61** | **0.37 m** | **0.58 m/s** | 9 |

CSI (critical success index) = TP / (TP + FP + FN). Accuracy is not reported because it needs true negatives, and an object list has none.

> **Caveat.** scene-0796 belongs to the nuScenes *train* split, which the public BEVFusion checkpoint was trained on. The BEVFusion numbers are therefore optimistic. Use a val scene (for example scene-0103 or scene-0916 in v1.0-mini) for a fair comparison. On mini-val, the official nuScenes metrics for the same checkpoint were mAP 0.570 and NDS 0.574.

## Build and run (Windows)

Prerequisites: UE 4.27 (4.27.2 or later, which supports Visual Studio 2022) and Visual Studio 2022 with the "Game development with C++" workload. Developed and tested with Visual Studio Community 2022 17.14 (MSVC, Win64). VS 2019 should also work.

If **Generate Visual Studio project files** (or the command line below) produces a VS 2019 solution, add the following to `%APPDATA%\Unreal Engine\UnrealBuildTool\BuildConfiguration.xml`:
```xml
<?xml version="1.0" encoding="utf-8" ?>
<Configuration xmlns="https://www.unrealengine.com/BuildConfiguration">
  <VCProjectFileGenerator><Version>VisualStudio2022</Version></VCProjectFileGenerator>
</Configuration>
```

1. Generate the Visual Studio solution, in either of these ways:
   - **Explorer:** right-click `FusionInspector.uproject` and choose **Generate Visual Studio project files**.
   - **Command line** (when the right-click entry is missing, e.g. no Epic Games Launcher file association, or for scripts and CI). Run in a Command Prompt from the project folder, and adjust the engine path if UE 4.27 is installed elsewhere:
     ```
     "C:\Program Files\Epic Games\UE_4.27\Engine\Binaries\DotNET\UnrealBuildTool.exe" -projectfiles -project="%CD%\FusionInspector.uproject" -game -rocket -progress
     ```
     This produces the same `FusionInspector.sln` as the right-click entry. In PowerShell, use `"$PWD\FusionInspector.uproject"` instead of `%CD%` and put `&` before the quoted path.
2. Open `FusionInspector.sln`, pick **Development Editor / Win64**, and build. To build without opening Visual Studio:
   ```
   "C:\Program Files\Epic Games\UE_4.27\Engine\Build\BatchFiles\Build.bat" FusionInspectorEditor Win64 Development -Project="%CD%\FusionInspector.uproject" -WaitMutex
   ```
3. Run it:
   ```
   "C:\Program Files\Epic Games\UE_4.27\Engine\Binaries\Win64\UE4Editor.exe" "<path>\FusionInspector.uproject" -game -windowed -ResX=1920 -ResY=1080
   ```
   You can also use the editor: **Play → Standalone Game**.
4. Choose the data set with `-FusionData=`:
   - `-FusionData=BEVFusion` (the default) or `-FusionData=Classic` load a folder under `Data/`. `-FusionData=TruckScenes` loads the 2-minute highway sequence.
   - `-FusionData="D:/my/run"` loads any folder that contains `inspector_data.json` and the video it names.

The project has no level assets. It uses the engine's empty `/Engine/Maps/Entry` map, and the GameMode builds the whole UI in Slate. Video goes through the Media Framework (WmfMedia).

## Controls

| Input | Action |
|---|---|
| Space | Play / pause |
| Left / Right (hold Shift for 10) | Step one 50 ms cycle |
| Home / End | Go to the first / last cycle |
| Click a box, or a row of the object list below the video (TruckScenes) | Pause and select the object |
| Esc | Clear the selection |
| V | Left pane: video → 3D view → video + 3D view (also the buttons left of the play controls) |
| Detection window [cycles] | How many past cycles the detection tabs list (default 4 = 200 ms). The BEVFusion tab always looks back at least 10 cycles, because BEVFusion runs at 2 Hz |

Overlay colours: the selected object is yellow, and each detection table uses its own colour (radar cyan, camera yellow, BEVFusion teal). The row you picked in a tab is drawn in white. The colours inside the video are explained by the legend burned into the video.

## TruckScenes: a 2-minute highway sequence

nuScenes has no highway driving, so `Data/TruckScenes` joins six 20 s scenes of [MAN TruckScenes](https://www.man.eu/truckscenes) (v1.2-mini) into one 120 s run of 2,400 cycles. The tracker is reset at every scene cut; object IDs keep counting.

| t [s] | Scene | Ego speed | Recall | Precision | Moving-object recall |
|---|---|---|---|---|---|
| 0–20 | Highway, overcast | 86 km/h | 0.82 | 0.88 | 0.84 |
| 20–40 | Highway, evening | 91 km/h | 0.91 | 0.94 | 0.91 |
| 40–60 | Highway, roadworks | 63 km/h | 0.95 | 0.83 | 0.94 |
| 60–80 | Highway, rain, dense traffic | 25 km/h | 0.74 | 0.70 | 0.74 |
| 80–100 | City, winter | 26 km/h | 0.44 | 0.80 | 0.78 |
| 100–120 | City, bridge | 21 km/h | 0.45 | 0.86 | 0.51 |
| | **All** | | **0.63** | **0.80** | **0.77** |

Over all scenes the position error is 0.65 m (vehicles shorter than 6 m), the velocity error 0.47 m/s and the heading error 3.4° (moving objects); there are 113 ID switches. Conditions: vehicles and persons within 75 m with at least 5 LiDAR or radar points, from 1 s after each cut. A match is a centre distance below 2 m or, for vehicles, one centre inside the other box, because a truck and its trailer are two annotations but one tracked object. The rules were tuned on these same six scenes, so expect lower numbers on others, and do not compare them with the nuScenes table above. City recall is low because parked cars and standing persons are reported only after the camera confirms them.

What differs from the nuScenes pipeline (`Tools/ts_*.py`):

- LiDAR points are corrected for the ego motion point by point. Only the three LiDARs that fire within ±12 ms form the object clusters; the others are up to 50 ms apart and are used for display.
- The ground estimate ignores the mirror image that a wet road reflects below its surface.
- A static-occupancy map keeps guard rails and walls out of moving tracks, and a known vehicle claims its own points first, so a truck next to a guard rail does not merge with it.
- New tracks take their start velocity from radar Doppler.
- The RDI table holds only the strongest radar detection per fused object and scan. The six radars deliver about 4.9 million detections in 2 minutes.
- The front cameras are 2.6 m apart, so the surround view shows the road ahead from the left one only. No camera covers about 1° at ±65°.

The video shows the BEV on the left and the surround view, at about the native camera resolution, on the right. The fused objects are not painted into it: the inspector lists all of them in a scrollable table below the video (nearest first, drag the bar between the two to resize).

There are two versions of the video:

| File in `Data/TruckScenes` | Size | Use |
|---|---|---|
| `fusion_truckscenes_20fps_hq.mp4` | 2560 × 1040, about 370 MB | Played if the file exists. It exceeds GitHub's 100 MB limit, so `.gitignore` excludes it; `ts_render.py` creates it |
| `fusion_truckscenes_20fps.mp4` | 1920 × 780, about 93 MB | In the repository, played otherwise |

**Extrinsic calibration tab.** `Data/TruckScenes/Calibration` (186 updates, 95 MB) holds the online calibration of `LIDAR_LEFT` against `CAMERA_LEFT_FRONT`. These two sit 8 cm apart and measure 13 ms apart. Every scene starts with an injected mounting error of 1° on roll, pitch and yaw, followed by a 0.5° step on one axis after 10 s. The calibration restarts at every scene cut.

| Scene | First correction after | Updates applied | Mean residual after it, roll / pitch / yaw |
|---|---|---|---|
| 1 Highway, overcast | 3.7 s | 10 of 31 | 0.03° / 0.15° / 0.31° (the step after 10 s is not found) |
| 2 Highway, evening | never | 0 of 31 | stays at 1°: about 76 image lines, the guard rails are not visible |
| 3 Highway, roadworks | 14.5 s | 1 of 31 | 0.20° / 0.20° / 0.06° |
| 4 Highway, rain | 15.7 s | 8 of 31 | 0.42° / 0.22° / 0.01° |
| 5 City, winter | 1.9 s | 16 of 31 | 0.12° / 0.12° / 0.22° |
| 6 City, bridge | 3.7 s | 20 of 31 | 0.07° / 0.10° / 0.18° |

The neighbour search used for nuScenes drifted away by several degrees here, because a highway offers mostly lines along the driving direction and the score then has several maxima. `Tools/ts_calib.py` therefore searches the whole ±2.7° range on up to 5 s of data, and applies a result only if there are enough image lines and vertical LiDAR line points and no second maximum above 93 % of the best one. Otherwise it keeps the old extrinsics. The thresholds were chosen on these same six scenes, so expect somewhat worse results on others. The search is rotation-only, and "residual" is relative to the extrinsics published with the data set.

The 3D view uses `Data/TruckScenes/Scene3D`. Data licence: CC BY-NC-SA 4.0, credit MAN TruckScenes (MAN Truck & Bus, TUM).

To rebuild it, set `TS_ROOT` to the folder with `v1.2-mini/`, `samples/` and `sweeps/`, then run:

```
python Tools/ts_prep.py points <cache>            # LiDAR and radar; needs gcc or "pip install python-lzf"
python Tools/ts_prep.py yolo <cache>              # needs YOLO_ONNX=<yolov8n.onnx>
python Tools/ts_fusion.py <cache> <out>           # tracker and metrics; needs scipy
python Tools/ts_export.py <cache> <out> <export>  # inspector_data.json, Scene3D/, ts_frames.json.gz
python Tools/ts_drive.py <export>/ts_frames.json.gz <cache> <export>/Scene3D   # drive.json: LiDAR lane markings, path, speed
python Tools/ts_lanefuse.py <export>/ts_frames.json.gz <cache> <export>/Scene3D   # replaces the markings with the LiDAR + camera fusion
python Tools/ts_render.py <export>/ts_frames.json.gz <cache> <video>   # both versions of the video
python Tools/ts_calib.py features <export>/ts_frames.json.gz <work>    # LiDAR line points
python Tools/ts_calib.py run <export>/ts_frames.json.gz <work> Data/TruckScenes/Calibration   # needs scikit-learn and scipy
```

## 3D view

The left pane can show the cycle in 3D instead of (or below) the BEV video. Use the **Video / 3D / Video + 3D** buttons, or press `V`. The 3D view is a driver display around the ego vehicle: light ground, lane markings, the driven path in blue, simple vehicle shapes and the speed, plus two warnings: gap too small and lane departure. The next vehicle on the path is dark, the selected one blue.

- **Objects** are the fused objects of the cycle (position, heading, class). Their size is limited to plausible values per class, because partly visible vehicles are measured too small.
- **Lane markings, path and speed** come from the optional `drive.json` next to `scene3d.json`. TruckScenes has no map. The markings are **fused from LiDAR and the left front camera** (next point). First, `Tools/ts_drive.py` accumulates the LiDAR reflectivity of a whole recording with the ego poses and extracts the painted lines. This is an offline result that also uses data after the shown cycle, not an online lane detection. In the rain scene the LiDAR misses most lines because wet paint reflects little; the camera adds some of them, but the lanes stay incomplete. The path is where the truck really drives in the next 5 s, not a planned trajectory; near the end of a recording it continues straight.
- **Lane fusion** (`Tools/ts_lanefuse.py`): LiDAR brightness and bright stripes in the camera images fill the same map, and the sum of their evidence decides. Every image is first aligned to the LiDAR road map. Every line gets a score (0-1) from both sensors, and only lines from 0.6 are shown. A sensor that the other one rarely confirms in a scene counts less, for example the LiDAR on a wet road. Raised LiDAR points remove guardrails, which look like lines in the camera. `drive.json` stores `score` and `sensor` (L, C or LC) for each line. There is no reference for the lanes, so the result was only checked by drawing the lines into the images.
- **Gap to the next vehicle:** the plate above the dark vehicle shows the bumper-to-bumper distance, and the path ends there. The path turns **yellow** when the gap is below 2 m + 1.5 s at the current speed (39 m at 90 km/h). The time is adjustable in the toolbar (*Min. gap [s]*). The default values are the minimum gap and desired time headway of Autoware's [Vision Pilot](https://github.com/autowarefoundation/vision_pilot), which itself colours the path by the required braking.
- **Lane departure:** an orange field on the left or right appears 1 s before a front wheel would touch a lane line, and stays until the line has passed the middle of the truck. It is active above 60 km/h. The tools compute it from the mapped lines and the direction of travel up to the shown cycle, and store it in `drive.json`. The data set has no turn signals, so an intended lane change gives the same warning. It occurs twice, both in scene 2, where the truck crosses two lines to the right (cycles 670-717 and 753-795).
- The trailer of the ego truck comes from the data set annotations.
- The nuScenes sets have no `drive.json`: the view then shows the vehicles only, without lanes, path, speed or warnings.

Mouse: left drag = orbit, right or middle drag = pan, wheel = zoom, click = select an object (pauses playback), double-click = orbit around that object. Toolbar: **Min. gap [s]**, the presets **Chase**, **Top** (forward = up, like the BEV) and **Front camera** (from the position of the front camera; left front camera in TruckScenes), **Follow selected**, and **Night colours**.

LiDAR points, sensor detections and ground truth are not drawn in 3D. They are in the BEV video and in the detection tabs.

The picture is computed in `DriveScene.cpp` (perspective, painting order, shading) and drawn with Slate triangles, so it needs no material, mesh, light or scene capture.

`Data/Scene3D` holds `scene3d.json` (ego size, cameras, annotations per cycle). The two nuScenes data sets share it; a data set with its own `Scene3D` folder (TruckScenes) uses that one. Use `-Scene3D=<folder or scene3d.json>` to load another one. Without it, the 3D view still shows the fused objects. The `points_N.bin` files next to it (LiDAR sweeps) are no longer read.

## Extrinsic calibration tab

The **Extrinsic calibration** tab shows what an online, targetless LiDAR–camera calibration does in the selected cycle. It follows Fig. 3.2 of *Multi-sensor Fusion for Autonomous Driving* (Section 3.2, line-based calibration) and is laid out like the figure:

| Fig. 3.2 block | Thumbnail | What you see |
|---|---|---|
| Point clouds | L1 Point cloud | Current LIDAR_TOP sweep, bird's-eye view, colour = height |
| Local mapping | L2 Local mapping | Current + 2 previous sweeps merged with the ego poses (stand-in for NDT) |
| Feature extraction | L3 Feature extraction | Range image (front ±90°) and its range jumps: along a ring → vertical-line points, across rings → horizontal-line points |
| Filtration | L4 Filtration | Points kept after the isolated-point, cluster, ground and shape filters |
| Image | C1 Image | CAM_FRONT image nearest to the sweep |
| Preprocessing | C2 Preprocessing | Grayscale + Gaussian blur |
| Line extraction | C3 Line extraction | LSD segments (≥ 8 px highlighted) |
| Filtration | C4 Filtration | Segments ≥ 20 px and the coarse distance-transform score map |
| Adaptive optimization | O1, O2 | Score map with the points projected at the start estimate; Eq. 3.1 window score per accepted step (coarse, then fine) |
| Calibrated extrinsics | E1, E2 | Points projected with the resulting extrinsics; injected vs estimated mounting error over time |

Click a thumbnail to enlarge it. The table below lists the numbers of that update: point and segment counts per stage, window scores, the decision, the estimated mounting error, the residual error and the calibrated `T_cam<-ego`. The status line says which update the cycle shows and how old its result is. The calibration runs at about 5 Hz, so a cycle shows the newest result that is available at the end of that cycle. Before the 9-update window is full (t < 2.86 s), no result is shown.

The nuScenes extrinsics are correct, so `export_calib.py` injects a mounting error the way the book's online experiments do: 1° on roll, pitch and yaw from the start, then ±0.5° on a random axis every 4 s. A candidate replaces the current extrinsics only if it raises the window score by at least 5 %. Without this gate, the estimate random-walked on this scene (roll drifted by more than 10°). With it, the mean absolute residual over the scene is 0.43° roll, 0.75° pitch and 0.18° yaw. The search is rotation-only, so translation is not calibrated.

The tab is the first on the left (key `calib` in `tab_order`). It reads `Data/Calibration/calib_data.json` and the `calib_NNNN.jpg` atlas images (one 2560 × 1080 image per update, 4 × 3 cells of 640 × 360). The same folder serves both nuScenes data sets, because they share the scene and the 50 ms cycle time base. A data set with its own `Calibration` folder (TruckScenes) uses that one. Use `-CalibData=<folder or calib_data.json>` to load another folder. If the folder is missing, the tab is hidden.

## Data format `FusionInspector/2`

```jsonc
{
  "format": "FusionInspector/2", "scene": "...", "dataset": "...", "fusion": "...",
  "video": {"file": "x.mp4", "width": 1700, "height": 900, "fps": 20, "frames": 400},
                                                              // width/height = pixel system of poly and vis; the file may have another resolution
                                                              // optional "ui_object_list": true = list the fused objects below the video
                                                              // if x_hq.mp4 exists next to x.mp4, it is played instead
  "tab_order": ["calib", "cdi", "rdi", "pmoi", "bev", "history"],  // tab buttons, left to right ("calib" = Extrinsic calibration)
  "pmoi_columns": [["A.2.2", "Object ID", ""], ...],          // [ISO signal ID, name, unit]
  "tables": [{
     "key": "rdi", "title": "RDI radar", "picker": "Radar detection", "interface": "...",
     "color": [0, 0.9, 1], "cycle_col": 0, "ref_col": 5,      // ref_col = fused Object ID reference
     "min_window": 1,                                         // min look-back in cycles (BEVFusion: 10 = one 2 Hz period)
     "label": [[7, "r = ", " m"]],                            // picker text: [column, prefix, suffix]
     "columns": [[...]], "rows": [[...]]                     // rows start: cycle, sensor ID, sensor cycle, time, ID
  }],
  "frames": [{"cycle": 1, "t": 0.05,
              "objects": [{"id": 3, "poly": [x0,y0,...,x3,y3], "v": [...]}],
              "vis": [[table, row, kind, coords...]]}]        // kind 0 point(x,y), 1 rect(x0,y0,x1,y1), 2 polygon
}
```

Calibration data, format `FusionInspector/calib-1` (`Tools/export_calib.py`):

```jsonc
{
  "format": "FusionInspector/calib-1", "title": "...", "method": "...",
  "atlas_size": [2560, 1080], "cell_size": [640, 360],
  "stages": [{"key": "L1", "title": "Point cloud", "branch": "lidar", "block": "Point clouds",
              "tip": "...", "rect": [0, 0, 640, 360]}, ...],        // cell of the atlas image
  "diagram": [{"title": "LiDAR branch", "stages": ["L1", "L2", "L3", "L4"]}, ...],
  "default_stage": "E1",
  "first_cycle": 1, "cycle_update": [-1, -1, ..., 0, 0, 1, ...],  // per cycle: newest update, -1 = none
  "updates": [{"t": 2.86, "image": "calib_0000.jpg", "accepted": true,
               "rows": [["L4", "Kept line points vertical / horizontal", "434 / 2345"], ...]}]
}
```

The C++ code reads the tables generically. To add another sensor interface (an ultrasonic list or a second camera, say), add a table and its `vis` items in the exporter. No C++ changes are needed.

## Re-creating the data (`Tools/`, Python 3.10)

| Step | Script | Output |
|---|---|---|
| Sensors to ISO 23150 messages (RDI radar, PMOI LiDAR clusters) | `sensors.py`, `run20.py` | `sensor_cache20.pkl` |
| YOLOv8n on all 6 cameras, then boxes to CDI | `yolo6.py`, `build_cam6.py` | `cam6_yolo.json`, CDI added to `sensor_cache20.pkl` |
| Classic fusion (L, LR, LRC) | `fusion.py`, `run20.py` | `pmoi20_<TAG>.json`, `refs20_<TAG>.json` |
| BEVFusion + radar tracker | `fusion_bev.py`, `run_bev.py` | `pmoi20_BEV.json`, `refs20_BEV.json`, `bev_events.pkl` |
| Metrics | `evaluate20.py`, `iou_ap.py` | `metrics20.json` |
| 360° camera panel (where the camera images are) | `build_pano_plan.py BEV`, then `render_pano.py pano_plan_BEV.json <out>/pano` (math in `pano.py`) | `pano_panel_20fps.mp4`, `pano_vis.json` |
| Video and pick geometry | `render20.py <TAG>` (`PANO_DIR` = folder of the 360° panel; CAM_FRONT only without it) | `fusion_bev_<TAG>_20fps.mp4`, `pick20_<TAG>.json` |
| Inspector data | `export_inspector2.py BEV` or `export_inspector2.py LRC` | `inspector_data_<TAG>.json` |
| 3D view: ego vehicle, cameras, annotations | `export_scene3d.py --out Data/Scene3D` | `scene3d.json` (also writes `points_N.bin`, not used by the view) |
| Extrinsic calibration tab | `export_calib.py --out Data/Calibration` (algorithm in `calib_lines.py`; needs `opencv-python`, `scikit-learn`) | `calib_data.json`, `calib_NNNN.jpg` |

Environment variables: `CAM6_YOLO` (path of `cam6_yolo.json`), `NUSC_ROOT` (nuScenes root containing `v1.0-mini/`, `samples/`, `sweeps/`), `FUSION_OUT` (working folder), `YOLO_ONNX`, and `BEV_RESULTS`. `BEV_RESULTS` points to the nuScenes-format `results_nusc.json` written by `mmdetection3d/projects/BEVFusion` `test.py` with `format_only=True`.

## Contributors

- **Bao Nguyen** ([@baonguyenhobby](https://github.com/baonguyenhobby)): concept, requirements, BEVFusion setup and runs, testing, maintainer
- **Claude** (Anthropic AI assistant): co-developer of the C++/Slate application, the Python fusion and export tools, and the documentation

## Licences and attribution

- **nuScenes** data and everything derived from it (the videos, `inspector_data.json`, and the screenshots in `docs/`) © Motional, licensed under [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Use is **non-commercial only**, and derived data must be shared under the same licence. See the [nuScenes terms of use](https://www.nuscenes.org/terms-of-use).
- **BEVFusion** results come from the [mmdetection3d](https://github.com/open-mmlab/mmdetection3d) project implementation (Apache-2.0) of BEVFusion (MIT Han Lab, Apache-2.0). No model weights are included here.
- **YOLOv8n** (Ultralytics) is AGPL-3.0. The model file is not included. If you redistribute it or software that uses it, AGPL terms apply.
- **ISO 23150:2023**: only the signal IDs and short signal names are used to label data. No text of the standard is included. Buy the standard from ISO.
- **Unreal Engine 4.27** is used under the Unreal Engine EULA. This repository contains only source code and config, with no engine content.
- **The code in this repository** (`Source/`, `Config/`, `Tools/`) is licensed under the [MIT License](LICENSE). The MIT licence does not cover the third-party material listed above.

Each video is about 23 MB, below GitHub's 100 MB per-file limit, so Git LFS is optional. Use LFS if you add longer scenes.
