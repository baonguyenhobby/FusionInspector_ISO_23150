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

The CDI tab lists the YOLOv8n detections of **all 6 cameras** (front, front-left, front-right, back, back-left, back-right); the Sensor ID column names the camera. The video shows only CAM_FRONT, so the overlay draws CDI boxes for front-camera detections only.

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
   - `-FusionData=BEVFusion` (the default) or `-FusionData=Classic` load a folder under `Data/`.
   - `-FusionData="D:/my/run"` loads any folder that contains `inspector_data.json` and the video it names.

The project has no level assets. It uses the engine's empty `/Engine/Maps/Entry` map, and the GameMode builds the whole UI in Slate. Video goes through the Media Framework (WmfMedia).

## Controls

| Input | Action |
|---|---|
| Space | Play / pause |
| Left / Right (hold Shift for 10) | Step one 50 ms cycle |
| Home / End | Go to the first / last cycle |
| Click a box | Pause and select the object |
| Esc | Clear the selection |
| Detection window [cycles] | How many past cycles the detection tabs list (default 4 = 200 ms). The BEVFusion tab always looks back at least 10 cycles, because BEVFusion runs at 2 Hz |

Overlay colours: the selected object is yellow, and each detection table uses its own colour (radar cyan, camera yellow, BEVFusion teal). The row you picked in a tab is drawn in white. The colours inside the video are explained by the legend burned into its top-right corner.

## Data format `FusionInspector/2`

```jsonc
{
  "format": "FusionInspector/2", "scene": "...", "dataset": "...", "fusion": "...",
  "video": {"file": "x.mp4", "width": 1700, "height": 900, "fps": 20, "frames": 400},
  "tab_order": ["cdi", "rdi", "pmoi", "bev", "history"],     // tab buttons, left to right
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

The C++ code reads the tables generically. To add another sensor interface (an ultrasonic list or a second camera, say), add a table and its `vis` items in the exporter. No C++ changes are needed.

## Re-creating the data (`Tools/`, Python 3.10)

| Step | Script | Output |
|---|---|---|
| Sensors to ISO 23150 messages (RDI radar, PMOI LiDAR clusters) | `sensors.py`, `run20.py` | `sensor_cache20.pkl` |
| YOLOv8n on all 6 cameras, then boxes to CDI | `yolo6.py`, `build_cam6.py` | `cam6_yolo.json`, CDI added to `sensor_cache20.pkl` |
| Classic fusion (L, LR, LRC) | `fusion.py`, `run20.py` | `pmoi20_<TAG>.json`, `refs20_<TAG>.json` |
| BEVFusion + radar tracker | `fusion_bev.py`, `run_bev.py` | `pmoi20_BEV.json`, `refs20_BEV.json`, `bev_events.pkl` |
| Metrics | `evaluate20.py`, `iou_ap.py` | `metrics20.json` |
| Video and pick geometry | `render20.py <TAG>` | `fusion_bev_<TAG>_20fps.mp4`, `pick20_<TAG>.json` |
| Inspector data | `export_inspector2.py BEV` or `export_inspector2.py LRC` | `inspector_data_<TAG>.json` |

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
