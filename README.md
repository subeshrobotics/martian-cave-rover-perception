# Martian Cave Autonomous Rover — ROS 2 RGB-D Perception & Exploration

ROS 2 Humble and Gazebo autonomous planetary cave exploration system (UTS — 49274 Space Robotics). Combines real-time RGB-D artefact perception, 3D pinhole localisation, Nav2 frontier-based exploration, close-range standoff inspection, and online cave geometry / roadmap mapping in a GPS-denied subterranean environment.

![Autonomous Rover Perception and RViz Mapping Demo](media/rover_perception_demo.gif)

**[Watch the full autonomous exploration & inspection walkthrough on YouTube](https://www.youtube.com/watch?v=phszoHyMMrg)**

## Project Role & System Architecture
Built as a 3-person modular ROS 2 team project (`cave_explorer`), where I led and implemented the entire **3-stage RGB-D Perception Pipeline** (`Perception 1–3`) feeding real-time 3D artefact poses into the team's Nav2 exploration/inspection planner and RViz geometry/roadmap modules.

| Module | Key Responsibilities & ROS 2 Interfaces |
| :--- | :--- |
| **Perception 1 — Dataset Collection** (`perception1_saver.py`) | Best-Effort QoS subscriber on `/camera/image_raw` & `/camera/image`; captured ~300 diverse cave frames (every 10th frame) across varying distances, lighting, and angles. |
| **Perception 2 — HSV Artefact Detection** (`perception2_detector.py`) | Deterministic OpenCV HSV segmentation and contour filtering (`area > 500 px`) across 4 artefact classes (blue, green, white, red); publishes annotated frames on `/artifact_detections`. |
| **Perception 3 — RGB-D 3D Localisation** (`perception3_localizer.py`) | Aligns HSV masks with `32FC1` metric depth (`/camera/depth/image`) and camera intrinsics (`/camera/camera_info`) to project 3D coordinates `(X, Y, Z)` into `base_link`; publishes `/artifact_poses`, `/artifact_detections_p3`, and `/artifact_markers`. |
| **Autonomous Planning & Inspection** (Team Integration) | Frontier sampling on the occupancy grid with Nav2, TF `base_link → map` transforms, `0.8 m` standoff inspection goals, non-blocking braking/observation timers, and artefact deduplication. |
| **Cave Geometry & PRM Roadmap** (Team Integration) | Distance-transform + Sobel Jacobian analysis to classify wide/narrow cave polygons and an online probabilistic roadmap graph visualised in RViz. |

## Perception Pipeline Highlights

### 1. Simulated Martian Cave Environment & HSV Segmentation
Pretrained deep-learning detectors degraded under synthetic cave lighting without instance-level bounding-box labels, so a lightweight, deterministic HSV colour-segmentation pipeline was implemented for real-time ROS 2 execution.

![HSV Colour Segmentation Detections](media/hsv_detection_examples.png)

### 2. RGB-D Depth Fusion & 3D Localisation
By fusing segmented RGB masks with aligned `32FC1` metric depth frames and camera pinhole intrinsics, each detected artefact is localised in 3D space and published to `/artifact_poses` to trigger close-range inspection.

![RGB-D Depth Localisation Overlays](media/depth_localisation_examples.png)

## Integrated Exploration, Geometry & Roadmap Visualisation
In RViz, the full stack maps the cave autonomously, highlights wide/narrow passages via distance-transform contours, builds an online roadmap graph, and marks explored frontiers (green) alongside inspected artefacts (red).

![RViz Cave Geometry and Online PRM Roadmap](media/rviz_cave_geometry_roadmap.png)

## Repository Contents
- `src/`
  - `perception1_saver.py` — ROS 2 Humble RGB dataset capture node (Best-Effort sensor QoS)
  - `perception2_detector.py` — Real-time OpenCV HSV artefact segmentation and bounding-box publisher
  - `perception3_localizer.py` — RGB-D 3D pinhole localisation node publishing `PoseArray`, distance overlays, and RViz `MarkerArray`
  - `setup.py` — ROS 2 `ament_python` package setup and console entry points
- `media/` — Live RViz perception/exploration demo GIF, Gazebo cave scene, HSV detection examples, RGB-D localisation overlays, and RViz geometry/roadmap visualisations
- `docs/` — Full technical report (`Martian_Cave_Rover_Report.pdf`)

## Tech Stack
- **Robotics Middleware & Simulation:** ROS 2 Humble, Nav2, Gazebo, RViz, TF2, `cv_bridge`
- **Perception & Programming:** Python 3, OpenCV, NumPy, RGB-D Pinhole Projection, HSV Segmentation
