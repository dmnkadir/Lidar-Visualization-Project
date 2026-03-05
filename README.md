# LIDAR Data Visualization & Geometric Analysis Tool

This project focuses on processing and visualizing 2D LIDAR sensor data to identify geometric structures, specifically for autonomous robot docking tasks.

### 🛠️ Tech Stack
- **Language:** C/C++.
- **Graphics:** Raylib (2D Interactive GUI).
- **Networking:** libcurl (for data acquisition).

### 🚀 Key Features
- **Custom TOML Parser:** Implemented a manual parser using standard C functions (`strstr`, `sscanf`, `strtod`) to process sensor data without external TOML libraries.
- **Data Transformation:** Converts raw polar coordinates $(r, \theta)$ into Cartesian $(x, y)$ coordinates for spatial analysis.
- **Hybrid Line Detection:**
    - **RANSAC:** Used for robust line fitting within noisy point clouds to identify wall structures.
    - **PCA (Principal Component Analysis):** Applied to refine detected lines and calculate high-precision physical segments.
- **Intersection Analysis:** Detects valid corners by analyzing segment intersections and filtering based on user-defined angle thresholds (e.g., 60°).
- **Interactive UI:** Supports real-time camera panning and zooming to inspect data points and detected geometric features.

### 📊 Performance
- Maintains a stable **60 FPS** even while processing large point clouds.
- Successfully identifies critical docking targets (corners) within a **5cm** distance threshold.
