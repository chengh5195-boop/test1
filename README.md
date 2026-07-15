# Stella VSLAM Running Instructions

This repository implements the methods described in the paper: **"Spectral Fusion for Visual SLAM Using Snapshot Hyperspectral Camera"**. The codebase is extended and modified based on the open-source **`stella_vslam`** framework to natively support multi-channel (spectral) inputs, dynamic waveband selection, and spectral-aware pose tracking.

This guide provides detailed setup and running instructions for both `run_image_slam` (default single-channel VSLAM runner) and `run_multichannel_slam_post_match` (multi-channel dynamic channel SLAM runner).

---

## 1. Step-by-Step Compilation Guide

Ensure both binaries are compiled by executing the standard CMake routines.

### Build the Core Library and Multi-Channel Tools
```bash
cd stella_vslam
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)
```
* **Core library**: `stella_vslam/build/lib/libstella_vslam.so`
* **Multi-channel runner path**: `stella_vslam/build/example/run_multichannel_slam_post_match`

### Build standard Visual SLAM Examples
```bash
cd stella_vslam_examples
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j$(nproc)
```
* **Single-channel runner path**: `stella_vslam_examples/build/run_image_slam`

---

## 2. Running standard Single-Channel VSLAM (`run_image_slam`)

`run_image_slam` processes standard monocular image sequences sorted alphabetically/numerically within an input directory.

### Command Usage
```bash
./stella_vslam_examples/build/run_image_slam \
    -v /path/to/orb_vocab.fbow \
    -d /path/to/image_directory \
    -c /path/to/camera_config.yaml \
    [options]
```

### Required Options
* **`-v, --vocab`**: Path to the ORB vocabulary file (e.g., `orb_vocab.fbow`). Required unless `--without-vocab` is enabled.
* **`-d, --img-dir`**: Path to the directory containing chronological camera frame images.
* **`-c, --config`**: Path to the camera configuration `.yaml` file detailing intrinsic calibration.

### Useful Optional Configuration Flags
* **`--no-sleep`**: Process frames continuously without sleeping. Disables real-time tracking playback, speeding up evaluation.
* **`--frame-skip <N>`**: Processes only every N-th image.
* **`--eval-log-dir <path>`**: Save trajectory evaluation files (`frame_trajectory.txt`, `keyframe_trajectory.txt`), tracking performance (`track_times.txt`), and feature counts CSV.
* **`--viewer [iridescence_viewer, pangolin_viewer, socket_publisher, none]`**: Specify graphical viewer (defaults to Iridescence or Pangolin if linked).

---

## 3. Running Multi-Channel Post-Match SLAM (`run_multichannel_slam_post_match`)

`run_multichannel_slam_post_match` processes spectral image sequences (usually 25 bands per frame) with local-map post-match feature filtering.

### Dataset Directory Structure
The program parses parent directories containing timestamped folders, each housing 25 bands:
```text
data_parent_dir/
├── 1684123456.7890/
│   ├── band01.png
│   ├── band02.png
│   ...
│   └── band25.png
├── 1684123456.8890/
│   ├── band01.png
│   ...
│   └── band25.png
```

### Command Usage
```bash
./stella_vslam/build/example/run_multichannel_slam_post_match \
    -v /path/to/orb_vocab.fbow \
    -c /path/to/hsi_409_band-selected.yaml \
    -d /path/to/data_parent_dir \
    [options]
```

### Options Overview
* **`-v, --vocab`**: Path to the `orb_vocab.fbow` file.
* **`-c, --config`**: Config file mapping multi-channel parameters (e.g., `example/hsi_409_band-selected.yaml`).
* **`-d, --data`**: Path to the dataset parent directory.
* **`--no-sleep`**: Disables frame rate limits for maximum processing speed.
* **`--debug`**: Output developer logging details including current frame-level choices.
* **`--eval-log-dir <path>`**: Outputs detailed HDF5 tracking logs (`feature_points.h5`) containing keypoints, descriptors, and selection stats.

### Dynamic Multi-Channel Configuration in `hsi_409_band-selected.yaml`
Set these variables inside your calibration/parameters file to control adaptive spectral tracking:
```yaml
Preprocessing:
  channel_selection_method: "entropy"       # Weight calculation metric: "entropy" or "laplacian"
  num_selected_channels: 7                 # Number of bands to sample dynamically each frame
  selection_log_csv: "channel_log.csv"     # Output CSV path to log selected band indices per frame
```

#### Parameter Explanations
1. **`channel_selection_method`**: The metric used to calculate weights of the channels for dynamic keypoint selection.
   - `"entropy"`: Measures the amount of pixel information/spectral texture in each band. Higher entropy indicates richer textures.
   - `"laplacian"`: Measures the variance of the Laplacian operator as a proxy for image sharpness or high-frequency gradients.
2. **`num_selected_channels`**: The number of wavebands dynamically selected and tracked out of the 25 input bands at each frame.
3. **`selection_log_csv`**: Path to write a CSV log recording which specific band indices were selected at each timestamp.

---

## 4. Trajectory RMSE Evaluation via `evo`

The trajectory errors (Root Mean Squared Error - RMSE) of the estimated SLAM trajectory against ground truth can be evaluated using the **`evo`** evaluation suite.

Ensure `evo` is installed:
```bash
pip install evo --upgrade --no-binary evo
```

Assuming estimated output trajectory `frame_trajectory.txt` and ground truth trajectory `ground_truth.txt` are in the **TUM format** (`timestamp x y z qx qy qz qw`):

### 1. Absolute Pose Error (APE) RMSE
APE measures the global consistency of the predicted trajectory. Execute the following to align files and compute translation RMSE:
```bash
evo_ape tum ground_truth.txt frame_trajectory.txt -r trans_part -va --plot --plot_mode xy
```
**Arguments:**
* `tum`: Specifies that the input files are in TUM dataset format.
* `ground_truth.txt`: The reference ground-truth trajectory file.
* `frame_trajectory.txt`: The estimated trajectory output from SLAM.
* `-r trans_part`: Calculates error strictly on the translation part (calculates standard translation RMSE).
* `-v` / `--verbose`: Prints summary logs including mean, min, max, std, and RMSE value directly.
* `-a` / `--align`: Performs Umeyama alignment (rotation, translation, and scale if trajectory is monocular/unscaled) to minimize global error before evaluation. For stereo/scaled trajectories, use `-a`; for monocular unscaled trajectories, you can use `-as` (sim3 alignment to resolve scale factor).
* `--plot`: Renders charts showing estimated vs. ground truth trajectory along with error plots.
* `--plot_mode xy`: Restricts the trajectory plotting to the 2D plane (X and Y coordinates).

### 2. Relative Pose Error (RPE) RMSE
RPE measures local drift per unit of distance or step, which is useful for checking mapping slip:
```bash
evo_rpe tum ground_truth.txt frame_trajectory.txt -r trans_part -va --plot
```
**Arguments:**
* `-r trans_part`: Focuses relative error calculation on translational drift.
* Other flags match `evo_ape` behaviors.

### 3. Trajectory Plotting and Checking
To overlay trajectories without error calculation:
```bash
evo_traj tum frame_trajectory.txt --ref ground_truth.txt -va -p --plot_mode xy
```
**Arguments:**
* `--ref`: Compares the trajectory against a ground truth reference.
* `-p` / `--plot`: Directly opens the interactive trajectory plot window.
