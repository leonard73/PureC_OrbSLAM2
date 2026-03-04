# PureC_OrbSLAM2

A **Makefile-based, pure C** educational project that mirrors the core flow of ORB-SLAM2 stereo visual odometry (VO):

- no IMU
- stereo only
- no third-party C/C++ libraries in the VO/calibration code

This project is intentionally simplified to teach how ORB-SLAM2-style tracking works internally.

## What is implemented

- Grayscale image loader (`P5/P2` PGM only)
- FAST-like keypoint detection + BRIEF-like binary descriptor
- Stereo matching on epipolar line + triangulation by disparity
- Frame-to-frame feature matching (Hamming + ratio test)
- 3D-3D rigid transform estimation (Horn quaternion + RANSAC)
- Tracking state machine (`INIT`, `TRACKING_OK`, `TRACKING_LOST`)
- Trajectory output file (`timestamp tx ty tz state inliers rmse`)
- Dataset adapters:
  - generic sequence list
  - KITTI style sequence loader
  - EuRoC CSV loader
- Pure C calibration demo binary to generate `calib.txt` for your own stereo rig

## ORB-SLAM2 concept mapping

- ORB extractor concept -> `src/features.c`
- Stereo matching + depth init -> `src/stereo.c`
- Frame container -> `src/frame.c`
- ORB matcher concept -> `src/matcher.c`
- Tracking pipeline -> `src/tracking.c`
- VO runtime loop -> `src/vo.c`
- Dataset/sequence loader -> `src/dataset.c`

## Build

```bash
make -j4
```

Binaries:

- `bin/stereo_vo`
- `bin/stereo_calib`
- `bin/test_pose`

Run sanity test:

```bash
./bin/test_pose
```

## Calibration file format

Text file with 5 keys:

```txt
fx 718.856
fy 718.856
cx 607.1928
cy 185.2157
baseline 0.53716
```

## Run VO

### 1) Generic mode (your own prepared sequence)

```bash
./bin/stereo_vo \
  --mode generic \
  --seq examples/generic_sequence_example.txt \
  --calib data/kitti_00_calib.txt \
  --out trajectory.txt
```

Each sequence line:

```txt
timestamp left_image_path right_image_path
```

### 2) KITTI mode

```bash
./bin/stereo_vo \
  --mode kitti \
  --kitti_root /path/to/kitti/sequences/00 \
  --times /path/to/kitti/sequences/00/times.txt \
  --calib data/kitti_00_calib.txt \
  --out trajectory_kitti.txt
```

### 3) EuRoC mode

```bash
./bin/stereo_vo \
  --mode euroc \
  --left_csv /path/to/MH_01_easy/mav0/cam0/data.csv \
  --right_csv /path/to/MH_01_easy/mav0/cam1/data.csv \
  --calib data/euroc_calib.txt \
  --out trajectory_euroc.txt
```

## Important image format note (pure-C constraint)

`stereo_vo` currently reads **PGM only**. KITTI/EuRoC are usually PNG.

Convert PNG to PGM first (helper script):

```bash
./examples/convert_png_to_pgm.sh /path/to/image_0 /path/to/image_0_pgm
./examples/convert_png_to_pgm.sh /path/to/image_1 /path/to/image_1_pgm
```

Then run in generic mode or mirror KITTI folder names with `.pgm` frames.

## Pure C calibration demo for your own stereo camera

Use known 3D points + left/right image points (for example checkerboard corners you extracted):

```bash
./bin/stereo_calib --points examples/calib_points_example.txt --out my_stereo_calib.txt
```

Input row format:

```txt
X Y Z u_left v_left u_right v_right
```

Output is a VO-ready calibration file:

- `fx`
- `fy`
- `cx`
- `cy`
- `baseline`

Then run VO with your sequence:

```bash
./bin/stereo_vo --mode generic --seq my_sequence.txt --calib my_stereo_calib.txt --out my_traj.txt
```

## Demo scripts

- `examples/run_generic.sh`
- `examples/run_kitti.sh`
- `examples/run_euroc.sh`
- `examples/convert_png_to_pgm.sh`

## Limitations (intentional)

- Educational simplification, not full ORB-SLAM2 accuracy
- No loop closure
- No bundle adjustment
- No map reuse
- No distortion model
- Rectified stereo assumption
- PGM input only

