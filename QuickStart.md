# QuickStart

## 1) Build

```bash
cd /home/pan/work/github_projects/PureC_OrbSLAM2
make -j4
```

## 2) Sanity test

```bash
./bin/test_pose
```

Expected: prints `ok ...`

## 3) Generate your own calibration file (pure C)

Prepare a points file with rows:

```txt
X Y Z u_left v_left u_right v_right
```

Run:

```bash
./bin/stereo_calib --points examples/calib_points_example.txt --out my_calib.txt
cat my_calib.txt
```

Use your own points file later for your own stereo camera.

## 4) Run with your own stereo sequence

Create `my_sequence.txt`:

```txt
0.000 /abs/path/left_000000.pgm /abs/path/right_000000.pgm
0.050 /abs/path/left_000001.pgm /abs/path/right_000001.pgm
0.100 /abs/path/left_000002.pgm /abs/path/right_000002.pgm
```

Run VO:

```bash
./bin/stereo_vo --mode generic --seq my_sequence.txt --calib my_calib.txt --out my_traj.txt
```

Trajectory output columns:

```txt
timestamp tx ty tz state inliers rmse
```

## 5) Run with KITTI

```bash
./examples/run_kitti.sh /path/to/kitti/sequences/00 /path/to/kitti/sequences/00/times.txt trajectory_kitti.txt
```

## 6) Run with EuRoC

```bash
./examples/run_euroc.sh \
  /path/to/MH_01_easy/mav0/cam0/data.csv \
  /path/to/MH_01_easy/mav0/cam1/data.csv \
  trajectory_euroc.txt
```

## 7) If your dataset images are PNG

`stereo_vo` reads PGM only. Convert first:

```bash
./examples/convert_png_to_pgm.sh /path/to/input_png_left /path/to/output_pgm_left
./examples/convert_png_to_pgm.sh /path/to/input_png_right /path/to/output_pgm_right
```

Then run generic mode with converted `.pgm` files.
