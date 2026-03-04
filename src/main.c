#include "dataset.h"
#include "vo.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void print_usage(void) {
  printf("Usage:\n");
  printf("  stereo_vo --mode generic --seq SEQ.txt --calib calib.txt --out traj.txt\n");
  printf("  stereo_vo --mode kitti --kitti_root PATH --times times.txt --calib calib.txt --out traj.txt\n");
  printf("  stereo_vo --mode euroc --left_csv cam0/data.csv --right_csv cam1/data.csv --calib calib.txt --out traj.txt\n");
}

static int load_calib(const char *path, StereoCamera *cam) {
  FILE *fp = fopen(path, "r");
  char key[64];
  double val;

  if (!fp) {
    return 0;
  }

  cam->fx = cam->fy = cam->cx = cam->cy = cam->baseline = 0.0;

  while (fscanf(fp, "%63s %lf", key, &val) == 2) {
    if (strcmp(key, "fx") == 0) {
      cam->fx = val;
    } else if (strcmp(key, "fy") == 0) {
      cam->fy = val;
    } else if (strcmp(key, "cx") == 0) {
      cam->cx = val;
    } else if (strcmp(key, "cy") == 0) {
      cam->cy = val;
    } else if (strcmp(key, "baseline") == 0) {
      cam->baseline = val;
    }
  }

  fclose(fp);
  return cam->fx > 0.0 && cam->fy > 0.0 && cam->baseline > 0.0;
}

static const char *arg_value(int argc, char **argv, const char *key) {
  for (int i = 1; i < argc - 1; ++i) {
    if (strcmp(argv[i], key) == 0) {
      return argv[i + 1];
    }
  }
  return NULL;
}

int main(int argc, char **argv) {
  const char *mode = arg_value(argc, argv, "--mode");
  const char *calib = arg_value(argc, argv, "--calib");
  const char *out = arg_value(argc, argv, "--out");

  VoConfig cfg;
  StereoSequence seq;

  if (!mode || !calib || !out) {
    print_usage();
    return 1;
  }

  if (!load_calib(calib, &cfg.cam)) {
    fprintf(stderr, "failed to load calibration file: %s\n", calib);
    return 1;
  }

  cfg.min_inliers = 20;
  cfg.ransac_thresh = 0.12;
  cfg.ransac_iters = 120;

  if (strcmp(mode, "generic") == 0) {
    const char *seq_file = arg_value(argc, argv, "--seq");
    if (!seq_file) {
      print_usage();
      return 1;
    }
    if (!dataset_load_generic_list(seq_file, &seq)) {
      fprintf(stderr, "failed to load sequence file: %s\n", seq_file);
      return 1;
    }
  } else if (strcmp(mode, "kitti") == 0) {
    const char *root = arg_value(argc, argv, "--kitti_root");
    const char *times = arg_value(argc, argv, "--times");
    if (!root || !times) {
      print_usage();
      return 1;
    }
    if (!dataset_load_kitti(root, times, &seq)) {
      fprintf(stderr, "failed to load kitti sequence: %s\n", root);
      return 1;
    }
  } else if (strcmp(mode, "euroc") == 0) {
    const char *left_csv = arg_value(argc, argv, "--left_csv");
    const char *right_csv = arg_value(argc, argv, "--right_csv");
    if (!left_csv || !right_csv) {
      print_usage();
      return 1;
    }
    if (!dataset_load_euroc("", left_csv, right_csv, &seq)) {
      fprintf(stderr, "failed to load euroc csvs\n");
      return 1;
    }
  } else {
    print_usage();
    return 1;
  }

  if (!vo_run_sequence(&cfg, &seq, out)) {
    dataset_sequence_free(&seq);
    fprintf(stderr, "vo execution failed\n");
    return 1;
  }

  dataset_sequence_free(&seq);
  return 0;
}
