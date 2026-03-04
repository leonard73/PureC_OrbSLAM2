#ifndef SVO_VO_H
#define SVO_VO_H

#include "common.h"
#include "dataset.h"
#include "stereo.h"

typedef struct {
  StereoCamera cam;
  int min_inliers;
  double ransac_thresh;
  int ransac_iters;
} VoConfig;

int vo_run_sequence(const VoConfig *cfg,
                    const StereoSequence *seq,
                    const char *trajectory_out_path);

#endif
