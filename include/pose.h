#ifndef SVO_POSE_H
#define SVO_POSE_H

#include "common.h"

typedef struct {
  int inliers;
  double rmse;
} PoseStats;

int pose_estimate_rigid_3d3d(const Vec3 *a, const Vec3 *b, int n,
                             double ransac_thresh, int ransac_iters,
                             SE3 *t_ab, PoseStats *stats);

void se3_identity(SE3 *t);
void se3_compose(const SE3 *a, const SE3 *b, SE3 *out);
Vec3 se3_transform_point(const SE3 *t, const Vec3 *p);
void se3_camera_center_world(const SE3 *t_cw, Vec3 *c_w);

#endif
