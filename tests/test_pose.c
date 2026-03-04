#include "pose.h"

#include <math.h>
#include <stdio.h>

int main(void) {
  Vec3 a[64];
  Vec3 b[64];
  SE3 gt;
  SE3 est;
  PoseStats stats;

  se3_identity(&gt);
  gt.r[0][0] = 0.999390827;
  gt.r[0][1] = -0.034899497;
  gt.r[1][0] = 0.034899497;
  gt.r[1][1] = 0.999390827;
  gt.r[2][2] = 1.0;
  gt.t[0] = 0.15;
  gt.t[1] = -0.02;
  gt.t[2] = 0.08;

  for (int i = 0; i < 64; ++i) {
    a[i].x = (double)(i % 8) * 0.2 + 0.1;
    a[i].y = (double)(i / 8) * 0.2 - 0.3;
    a[i].z = 2.0 + 0.01 * (double)(i % 5);
    b[i] = se3_transform_point(&gt, &a[i]);
  }

  if (!pose_estimate_rigid_3d3d(a, b, 64, 0.08, 64, &est, &stats)) {
    fprintf(stderr, "pose estimation failed\n");
    return 1;
  }

  double terr = sqrt((est.t[0] - gt.t[0]) * (est.t[0] - gt.t[0]) +
                     (est.t[1] - gt.t[1]) * (est.t[1] - gt.t[1]) +
                     (est.t[2] - gt.t[2]) * (est.t[2] - gt.t[2]));

  if (terr > 0.05 || stats.inliers < 20) {
    fprintf(stderr, "unexpected accuracy terr=%.6f inliers=%d\n", terr, stats.inliers);
    return 1;
  }

  printf("ok terr=%.8f inliers=%d rmse=%.8f\n", terr, stats.inliers, stats.rmse);
  return 0;
}
