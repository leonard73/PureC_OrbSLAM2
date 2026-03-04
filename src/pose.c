#include "pose.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

void se3_identity(SE3 *t) {
  memset(t, 0, sizeof(*t));
  t->r[0][0] = 1.0;
  t->r[1][1] = 1.0;
  t->r[2][2] = 1.0;
}

Vec3 se3_transform_point(const SE3 *t, const Vec3 *p) {
  Vec3 o;
  o.x = t->r[0][0] * p->x + t->r[0][1] * p->y + t->r[0][2] * p->z + t->t[0];
  o.y = t->r[1][0] * p->x + t->r[1][1] * p->y + t->r[1][2] * p->z + t->t[1];
  o.z = t->r[2][0] * p->x + t->r[2][1] * p->y + t->r[2][2] * p->z + t->t[2];
  return o;
}

void se3_compose(const SE3 *a, const SE3 *b, SE3 *out) {
  SE3 tmp;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      tmp.r[r][c] = a->r[r][0] * b->r[0][c] +
                    a->r[r][1] * b->r[1][c] +
                    a->r[r][2] * b->r[2][c];
    }
    tmp.t[r] = a->r[r][0] * b->t[0] +
               a->r[r][1] * b->t[1] +
               a->r[r][2] * b->t[2] +
               a->t[r];
  }
  *out = tmp;
}

void se3_camera_center_world(const SE3 *t_cw, Vec3 *c_w) {
  c_w->x = -(t_cw->r[0][0] * t_cw->t[0] + t_cw->r[1][0] * t_cw->t[1] + t_cw->r[2][0] * t_cw->t[2]);
  c_w->y = -(t_cw->r[0][1] * t_cw->t[0] + t_cw->r[1][1] * t_cw->t[1] + t_cw->r[2][1] * t_cw->t[2]);
  c_w->z = -(t_cw->r[0][2] * t_cw->t[0] + t_cw->r[1][2] * t_cw->t[1] + t_cw->r[2][2] * t_cw->t[2]);
}

static int estimate_horn(const Vec3 *a, const Vec3 *b, int n, SE3 *t_ab) {
  Vec3 ca = {0, 0, 0};
  Vec3 cb = {0, 0, 0};
  double sxx = 0, sxy = 0, sxz = 0;
  double syx = 0, syy = 0, syz = 0;
  double szx = 0, szy = 0, szz = 0;

  if (n < 3) {
    return 0;
  }

  for (int i = 0; i < n; ++i) {
    ca.x += a[i].x;
    ca.y += a[i].y;
    ca.z += a[i].z;
    cb.x += b[i].x;
    cb.y += b[i].y;
    cb.z += b[i].z;
  }
  ca.x /= (double)n;
  ca.y /= (double)n;
  ca.z /= (double)n;
  cb.x /= (double)n;
  cb.y /= (double)n;
  cb.z /= (double)n;

  for (int i = 0; i < n; ++i) {
    double ax = a[i].x - ca.x;
    double ay = a[i].y - ca.y;
    double az = a[i].z - ca.z;
    double bx = b[i].x - cb.x;
    double by = b[i].y - cb.y;
    double bz = b[i].z - cb.z;

    /* Cross-covariance Sigma = sum(b * a^T), mapping a -> b. */
    sxx += bx * ax;
    sxy += bx * ay;
    sxz += bx * az;
    syx += by * ax;
    syy += by * ay;
    syz += by * az;
    szx += bz * ax;
    szy += bz * ay;
    szz += bz * az;
  }

  double nmat[4][4];
  nmat[0][0] = sxx + syy + szz;
  nmat[0][1] = syz - szy;
  nmat[0][2] = szx - sxz;
  nmat[0][3] = sxy - syx;

  nmat[1][0] = syz - szy;
  nmat[1][1] = sxx - syy - szz;
  nmat[1][2] = sxy + syx;
  nmat[1][3] = szx + sxz;

  nmat[2][0] = szx - sxz;
  nmat[2][1] = sxy + syx;
  nmat[2][2] = -sxx + syy - szz;
  nmat[2][3] = syz + szy;

  nmat[3][0] = sxy - syx;
  nmat[3][1] = szx + sxz;
  nmat[3][2] = syz + szy;
  nmat[3][3] = -sxx - syy + szz;

  double q[4] = {1.0, 0.0, 0.0, 0.0};
  for (int it = 0; it < 32; ++it) {
    double nq[4];
    double norm;
    for (int r = 0; r < 4; ++r) {
      nq[r] = nmat[r][0] * q[0] + nmat[r][1] * q[1] + nmat[r][2] * q[2] + nmat[r][3] * q[3];
    }
    norm = sqrt(nq[0] * nq[0] + nq[1] * nq[1] + nq[2] * nq[2] + nq[3] * nq[3]);
    if (norm < 1e-12) {
      return 0;
    }
    for (int r = 0; r < 4; ++r) {
      q[r] = nq[r] / norm;
    }
  }

  double qw = q[0];
  double qx = q[1];
  double qy = q[2];
  double qz = q[3];

  double rr[3][3];
  rr[0][0] = 1.0 - 2.0 * (qy * qy + qz * qz);
  rr[0][1] = 2.0 * (qx * qy - qz * qw);
  rr[0][2] = 2.0 * (qx * qz + qy * qw);

  rr[1][0] = 2.0 * (qx * qy + qz * qw);
  rr[1][1] = 1.0 - 2.0 * (qx * qx + qz * qz);
  rr[1][2] = 2.0 * (qy * qz - qx * qw);

  rr[2][0] = 2.0 * (qx * qz - qy * qw);
  rr[2][1] = 2.0 * (qy * qz + qx * qw);
  rr[2][2] = 1.0 - 2.0 * (qx * qx + qy * qy);

  /* Horn can yield the opposite convention depending on Sigma definition. */
  t_ab->r[0][0] = rr[0][0];
  t_ab->r[0][1] = rr[1][0];
  t_ab->r[0][2] = rr[2][0];
  t_ab->r[1][0] = rr[0][1];
  t_ab->r[1][1] = rr[1][1];
  t_ab->r[1][2] = rr[2][1];
  t_ab->r[2][0] = rr[0][2];
  t_ab->r[2][1] = rr[1][2];
  t_ab->r[2][2] = rr[2][2];

  t_ab->t[0] = cb.x - (t_ab->r[0][0] * ca.x + t_ab->r[0][1] * ca.y + t_ab->r[0][2] * ca.z);
  t_ab->t[1] = cb.y - (t_ab->r[1][0] * ca.x + t_ab->r[1][1] * ca.y + t_ab->r[1][2] * ca.z);
  t_ab->t[2] = cb.z - (t_ab->r[2][0] * ca.x + t_ab->r[2][1] * ca.y + t_ab->r[2][2] * ca.z);

  return 1;
}

static double point_error(const SE3 *t, const Vec3 *a, const Vec3 *b) {
  Vec3 p = se3_transform_point(t, a);
  double dx = p.x - b->x;
  double dy = p.y - b->y;
  double dz = p.z - b->z;
  return sqrt(dx * dx + dy * dy + dz * dz);
}

int pose_estimate_rigid_3d3d(const Vec3 *a, const Vec3 *b, int n,
                             double ransac_thresh, int ransac_iters,
                             SE3 *t_ab, PoseStats *stats) {
  int best_inliers = 0;
  SE3 best_t;
  int *best_mask;
  int *tmp_mask;

  if (stats) {
    stats->inliers = 0;
    stats->rmse = 1e9;
  }
  if (!a || !b || n < 3 || !t_ab) {
    return 0;
  }

  best_mask = (int *)calloc((size_t)n, sizeof(int));
  tmp_mask = (int *)calloc((size_t)n, sizeof(int));
  if (!best_mask || !tmp_mask) {
    free(best_mask);
    free(tmp_mask);
    return 0;
  }

  if (estimate_horn(a, b, n, &best_t)) {
    for (int i = 0; i < n; ++i) {
      double e = point_error(&best_t, &a[i], &b[i]);
      if (e < ransac_thresh) {
        best_mask[i] = 1;
        best_inliers++;
      }
    }
  }

  for (int it = 0; it < ransac_iters; ++it) {
    int i0 = rand() % n;
    int i1 = rand() % n;
    int i2 = rand() % n;
    SE3 t;
    int inliers = 0;

    if (i0 == i1 || i0 == i2 || i1 == i2) {
      continue;
    }

    Vec3 sa[3] = {a[i0], a[i1], a[i2]};
    Vec3 sb[3] = {b[i0], b[i1], b[i2]};
    if (!estimate_horn(sa, sb, 3, &t)) {
      continue;
    }

    for (int i = 0; i < n; ++i) {
      double e = point_error(&t, &a[i], &b[i]);
      tmp_mask[i] = (e < ransac_thresh) ? 1 : 0;
      inliers += tmp_mask[i];
    }

    if (inliers > best_inliers) {
      best_inliers = inliers;
      best_t = t;
      memcpy(best_mask, tmp_mask, (size_t)n * sizeof(int));
    }
  }

  if (best_inliers < 6) {
    free(best_mask);
    free(tmp_mask);
    return 0;
  }

  Vec3 *in_a = (Vec3 *)malloc((size_t)best_inliers * sizeof(Vec3));
  Vec3 *in_b = (Vec3 *)malloc((size_t)best_inliers * sizeof(Vec3));
  if (!in_a || !in_b) {
    free(best_mask);
    free(tmp_mask);
    free(in_a);
    free(in_b);
    return 0;
  }

  int k = 0;
  for (int i = 0; i < n; ++i) {
    if (best_mask[i]) {
      in_a[k] = a[i];
      in_b[k] = b[i];
      ++k;
    }
  }

  if (!estimate_horn(in_a, in_b, k, &best_t)) {
    free(best_mask);
    free(tmp_mask);
    free(in_a);
    free(in_b);
    return 0;
  }

  double err2 = 0.0;
  int inliers = 0;
  for (int i = 0; i < n; ++i) {
    double e = point_error(&best_t, &a[i], &b[i]);
    if (e < ransac_thresh) {
      err2 += e * e;
      ++inliers;
    }
  }

  if (inliers < 6) {
    free(best_mask);
    free(tmp_mask);
    free(in_a);
    free(in_b);
    return 0;
  }

  *t_ab = best_t;
  if (stats) {
    stats->inliers = inliers;
    stats->rmse = sqrt(err2 / (double)inliers);
  }

  free(best_mask);
  free(tmp_mask);
  free(in_a);
  free(in_b);
  return 1;
}
