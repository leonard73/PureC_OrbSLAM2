#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
  double x;
  double y;
  double z;
  double ul;
  double vl;
  double ur;
  double vr;
} StereoObs;

typedef struct {
  double fx;
  double fy;
  double cx;
  double cy;
  double r[3][3];
  double t[3];
  double c[3];
} CameraParams;

static const char *arg_value(int argc, char **argv, const char *key) {
  for (int i = 1; i < argc - 1; ++i) {
    if (strcmp(argv[i], key) == 0) {
      return argv[i + 1];
    }
  }
  return NULL;
}

static int load_points(const char *path, StereoObs **out, int *count) {
  FILE *fp = fopen(path, "r");
  char line[1024];
  StereoObs *arr = NULL;
  int n = 0;
  int cap = 0;

  if (!fp) {
    return 0;
  }

  while (fgets(line, sizeof(line), fp)) {
    StereoObs o;
    int ok = 0;
    if (line[0] == '#') {
      continue;
    }
    if (sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf",
               &o.x, &o.y, &o.z, &o.ul, &o.vl, &o.ur, &o.vr) == 7) {
      ok = 1;
    } else if (sscanf(line, "%lf %lf %lf %lf %lf %lf %lf",
                      &o.x, &o.y, &o.z, &o.ul, &o.vl, &o.ur, &o.vr) == 7) {
      ok = 1;
    }
    if (!ok) {
      continue;
    }

    if (n == cap) {
      int new_cap = cap == 0 ? 256 : cap * 2;
      StereoObs *tmp = (StereoObs *)realloc(arr, (size_t)new_cap * sizeof(StereoObs));
      if (!tmp) {
        free(arr);
        fclose(fp);
        return 0;
      }
      arr = tmp;
      cap = new_cap;
    }

    arr[n++] = o;
  }

  fclose(fp);
  *out = arr;
  *count = n;
  return n >= 12;
}

static void jacobi_12(double a[12][12], double v[12][12], double d[12]) {
  double b[12], z[12];

  for (int i = 0; i < 12; ++i) {
    for (int j = 0; j < 12; ++j) {
      v[i][j] = (i == j) ? 1.0 : 0.0;
    }
    b[i] = d[i] = a[i][i];
    z[i] = 0.0;
  }

  for (int iter = 0; iter < 80; ++iter) {
    double sm = 0.0;
    for (int p = 0; p < 11; ++p) {
      for (int q = p + 1; q < 12; ++q) {
        sm += fabs(a[p][q]);
      }
    }
    if (sm < 1e-12) {
      break;
    }

    double tresh = (iter < 4) ? (0.2 * sm / (12.0 * 12.0)) : 0.0;

    for (int p = 0; p < 11; ++p) {
      for (int q = p + 1; q < 12; ++q) {
        double g = 100.0 * fabs(a[p][q]);
        if (iter > 4 && fabs(d[p]) + g == fabs(d[p]) && fabs(d[q]) + g == fabs(d[q])) {
          a[p][q] = 0.0;
          continue;
        }
        if (fabs(a[p][q]) <= tresh) {
          continue;
        }

        double h = d[q] - d[p];
        double t;
        if (fabs(h) + g == fabs(h)) {
          t = a[p][q] / h;
        } else {
          double theta = 0.5 * h / a[p][q];
          t = 1.0 / (fabs(theta) + sqrt(1.0 + theta * theta));
          if (theta < 0.0) {
            t = -t;
          }
        }

        double c = 1.0 / sqrt(1.0 + t * t);
        double s = t * c;
        double tau = s / (1.0 + c);
        h = t * a[p][q];
        z[p] -= h;
        z[q] += h;
        d[p] -= h;
        d[q] += h;
        a[p][q] = 0.0;

        for (int j = 0; j < p; ++j) {
          double g0 = a[j][p];
          double h0 = a[j][q];
          a[j][p] = g0 - s * (h0 + g0 * tau);
          a[j][q] = h0 + s * (g0 - h0 * tau);
        }
        for (int j = p + 1; j < q; ++j) {
          double g0 = a[p][j];
          double h0 = a[j][q];
          a[p][j] = g0 - s * (h0 + g0 * tau);
          a[j][q] = h0 + s * (g0 - h0 * tau);
        }
        for (int j = q + 1; j < 12; ++j) {
          double g0 = a[p][j];
          double h0 = a[q][j];
          a[p][j] = g0 - s * (h0 + g0 * tau);
          a[q][j] = h0 + s * (g0 - h0 * tau);
        }
        for (int j = 0; j < 12; ++j) {
          double g0 = v[j][p];
          double h0 = v[j][q];
          v[j][p] = g0 - s * (h0 + g0 * tau);
          v[j][q] = h0 + s * (g0 - h0 * tau);
        }
      }
    }

    for (int i = 0; i < 12; ++i) {
      b[i] += z[i];
      d[i] = b[i];
      z[i] = 0.0;
    }
  }
}

static int estimate_projection(const StereoObs *obs, int n, int use_left, double p[12]) {
  double ata[12][12] = {{0}};
  double eigvec[12][12];
  double eigval[12];

  for (int i = 0; i < n; ++i) {
    double x = obs[i].x;
    double y = obs[i].y;
    double z = obs[i].z;
    double u = use_left ? obs[i].ul : obs[i].ur;
    double v = use_left ? obs[i].vl : obs[i].vr;
    double r0[12] = {x, y, z, 1, 0, 0, 0, 0, -u * x, -u * y, -u * z, -u};
    double r1[12] = {0, 0, 0, 0, x, y, z, 1, -v * x, -v * y, -v * z, -v};

    for (int r = 0; r < 12; ++r) {
      for (int c = 0; c < 12; ++c) {
        ata[r][c] += r0[r] * r0[c] + r1[r] * r1[c];
      }
    }
  }

  jacobi_12(ata, eigvec, eigval);

  int min_idx = 0;
  for (int i = 1; i < 12; ++i) {
    if (eigval[i] < eigval[min_idx]) {
      min_idx = i;
    }
  }

  for (int i = 0; i < 12; ++i) {
    p[i] = eigvec[i][min_idx];
  }

  if (fabs(p[11]) < 1e-12) {
    return 0;
  }

  double s = (p[11] > 0.0) ? 1.0 : -1.0;
  for (int i = 0; i < 12; ++i) {
    p[i] *= s;
  }
  return 1;
}

static void normalize3(double v[3]) {
  double n = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (n < 1e-12) {
    return;
  }
  v[0] /= n;
  v[1] /= n;
  v[2] /= n;
}

static void cross3(const double a[3], const double b[3], double out[3]) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

static double dot3(const double a[3], const double b[3]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static int decompose_projection(const double p[12], CameraParams *cam) {
  double m1[3] = {p[0], p[1], p[2]};
  double m2[3] = {p[4], p[5], p[6]};
  double m3[3] = {p[8], p[9], p[10]};
  double p4[3] = {p[3], p[7], p[11]};
  double norm_m3 = sqrt(dot3(m3, m3));

  if (norm_m3 < 1e-12) {
    return 0;
  }

  double lambda = 1.0 / norm_m3;
  double r3[3] = {lambda * m3[0], lambda * m3[1], lambda * m3[2]};
  double cx = lambda * lambda * dot3(m1, m3);
  double cy = lambda * lambda * dot3(m2, m3);
  double fx2 = lambda * lambda * dot3(m1, m1) - cx * cx;
  double fy2 = lambda * lambda * dot3(m2, m2) - cy * cy;

  if (fx2 <= 1e-12 || fy2 <= 1e-12) {
    return 0;
  }

  cam->fx = sqrt(fx2);
  cam->fy = sqrt(fy2);
  cam->cx = cx;
  cam->cy = cy;

  double r1[3] = {
      (lambda * m1[0] - cx * r3[0]) / cam->fx,
      (lambda * m1[1] - cx * r3[1]) / cam->fx,
      (lambda * m1[2] - cx * r3[2]) / cam->fx,
  };
  normalize3(r1);

  double r2[3] = {
      (lambda * m2[0] - cy * r3[0]) / cam->fy,
      (lambda * m2[1] - cy * r3[1]) / cam->fy,
      (lambda * m2[2] - cy * r3[2]) / cam->fy,
  };

  double proj = dot3(r2, r1);
  r2[0] -= proj * r1[0];
  r2[1] -= proj * r1[1];
  r2[2] -= proj * r1[2];
  normalize3(r2);

  cross3(r1, r2, r3);
  normalize3(r3);

  cam->r[0][0] = r1[0];
  cam->r[0][1] = r1[1];
  cam->r[0][2] = r1[2];
  cam->r[1][0] = r2[0];
  cam->r[1][1] = r2[1];
  cam->r[1][2] = r2[2];
  cam->r[2][0] = r3[0];
  cam->r[2][1] = r3[1];
  cam->r[2][2] = r3[2];

  double p4s[3] = {lambda * p4[0], lambda * p4[1], lambda * p4[2]};
  cam->t[2] = p4s[2];
  cam->t[0] = (p4s[0] - cam->cx * cam->t[2]) / cam->fx;
  cam->t[1] = (p4s[1] - cam->cy * cam->t[2]) / cam->fy;

  cam->c[0] = -(cam->r[0][0] * cam->t[0] + cam->r[1][0] * cam->t[1] + cam->r[2][0] * cam->t[2]);
  cam->c[1] = -(cam->r[0][1] * cam->t[0] + cam->r[1][1] * cam->t[1] + cam->r[2][1] * cam->t[2]);
  cam->c[2] = -(cam->r[0][2] * cam->t[0] + cam->r[1][2] * cam->t[1] + cam->r[2][2] * cam->t[2]);

  return 1;
}

int main(int argc, char **argv) {
  const char *points = arg_value(argc, argv, "--points");
  const char *out = arg_value(argc, argv, "--out");

  if (!points || !out) {
    printf("Usage: stereo_calib --points calib_points.txt --out calib.txt\n");
    printf("Input rows: X Y Z u_left v_left u_right v_right\n");
    return 1;
  }

  StereoObs *obs = NULL;
  int n = 0;
  if (!load_points(points, &obs, &n)) {
    fprintf(stderr, "failed to load calibration points (need >=12 valid rows): %s\n", points);
    return 1;
  }

  double pl[12];
  double pr[12];
  CameraParams lcam;
  CameraParams rcam;

  if (!estimate_projection(obs, n, 1, pl) || !estimate_projection(obs, n, 0, pr)) {
    free(obs);
    fprintf(stderr, "projection estimation failed\n");
    return 1;
  }

  if (!decompose_projection(pl, &lcam) || !decompose_projection(pr, &rcam)) {
    free(obs);
    fprintf(stderr, "projection decomposition failed\n");
    return 1;
  }

  double dx = rcam.c[0] - lcam.c[0];
  double dy = rcam.c[1] - lcam.c[1];
  double dz = rcam.c[2] - lcam.c[2];
  double baseline = sqrt(dx * dx + dy * dy + dz * dz);

  FILE *fp = fopen(out, "w");
  if (!fp) {
    free(obs);
    fprintf(stderr, "failed to write: %s\n", out);
    return 1;
  }

  fprintf(fp, "fx %.9f\n", lcam.fx);
  fprintf(fp, "fy %.9f\n", lcam.fy);
  fprintf(fp, "cx %.9f\n", lcam.cx);
  fprintf(fp, "cy %.9f\n", lcam.cy);
  fprintf(fp, "baseline %.9f\n", baseline);
  fclose(fp);

  printf("calibration generated: %s\n", out);
  printf("left  fx=%.6f fy=%.6f cx=%.6f cy=%.6f\n", lcam.fx, lcam.fy, lcam.cx, lcam.cy);
  printf("right fx=%.6f fy=%.6f cx=%.6f cy=%.6f\n", rcam.fx, rcam.fy, rcam.cx, rcam.cy);
  printf("baseline=%.6f meters\n", baseline);

  free(obs);
  return 0;
}
