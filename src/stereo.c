#include "stereo.h"

#include <limits.h>

static int patch_sad(const GrayImage *a, const GrayImage *b,
                     int ax, int ay, int bx, int by, int radius) {
  int sad = 0;
  for (int y = -radius; y <= radius; ++y) {
    for (int x = -radius; x <= radius; ++x) {
      int va = image_get(a, ax + x, ay + y);
      int vb = image_get(b, bx + x, by + y);
      int d = va - vb;
      if (d < 0) {
        d = -d;
      }
      sad += d;
    }
  }
  return sad;
}

void stereo_match_and_triangulate(const GrayImage *left, const GrayImage *right,
                                  const StereoCamera *cam,
                                  const FeatureSet *left_features,
                                  StereoPointSet *out) {
  const int patch_r = 2;
  const int max_disp = 128;

  out->count = 0;
  if (!left || !right || !cam || !left_features) {
    return;
  }

  for (int i = 0; i < left_features->count && out->count < SVO_MAX_FEATURES; ++i) {
    const Feature *f = &left_features->items[i];
    int x = f->x;
    int y = f->y;
    int best_xr = -1;
    int best_cost = INT_MAX;
    int second_cost = INT_MAX;

    if (x < patch_r + 2 || y < patch_r + 1 ||
        x >= left->width - patch_r - 1 || y >= left->height - patch_r - 1) {
      continue;
    }

    int min_xr = x - max_disp;
    if (min_xr < patch_r + 1) {
      min_xr = patch_r + 1;
    }

    for (int yr = y - 1; yr <= y + 1; ++yr) {
      if (yr < patch_r || yr >= right->height - patch_r) {
        continue;
      }
      for (int xr = x - 1; xr >= min_xr; --xr) {
        if (xr < patch_r || xr >= right->width - patch_r) {
          continue;
        }
        int cost = patch_sad(left, right, x, y, xr, yr, patch_r);
        if (cost < best_cost) {
          second_cost = best_cost;
          best_cost = cost;
          best_xr = xr;
        } else if (cost < second_cost) {
          second_cost = cost;
        }
      }
    }

    if (best_xr < 0 || best_cost > 2500 || (double)best_cost > 0.9 * (double)second_cost) {
      continue;
    }

    double disp = (double)x - (double)best_xr;
    if (disp <= 0.5) {
      continue;
    }

    double z = cam->fx * cam->baseline / disp;
    if (z < 0.1 || z > 80.0) {
      continue;
    }

    StereoPoint *sp = &out->items[out->count++];
    sp->left_idx = i;
    sp->right_idx = best_xr;
    sp->disparity = disp;
    sp->p3d.x = ((double)x - cam->cx) * z / cam->fx;
    sp->p3d.y = ((double)y - cam->cy) * z / cam->fy;
    sp->p3d.z = z;
  }
}
