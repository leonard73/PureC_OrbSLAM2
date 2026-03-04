#include "frame.h"

#include <string.h>

void frame_init(Frame *f) {
  memset(f, 0, sizeof(*f));
}

void frame_release(Frame *f) {
  if (!f) {
    return;
  }
  image_free(&f->left);
  image_free(&f->right);
  memset(&f->features, 0, sizeof(f->features));
  memset(&f->stereo_points, 0, sizeof(f->stereo_points));
}

int frame_build_stereo(Frame *f, int id, double timestamp,
                       const char *left_path, const char *right_path,
                       const StereoCamera *cam) {
  frame_release(f);
  f->id = id;
  f->timestamp = timestamp;

  if (image_load_pgm(left_path, &f->left) != SVO_OK) {
    return 0;
  }
  if (image_load_pgm(right_path, &f->right) != SVO_OK) {
    frame_release(f);
    return 0;
  }

  features_detect_and_describe(&f->left, &f->features);
  stereo_match_and_triangulate(&f->left, &f->right, cam, &f->features, &f->stereo_points);
  return 1;
}

int frame_lookup_3d(const Frame *f, int left_feature_idx, Vec3 *p3d) {
  if (!f || !p3d) {
    return 0;
  }

  for (int i = 0; i < f->stereo_points.count; ++i) {
    if (f->stereo_points.items[i].left_idx == left_feature_idx) {
      *p3d = f->stereo_points.items[i].p3d;
      return 1;
    }
  }
  return 0;
}
