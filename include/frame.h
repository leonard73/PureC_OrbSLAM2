#ifndef SVO_FRAME_H
#define SVO_FRAME_H

#include "common.h"
#include "svo_features.h"
#include "image.h"
#include "stereo.h"

typedef struct {
  int id;
  double timestamp;
  GrayImage left;
  GrayImage right;
  FeatureSet features;
  StereoPointSet stereo_points;
} Frame;

void frame_init(Frame *f);
void frame_release(Frame *f);
int frame_build_stereo(Frame *f, int id, double timestamp,
                       const char *left_path, const char *right_path,
                       const StereoCamera *cam);

int frame_lookup_3d(const Frame *f, int left_feature_idx, Vec3 *p3d);

#endif
