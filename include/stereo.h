#ifndef SVO_STEREO_H
#define SVO_STEREO_H

#include "common.h"
#include "svo_features.h"
#include "image.h"

typedef struct {
  double fx;
  double fy;
  double cx;
  double cy;
  double baseline;
} StereoCamera;

typedef struct {
  int left_idx;
  int right_idx;
  double disparity;
  Vec3 p3d;
} StereoPoint;

typedef struct {
  StereoPoint items[SVO_MAX_FEATURES];
  int count;
} StereoPointSet;

void stereo_match_and_triangulate(const GrayImage *left, const GrayImage *right,
                                  const StereoCamera *cam,
                                  const FeatureSet *left_features,
                                  StereoPointSet *out);

#endif
