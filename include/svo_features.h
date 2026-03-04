#ifndef SVO_SVO_FEATURES_H
#define SVO_SVO_FEATURES_H

#include "common.h"
#include "image.h"

typedef struct {
  int x;
  int y;
  int score;
  uint8_t desc[SVO_DESC_BYTES];
} Feature;

typedef struct {
  Feature items[SVO_MAX_FEATURES];
  int count;
} FeatureSet;

void features_detect_and_describe(const GrayImage *img, FeatureSet *out);

#endif
