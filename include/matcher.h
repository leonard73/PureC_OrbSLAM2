#ifndef SVO_MATCHER_H
#define SVO_MATCHER_H

#include "common.h"
#include "svo_features.h"

typedef struct {
  int idx_a;
  int idx_b;
  int dist;
} Match;

typedef struct {
  Match items[SVO_MAX_MATCHES];
  int count;
} MatchSet;

int hamming_distance(const uint8_t *a, const uint8_t *b, int bytes);
void matcher_bruteforce_ratio(const FeatureSet *a, const FeatureSet *b,
                              int max_dist, double ratio, MatchSet *out);

#endif
