#include "matcher.h"

static uint8_t kPopcountLut[256];
static int lut_ready = 0;

static void init_lut(void) {
  for (int i = 0; i < 256; ++i) {
    uint8_t c = 0;
    uint8_t v = (uint8_t)i;
    while (v) {
      v &= (uint8_t)(v - 1);
      ++c;
    }
    kPopcountLut[i] = c;
  }
  lut_ready = 1;
}

int hamming_distance(const uint8_t *a, const uint8_t *b, int bytes) {
  int d = 0;
  if (!lut_ready) {
    init_lut();
  }
  for (int i = 0; i < bytes; ++i) {
    d += kPopcountLut[(uint8_t)(a[i] ^ b[i])];
  }
  return d;
}

void matcher_bruteforce_ratio(const FeatureSet *a, const FeatureSet *b,
                              int max_dist, double ratio, MatchSet *out) {
  out->count = 0;
  if (!a || !b) {
    return;
  }

  for (int i = 0; i < a->count && out->count < SVO_MAX_MATCHES; ++i) {
    int best_idx = -1;
    int best = 1000000;
    int second = 1000000;

    for (int j = 0; j < b->count; ++j) {
      int d = hamming_distance(a->items[i].desc, b->items[j].desc, SVO_DESC_BYTES);
      if (d < best) {
        second = best;
        best = d;
        best_idx = j;
      } else if (d < second) {
        second = d;
      }
    }

    if (best_idx >= 0 && best <= max_dist && (double)best < ratio * (double)second) {
      out->items[out->count].idx_a = i;
      out->items[out->count].idx_b = best_idx;
      out->items[out->count].dist = best;
      out->count++;
    }
  }
}
