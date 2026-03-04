#include "svo_features.h"

#include <stdlib.h>
#include <string.h>

#define FAST_RADIUS 3
#define FAST_THRESH 20
#define FAST_ARC 9
#define EDGE_MARGIN 20

typedef struct {
  int x;
  int y;
  int score;
} Candidate;

static const int kCircleX[16] = {0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3, -3, -3, -2, -1};
static const int kCircleY[16] = {-3, -3, -2, -1, 0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3};

static int pattern_ready = 0;
static int16_t p_dx1[SVO_DESC_BITS], p_dy1[SVO_DESC_BITS];
static int16_t p_dx2[SVO_DESC_BITS], p_dy2[SVO_DESC_BITS];

static void init_brief_pattern(void) {
  uint32_t seed = 0x12345u;
  for (int i = 0; i < SVO_DESC_BITS; ++i) {
    seed = seed * 1664525u + 1013904223u;
    p_dx1[i] = (int16_t)((seed % 31) - 15);
    seed = seed * 1664525u + 1013904223u;
    p_dy1[i] = (int16_t)((seed % 31) - 15);
    seed = seed * 1664525u + 1013904223u;
    p_dx2[i] = (int16_t)((seed % 31) - 15);
    seed = seed * 1664525u + 1013904223u;
    p_dy2[i] = (int16_t)((seed % 31) - 15);
  }
  pattern_ready = 1;
}

static int fast_corner_score(const GrayImage *img, int x, int y) {
  int bright[16];
  int dark[16];
  int p = image_get(img, x, y);
  int best = 0;

  for (int i = 0; i < 16; ++i) {
    int v = image_get(img, x + kCircleX[i], y + kCircleY[i]);
    bright[i] = (v > p + FAST_THRESH);
    dark[i] = (v < p - FAST_THRESH);
  }

  for (int s = 0; s < 16; ++s) {
    int cb = 0;
    int cd = 0;
    int min_d = 255;
    for (int k = 0; k < FAST_ARC; ++k) {
      int idx = (s + k) & 15;
      int v = image_get(img, x + kCircleX[idx], y + kCircleY[idx]);
      int d = v - p;
      if (d < 0) {
        d = -d;
      }
      if (d < min_d) {
        min_d = d;
      }
      cb += bright[idx];
      cd += dark[idx];
    }
    if (cb == FAST_ARC || cd == FAST_ARC) {
      if (min_d > best) {
        best = min_d;
      }
    }
  }

  return best;
}

static int cmp_candidate_desc(const void *a, const void *b) {
  const Candidate *ca = (const Candidate *)a;
  const Candidate *cb = (const Candidate *)b;
  return cb->score - ca->score;
}

static void compute_brief(const GrayImage *img, Feature *f) {
  memset(f->desc, 0, sizeof(f->desc));
  for (int bit = 0; bit < SVO_DESC_BITS; ++bit) {
    int x1 = f->x + p_dx1[bit];
    int y1 = f->y + p_dy1[bit];
    int x2 = f->x + p_dx2[bit];
    int y2 = f->y + p_dy2[bit];
    uint8_t v1 = image_get(img, x1, y1);
    uint8_t v2 = image_get(img, x2, y2);
    if (v1 < v2) {
      f->desc[bit >> 3] |= (uint8_t)(1u << (bit & 7));
    }
  }
}

void features_detect_and_describe(const GrayImage *img, FeatureSet *out) {
  int w;
  int h;
  int *scores;
  Candidate *cands;
  int cand_n = 0;

  out->count = 0;
  if (!img || !img->data) {
    return;
  }
  if (!pattern_ready) {
    init_brief_pattern();
  }

  w = img->width;
  h = img->height;
  scores = (int *)calloc((size_t)w * (size_t)h, sizeof(int));
  cands = (Candidate *)malloc((size_t)w * (size_t)h * sizeof(Candidate));
  if (!scores || !cands) {
    free(scores);
    free(cands);
    return;
  }

  for (int y = EDGE_MARGIN; y < h - EDGE_MARGIN; ++y) {
    for (int x = EDGE_MARGIN; x < w - EDGE_MARGIN; ++x) {
      int s = fast_corner_score(img, x, y);
      scores[y * w + x] = s;
    }
  }

  for (int y = EDGE_MARGIN; y < h - EDGE_MARGIN; ++y) {
    for (int x = EDGE_MARGIN; x < w - EDGE_MARGIN; ++x) {
      int s = scores[y * w + x];
      if (s <= 0) {
        continue;
      }
      int is_max = 1;
      for (int yy = -1; yy <= 1 && is_max; ++yy) {
        for (int xx = -1; xx <= 1; ++xx) {
          if (xx == 0 && yy == 0) {
            continue;
          }
          if (scores[(y + yy) * w + (x + xx)] > s) {
            is_max = 0;
            break;
          }
        }
      }
      if (is_max) {
        cands[cand_n].x = x;
        cands[cand_n].y = y;
        cands[cand_n].score = s;
        ++cand_n;
      }
    }
  }

  qsort(cands, (size_t)cand_n, sizeof(Candidate), cmp_candidate_desc);

  int cells_x = 8;
  int cells_y = 6;
  int per_cell = (SVO_MAX_FEATURES / (cells_x * cells_y)) + 1;
  int cell_counts[48];
  memset(cell_counts, 0, sizeof(cell_counts));

  for (int i = 0; i < cand_n && out->count < SVO_MAX_FEATURES; ++i) {
    int cx = (cands[i].x * cells_x) / w;
    int cy = (cands[i].y * cells_y) / h;
    if (cx < 0) {
      cx = 0;
    }
    if (cx >= cells_x) {
      cx = cells_x - 1;
    }
    if (cy < 0) {
      cy = 0;
    }
    if (cy >= cells_y) {
      cy = cells_y - 1;
    }
    int cidx = cy * cells_x + cx;
    if (cell_counts[cidx] >= per_cell) {
      continue;
    }

    Feature *f = &out->items[out->count++];
    f->x = cands[i].x;
    f->y = cands[i].y;
    f->score = cands[i].score;
    compute_brief(img, f);
    cell_counts[cidx]++;
  }

  free(scores);
  free(cands);
}
