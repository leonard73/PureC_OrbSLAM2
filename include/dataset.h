#ifndef SVO_DATASET_H
#define SVO_DATASET_H

#include "common.h"

#define SVO_PATH_MAX 512
#define SVO_MAX_FRAMES 100000

typedef struct {
  double timestamp;
  char left_path[SVO_PATH_MAX];
  char right_path[SVO_PATH_MAX];
} StereoSample;

typedef struct {
  StereoSample *samples;
  int count;
  int capacity;
} StereoSequence;

void dataset_sequence_free(StereoSequence *seq);
int dataset_load_generic_list(const char *sequence_file, StereoSequence *seq);
int dataset_load_kitti(const char *dataset_root, const char *times_file,
                       StereoSequence *seq);
int dataset_load_euroc(const char *dataset_root,
                       const char *left_csv,
                       const char *right_csv,
                       StereoSequence *seq);

#endif
