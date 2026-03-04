#ifndef SVO_TRACKING_H
#define SVO_TRACKING_H

#include "common.h"
#include "frame.h"
#include "matcher.h"
#include "pose.h"

typedef enum {
  TRACKING_INIT = 0,
  TRACKING_OK = 1,
  TRACKING_LOST = 2
} TrackingState;

typedef struct {
  TrackingState state;
  Frame prev;
  int has_prev;
  SE3 t_cw;
  double last_rmse;
  int last_inliers;
} Tracker;

void tracker_init(Tracker *tracker);
void tracker_release(Tracker *tracker);
int tracker_track(Tracker *tracker, const Frame *curr);

#endif
