#include "tracking.h"

#include <stdlib.h>
#include <string.h>

static int clone_image(const GrayImage *src, GrayImage *dst) {
  size_t n;
  dst->width = src->width;
  dst->height = src->height;
  n = (size_t)src->width * (size_t)src->height;
  dst->data = (uint8_t *)malloc(n);
  if (!dst->data) {
    dst->width = 0;
    dst->height = 0;
    return 0;
  }
  memcpy(dst->data, src->data, n);
  return 1;
}

static int frame_clone(const Frame *src, Frame *dst) {
  frame_release(dst);
  dst->id = src->id;
  dst->timestamp = src->timestamp;
  dst->features = src->features;
  dst->stereo_points = src->stereo_points;
  if (!clone_image(&src->left, &dst->left)) {
    frame_release(dst);
    return 0;
  }
  if (!clone_image(&src->right, &dst->right)) {
    frame_release(dst);
    return 0;
  }
  return 1;
}

void tracker_init(Tracker *tracker) {
  memset(tracker, 0, sizeof(*tracker));
  tracker->state = TRACKING_INIT;
  frame_init(&tracker->prev);
  se3_identity(&tracker->t_cw);
}

void tracker_release(Tracker *tracker) {
  frame_release(&tracker->prev);
  tracker->has_prev = 0;
}

int tracker_track(Tracker *tracker, const Frame *curr) {
  MatchSet matches;
  Vec3 prev_pts[SVO_MAX_TRACKED];
  Vec3 curr_pts[SVO_MAX_TRACKED];
  int pair_count = 0;

  if (!tracker->has_prev) {
    if (!frame_clone(curr, &tracker->prev)) {
      return 0;
    }
    tracker->has_prev = 1;
    tracker->state = TRACKING_INIT;
    tracker->last_inliers = 0;
    tracker->last_rmse = 0.0;
    return 1;
  }

  matcher_bruteforce_ratio(&tracker->prev.features, &curr->features, 80, 0.8, &matches);

  for (int i = 0; i < matches.count && pair_count < SVO_MAX_TRACKED; ++i) {
    Vec3 p_prev;
    Vec3 p_curr;
    int idx_prev = matches.items[i].idx_a;
    int idx_curr = matches.items[i].idx_b;

    if (!frame_lookup_3d(&tracker->prev, idx_prev, &p_prev)) {
      continue;
    }
    if (!frame_lookup_3d(curr, idx_curr, &p_curr)) {
      continue;
    }

    prev_pts[pair_count] = p_prev;
    curr_pts[pair_count] = p_curr;
    pair_count++;
  }

  if (pair_count >= 8) {
    SE3 t_cp;
    PoseStats stats;
    if (pose_estimate_rigid_3d3d(prev_pts, curr_pts, pair_count,
                                 0.12, 120, &t_cp, &stats) &&
        stats.inliers >= 20) {
      SE3 t_new;
      se3_compose(&t_cp, &tracker->t_cw, &t_new);
      tracker->t_cw = t_new;
      tracker->state = TRACKING_OK;
      tracker->last_inliers = stats.inliers;
      tracker->last_rmse = stats.rmse;
    } else {
      tracker->state = TRACKING_LOST;
      tracker->last_inliers = stats.inliers;
      tracker->last_rmse = stats.rmse;
    }
  } else {
    tracker->state = TRACKING_LOST;
    tracker->last_inliers = 0;
    tracker->last_rmse = 1e9;
  }

  if (!frame_clone(curr, &tracker->prev)) {
    return 0;
  }

  return 1;
}
