#include "vo.h"

#include "frame.h"
#include "tracking.h"

#include <stdio.h>

int vo_run_sequence(const VoConfig *cfg,
                    const StereoSequence *seq,
                    const char *trajectory_out_path) {
  Tracker tracker;
  FILE *traj;

  if (!cfg || !seq || seq->count <= 0 || !trajectory_out_path) {
    return 0;
  }

  traj = fopen(trajectory_out_path, "w");
  if (!traj) {
    return 0;
  }

  tracker_init(&tracker);

  fprintf(traj, "# timestamp tx ty tz state inliers rmse\n");

  for (int i = 0; i < seq->count; ++i) {
    Frame f;
    Vec3 c_w;

    frame_init(&f);
    if (!frame_build_stereo(&f, i, seq->samples[i].timestamp,
                            seq->samples[i].left_path,
                            seq->samples[i].right_path,
                            &cfg->cam)) {
      fprintf(stderr, "[WARN] frame %d failed to load/process: %s | %s\n",
              i, seq->samples[i].left_path, seq->samples[i].right_path);
      frame_release(&f);
      continue;
    }

    if (!tracker_track(&tracker, &f)) {
      frame_release(&f);
      tracker_release(&tracker);
      fclose(traj);
      return 0;
    }

    se3_camera_center_world(&tracker.t_cw, &c_w);
    fprintf(traj, "%.9f %.6f %.6f %.6f %d %d %.6f\n",
            f.timestamp,
            c_w.x, c_w.y, c_w.z,
            (int)tracker.state,
            tracker.last_inliers,
            tracker.last_rmse);

    if ((i + 1) % 20 == 0 || i + 1 == seq->count) {
      printf("processed %d/%d frames\n", i + 1, seq->count);
    }

    frame_release(&f);
  }

  tracker_release(&tracker);
  fclose(traj);
  return 1;
}
