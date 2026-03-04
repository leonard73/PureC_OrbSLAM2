#include "dataset.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int path_exists(const char *path) {
  FILE *fp = fopen(path, "rb");
  if (!fp) {
    return 0;
  }
  fclose(fp);
  return 1;
}

static void join_path(char *out, size_t n, const char *a, const char *b) {
  size_t la = strlen(a);
  if (la > 0 && a[la - 1] == '/') {
    snprintf(out, n, "%s%s", a, b);
  } else {
    snprintf(out, n, "%s/%s", a, b);
  }
}

static void parent_dir(const char *path, char *out, size_t n) {
  const char *slash = strrchr(path, '/');
  if (!slash) {
    snprintf(out, n, ".");
    return;
  }
  size_t len = (size_t)(slash - path);
  if (len >= n) {
    len = n - 1;
  }
  memcpy(out, path, len);
  out[len] = '\0';
}

static int ensure_capacity(StereoSequence *seq, int need) {
  int cap = seq->capacity > 0 ? seq->capacity : 0;
  if (cap >= need) {
    return 1;
  }
  if (cap == 0) {
    cap = 1024;
  }
  while (cap < need) {
    cap *= 2;
  }
  StereoSample *nptr = (StereoSample *)realloc(seq->samples, (size_t)cap * sizeof(StereoSample));
  if (!nptr) {
    return 0;
  }
  seq->samples = nptr;
  seq->capacity = cap;
  return 1;
}

static int seq_push(StereoSequence *seq, const StereoSample *s) {
  if (!ensure_capacity(seq, seq->count + 1)) {
    return 0;
  }
  seq->samples[seq->count++] = *s;
  return 1;
}

void dataset_sequence_free(StereoSequence *seq) {
  if (!seq) {
    return;
  }
  free(seq->samples);
  seq->samples = NULL;
  seq->count = 0;
  seq->capacity = 0;
}

int dataset_load_generic_list(const char *sequence_file, StereoSequence *seq) {
  FILE *fp = fopen(sequence_file, "r");
  char line[2048];
  char base[SVO_PATH_MAX];

  seq->samples = NULL;
  seq->count = 0;
  seq->capacity = 0;

  if (!fp) {
    return 0;
  }

  parent_dir(sequence_file, base, sizeof(base));

  while (fgets(line, sizeof(line), fp)) {
    StereoSample s;
    char l[SVO_PATH_MAX];
    char r[SVO_PATH_MAX];
    char left_abs[SVO_PATH_MAX];
    char right_abs[SVO_PATH_MAX];

    if (line[0] == '#') {
      continue;
    }
    if (sscanf(line, "%lf %511s %511s", &s.timestamp, l, r) != 3) {
      continue;
    }

    if (l[0] == '/') {
      snprintf(left_abs, sizeof(left_abs), "%s", l);
    } else {
      join_path(left_abs, sizeof(left_abs), base, l);
    }

    if (r[0] == '/') {
      snprintf(right_abs, sizeof(right_abs), "%s", r);
    } else {
      join_path(right_abs, sizeof(right_abs), base, r);
    }

    snprintf(s.left_path, sizeof(s.left_path), "%s", left_abs);
    snprintf(s.right_path, sizeof(s.right_path), "%s", right_abs);

    if (!seq_push(seq, &s)) {
      fclose(fp);
      dataset_sequence_free(seq);
      return 0;
    }
  }

  fclose(fp);
  return seq->count > 0;
}

int dataset_load_kitti(const char *dataset_root, const char *times_file,
                       StereoSequence *seq) {
  FILE *fp = fopen(times_file, "r");
  char line[256];
  int idx = 0;

  seq->samples = NULL;
  seq->count = 0;
  seq->capacity = 0;
  if (!fp) {
    return 0;
  }

  while (fgets(line, sizeof(line), fp)) {
    StereoSample s;
    char left_pgm[SVO_PATH_MAX];
    char right_pgm[SVO_PATH_MAX];
    char left_png[SVO_PATH_MAX];
    char right_png[SVO_PATH_MAX];

    if (sscanf(line, "%lf", &s.timestamp) != 1) {
      continue;
    }

    snprintf(left_pgm, sizeof(left_pgm), "%s/image_0/%06d.pgm", dataset_root, idx);
    snprintf(right_pgm, sizeof(right_pgm), "%s/image_1/%06d.pgm", dataset_root, idx);
    snprintf(left_png, sizeof(left_png), "%s/image_0/%06d.png", dataset_root, idx);
    snprintf(right_png, sizeof(right_png), "%s/image_1/%06d.png", dataset_root, idx);

    if (path_exists(left_pgm) && path_exists(right_pgm)) {
      snprintf(s.left_path, sizeof(s.left_path), "%s", left_pgm);
      snprintf(s.right_path, sizeof(s.right_path), "%s", right_pgm);
    } else {
      snprintf(s.left_path, sizeof(s.left_path), "%s", left_png);
      snprintf(s.right_path, sizeof(s.right_path), "%s", right_png);
    }

    if (!seq_push(seq, &s)) {
      fclose(fp);
      dataset_sequence_free(seq);
      return 0;
    }

    idx++;
  }

  fclose(fp);
  return seq->count > 0;
}

typedef struct {
  double ts;
  char file[SVO_PATH_MAX];
} CsvSample;

static int load_euroc_csv(const char *csv_path, CsvSample **out, int *count, char *img_base, size_t img_base_n) {
  FILE *fp = fopen(csv_path, "r");
  char line[1024];
  CsvSample *items = NULL;
  int n = 0;
  int cap = 0;
  char dir[SVO_PATH_MAX];

  if (!fp) {
    return 0;
  }

  parent_dir(csv_path, dir, sizeof(dir));
  join_path(img_base, img_base_n, dir, "data");

  while (fgets(line, sizeof(line), fp)) {
    CsvSample s;
    char file[SVO_PATH_MAX];
    if (line[0] == '#') {
      continue;
    }
    if (sscanf(line, "%lf,%511s", &s.ts, file) != 2) {
      continue;
    }
    if (n == cap) {
      int new_cap = (cap == 0) ? 1024 : cap * 2;
      CsvSample *tmp = (CsvSample *)realloc(items, (size_t)new_cap * sizeof(CsvSample));
      if (!tmp) {
        free(items);
        fclose(fp);
        return 0;
      }
      items = tmp;
      cap = new_cap;
    }
    snprintf(items[n].file, sizeof(items[n].file), "%s", file);
    items[n].ts = s.ts * 1e-9;
    n++;
  }

  fclose(fp);
  *out = items;
  *count = n;
  return n > 0;
}

int dataset_load_euroc(const char *dataset_root,
                       const char *left_csv,
                       const char *right_csv,
                       StereoSequence *seq) {
  CsvSample *left = NULL;
  CsvSample *right = NULL;
  int n_left = 0;
  int n_right = 0;
  char left_base[SVO_PATH_MAX];
  char right_base[SVO_PATH_MAX];

  (void)dataset_root;

  seq->samples = NULL;
  seq->count = 0;
  seq->capacity = 0;

  if (!load_euroc_csv(left_csv, &left, &n_left, left_base, sizeof(left_base))) {
    return 0;
  }
  if (!load_euroc_csv(right_csv, &right, &n_right, right_base, sizeof(right_base))) {
    free(left);
    return 0;
  }

  int n = n_left < n_right ? n_left : n_right;
  for (int i = 0; i < n; ++i) {
    StereoSample s;
    s.timestamp = left[i].ts;
    join_path(s.left_path, sizeof(s.left_path), left_base, left[i].file);
    join_path(s.right_path, sizeof(s.right_path), right_base, right[i].file);

    if (!seq_push(seq, &s)) {
      free(left);
      free(right);
      dataset_sequence_free(seq);
      return 0;
    }
  }

  free(left);
  free(right);
  return seq->count > 0;
}
