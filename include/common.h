#ifndef SVO_COMMON_H
#define SVO_COMMON_H

#include <stddef.h>
#include <stdint.h>

#define SVO_MAX_FEATURES 2000
#define SVO_DESC_BYTES 32
#define SVO_DESC_BITS (SVO_DESC_BYTES * 8)
#define SVO_MAX_MATCHES 4000
#define SVO_MAX_TRACKED 2000

typedef struct {
  double x;
  double y;
} Vec2;

typedef struct {
  double x;
  double y;
  double z;
} Vec3;

typedef struct {
  double r[3][3];
  double t[3];
} SE3;

typedef enum {
  SVO_OK = 0,
  SVO_ERR_IO = -1,
  SVO_ERR_FORMAT = -2,
  SVO_ERR_MEMORY = -3,
  SVO_ERR_INVALID = -4
} SvoStatus;

#endif
