#ifndef SVO_IMAGE_H
#define SVO_IMAGE_H

#include "common.h"

typedef struct {
  int width;
  int height;
  uint8_t *data;
} GrayImage;

SvoStatus image_load_pgm(const char *path, GrayImage *img);
void image_free(GrayImage *img);
uint8_t image_get(const GrayImage *img, int x, int y);

#endif
