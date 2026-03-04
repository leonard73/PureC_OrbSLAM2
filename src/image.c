#include "image.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int read_token(FILE *fp, char *buf, size_t n) {
  int c;
  size_t k = 0;

  do {
    c = fgetc(fp);
    if (c == '#') {
      while (c != '\n' && c != EOF) {
        c = fgetc(fp);
      }
    }
  } while (isspace(c));

  if (c == EOF) {
    return 0;
  }

  while (c != EOF && !isspace(c)) {
    if (k + 1 < n) {
      buf[k++] = (char)c;
    }
    c = fgetc(fp);
  }
  buf[k] = '\0';
  return k > 0;
}

SvoStatus image_load_pgm(const char *path, GrayImage *img) {
  FILE *fp;
  char tok[64];
  int w;
  int h;
  int maxv;
  int binary;

  if (!path || !img) {
    return SVO_ERR_INVALID;
  }

  img->width = 0;
  img->height = 0;
  img->data = NULL;

  fp = fopen(path, "rb");
  if (!fp) {
    return SVO_ERR_IO;
  }

  if (!read_token(fp, tok, sizeof(tok))) {
    fclose(fp);
    return SVO_ERR_FORMAT;
  }

  if (strcmp(tok, "P5") == 0) {
    binary = 1;
  } else if (strcmp(tok, "P2") == 0) {
    binary = 0;
  } else {
    fclose(fp);
    return SVO_ERR_FORMAT;
  }

  if (!read_token(fp, tok, sizeof(tok))) {
    fclose(fp);
    return SVO_ERR_FORMAT;
  }
  w = atoi(tok);

  if (!read_token(fp, tok, sizeof(tok))) {
    fclose(fp);
    return SVO_ERR_FORMAT;
  }
  h = atoi(tok);

  if (!read_token(fp, tok, sizeof(tok))) {
    fclose(fp);
    return SVO_ERR_FORMAT;
  }
  maxv = atoi(tok);

  if (w <= 0 || h <= 0 || maxv <= 0 || maxv > 255) {
    fclose(fp);
    return SVO_ERR_FORMAT;
  }

  img->data = (uint8_t *)malloc((size_t)w * (size_t)h);
  if (!img->data) {
    fclose(fp);
    return SVO_ERR_MEMORY;
  }
  img->width = w;
  img->height = h;

  if (binary) {
    size_t got = fread(img->data, 1, (size_t)w * (size_t)h, fp);
    if (got != (size_t)w * (size_t)h) {
      image_free(img);
      fclose(fp);
      return SVO_ERR_IO;
    }
  } else {
    for (int i = 0; i < w * h; ++i) {
      if (!read_token(fp, tok, sizeof(tok))) {
        image_free(img);
        fclose(fp);
        return SVO_ERR_FORMAT;
      }
      int v = atoi(tok);
      if (v < 0) {
        v = 0;
      }
      if (v > 255) {
        v = 255;
      }
      img->data[i] = (uint8_t)v;
    }
  }

  fclose(fp);
  return SVO_OK;
}

void image_free(GrayImage *img) {
  if (!img) {
    return;
  }
  free(img->data);
  img->data = NULL;
  img->width = 0;
  img->height = 0;
}

uint8_t image_get(const GrayImage *img, int x, int y) {
  if (!img || !img->data || x < 0 || y < 0 || x >= img->width || y >= img->height) {
    return 0;
  }
  return img->data[y * img->width + x];
}
