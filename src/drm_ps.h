#pragma once

#include <stdint.h>

#include "hdc.h"

typedef struct drm_ps drm_ps_t;

drm_ps_t *drm_ps_open(void);
void drm_ps_close(drm_ps_t *st);
int drm_ps_apply(drm_ps_t *st, const hdc_ps_t *ps, int16_t *pcm);
