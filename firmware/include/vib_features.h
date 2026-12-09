/*
 * vib_features.h - per-window vibration features for condition monitoring.
 */
#ifndef VIB_FEATURES_H
#define VIB_FEATURES_H

#include <stddef.h>

typedef struct {
    float mean;   /* DC component, mg (gravity / tilt) */
    float rms;    /* AC RMS after removing the mean, mg */
    float peak;   /* largest |x - mean|, mg */
} axis_features_t;

void features_compute(const float *x, size_t n, axis_features_t *f);

#endif /* VIB_FEATURES_H */
