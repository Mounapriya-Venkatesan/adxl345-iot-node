#include <math.h>
#include "vib_features.h"

void features_compute(const float *x, size_t n, axis_features_t *f)
{
    double sum = 0.0;
    for (size_t i = 0; i < n; i++)
        sum += x[i];
    const double mean = n ? sum / (double)n : 0.0;

    double sq = 0.0, peak = 0.0;
    for (size_t i = 0; i < n; i++) {
        const double d = x[i] - mean;
        sq += d * d;
        if (fabs(d) > peak)
            peak = fabs(d);
    }
    f->mean = (float)mean;
    f->rms  = n ? (float)sqrt(sq / (double)n) : 0.0f;
    f->peak = (float)peak;
}
