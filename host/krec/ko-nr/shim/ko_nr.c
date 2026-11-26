// HamNoise's first models (core/: one stream each, any number of them) behind a handle, for ko-nr.
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "denoise_audio.h"
#include "cw_model_weights.h"
#include "voice_model_weights.h"

typedef struct {
    denoise_stream_t stream;
    const denoise_model_t *model;
} kn_v1_t;

// which: 0 CW, 1 voice. NULL if it can't be made.
void *kn_v1_new(int which)
{
    const denoise_model_t *model = which == 0 ? &k_denoise_model : &k_voice_reduction_model;
    if (denoise_model_validate(model) != 0) {
        return NULL;
    }
    kn_v1_t *h = calloc(1, sizeof(kn_v1_t));
    if (!h) {
        return NULL;
    }
    h->model = model;
    if (denoise_stream_init(&h->stream) != 0) {
        free(h);
        return NULL;
    }
    return h;
}

void kn_v1_free(void *p)
{
    free(p);
}

// One hop (DENOISE_HOP_LENGTH samples at 9600 S/s) in, one out: 1 if `out` was filled, 0 if not yet, < 0 on error.
int kn_v1_process(void *p, const float *in, float *out)
{
    kn_v1_t *h = p;
    bool produced = false;
    int status = denoise_stream_process_hop(&h->stream, h->model, in, out, &produced);
    if (status != 0) {
        return status < 0 ? status : -status;
    }
    return produced ? 1 : 0;
}

int kn_v1_hop(void)
{
    return DENOISE_HOP_LENGTH;
}
// The stream's delay in hops (HamNoise's web wrapper's figure).
int kn_v1_latency_hops(void)
{
    return ((DENOISE_FFT_LENGTH + DENOISE_HOP_LENGTH - 1) / DENOISE_HOP_LENGTH) - 1;
}
