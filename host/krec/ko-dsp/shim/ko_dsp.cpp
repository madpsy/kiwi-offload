// ko_dsp.cpp: a C interface to kweb's DSP (kweb/src/dsp.hpp, unchanged), so ko-rec plays recordings through the very
// demodulators, filters, AGC, noise blanker, auto-notch, noise reduction and squelch that kweb's listeners hear.
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#include "dsp.hpp"

extern "C" {

typedef void (*kod_audio_cb)(void *user, int vfo, const int16_t *pcm, int frames, int channels, double t_in);
typedef void (*kod_row_cb)(void *user, const uint8_t *codes, int n, double f0, double f1);

struct kod_vfo {                // what the player sets per VFO (the rest keeps kweb's defaults)
    double f_hz, lo, hi;        // dial (absolute Hz); passband relative to it
    int mode;                   // Mode (USB 0, LSB, CW, AM, AMN, SAM, SAMU, SAML, SAMS, NFM, IQ 10)
    int agc;                    // 0 slow, 1 fast, 2 manual
    float agc_max_gain_db, manual_gain_db;
    int agc_hang;
    int nb; float nb_k;
    int anf, nr;
    int sq_type; float sq_thr;  // 0 off, 1 level (dBFS), 2 noise, 3 SNR
    int deemph;
    float cw_pitch;
};
struct kod_meter { float level_db, noise_db, snr_db; int in_window, sq_open, channels; };

struct kod_engine {
    Engine e;
    void *user;
    kod_audio_cb audio;
    kod_row_cb row;
};

void *kod_new(void *user, kod_audio_cb audio, kod_row_cb row)
{
    auto *k = new kod_engine{};
    k->user = user; k->audio = audio; k->row = row;
    k->e.on_audio = [k](int id, const int16_t *pcm, int frames, int ch, double t_in, double) {
        if (k->audio) k->audio(k->user, id, pcm, frames, ch, t_in);
    };
    k->e.on_narrow_row = [k](const uint8_t *codes, int n, double f0, double f1) {
        if (k->row) k->row(k->user, codes, n, f0, f1);
    };
    return k;
}
void kod_free(void *p) { delete static_cast<kod_engine *>(p); }
void kod_set_input(void *p, double fs, double fc) { static_cast<kod_engine *>(p)->e.set_input(fs, fc); }
void kod_push(void *p, const int16_t *iq, size_t n)
{
    static_cast<kod_engine *>(p)->e.push(reinterpret_cast<const int16_t (*)[2]>(iq), n);
}
void kod_set_vfo(void *p, int id, const kod_vfo *s)
{
    auto *k = static_cast<kod_engine *>(p);
    Vfo *v = k->e.add_vfo(id);
    v->f_hz = s->f_hz; v->lo = s->lo; v->hi = s->hi;
    v->mode = (Mode) s->mode;
    v->agc = s->agc == 1 ? Agc::Fast : s->agc == 2 ? Agc::Manual : Agc::Slow;
    v->agc_fast = s->agc == 1;
    v->agc_max_gain_db = s->agc_max_gain_db; v->manual_gain_db = s->manual_gain_db; v->agc_hang = s->agc_hang != 0;
    v->nb = s->nb != 0; v->nb_k = s->nb_k; v->anf = s->anf != 0; v->nr = s->nr != 0;
    v->sq_type = s->sq_type; v->sq_thr = s->sq_thr;
    v->deemph = s->deemph != 0; v->cw_pitch = s->cw_pitch;
    k->e.reconfigure(v);
}
void kod_remove_vfo(void *p, int id) { static_cast<kod_engine *>(p)->e.remove_vfo(id); }
int kod_meter_get(void *p, int id, kod_meter *m)
{
    Vfo *v = static_cast<kod_engine *>(p)->e.vfo(id);
    if (!v) return 0;
    m->level_db = v->level_db; m->noise_db = v->noise_db; m->snr_db = v->snr_db;
    m->in_window = v->in_window; m->sq_open = v->sq_open; m->channels = v->channels();
    return 1;
}
int kod_mode_count(void) { return (int) Mode::IQ + 1; }
const char *kod_mode_name(int m) { return mode_name((Mode) m); }
void kod_mode_passband(int m, double *lo, double *hi) { mode_passband((Mode) m, *lo, *hi); }
double kod_out_rate(void) { return kOutRate; }
void kod_sharp_ssb(int on) { Vfo::sharp_ssb = on != 0; }
void kod_narrow_cw(int on) { Vfo::narrow_cw = on != 0; }

}
