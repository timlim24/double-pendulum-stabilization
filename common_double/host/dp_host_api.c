// =============================================================================
// Плоский C API ядра ПОДВІЙНОГО маятника для Python (ctypes). Тільки для ПК.
// Збирається double_pendulum/controller_lib.py разом з dp_controller.c і
// dp_plant_sim.c
// =============================================================================
#include "dp_config.h"
#include "dp_controller.h"

#include <stdlib.h>
#include <string.h>

typedef struct {
  dp_t c;
  dp_output_t out;
} api_t;

void *dpa_create(int32_t enc1, int32_t enc2) {
  api_t *a = (api_t *)calloc(1, sizeof(api_t));
  dp_init(&a->c, enc1, enc2);
  return a;
}

void dpa_destroy(void *h) { free(h); }

void dpa_step(void *h, int32_t t1, int32_t t2, float cart_x, int stop_l, int stop_r, uint32_t cmd,
              int buffer_free) {
  api_t *a = (api_t *)h;
  dp_input_t in = {.enc1_ticks = t1,
                   .enc2_ticks = t2,
                   .cart_x = cart_x,
                   .stop_left = stop_l != 0,
                   .stop_right = stop_r != 0,
                   .cmd = cmd,
                   .sysid_buffer_free = buffer_free != 0};
  dp_step(&a->c, &in, &a->out);
}

// [v_cmd, hard_stop, set_x, set_x_value]
void dpa_output(void *h, float *o4) {
  api_t *a = (api_t *)h;
  o4[0] = a->out.v_cmd;
  o4[1] = a->out.hard_stop ? 1.0f : 0.0f;
  o4[2] = a->out.set_x ? 1.0f : 0.0f;
  o4[3] = a->out.set_x_value;
}

#define DPA_NTEL 21
// [state, t, x, v, a, th1, th2, phi1, phi2, w1, w2, homed, swing_t, sysid_trial,
//  enc1_zero, enc2_zero, twist_guard, twist_fault, swing_dir, th1_ref, mode]
void dpa_telemetry(void *h, float *o) {
  const dp_t *c = &((api_t *)h)->c;
  o[0] = (float)c->state;
  o[1] = c->t;
  o[2] = c->x;
  o[3] = c->v;
  o[4] = c->a;
  o[5] = c->th1;
  o[6] = c->th2;
  o[7] = c->phi1;
  o[8] = c->phi2;
  o[9] = c->w1;
  o[10] = c->w2;
  o[11] = c->homed ? 1.0f : 0.0f;
  o[12] = c->swing_t;
  o[13] = (float)c->sysid_trial;
  o[14] = (float)c->enc1_zero;
  o[15] = (float)c->enc2_zero;
  o[16] = c->twist_guard ? 1.0f : 0.0f;
  o[17] = c->twist_fault ? 1.0f : 0.0f;
  o[18] = c->swing_dir;
  o[19] = c->th1_ref;
  dp_mode_t active = (c->state == DP_ST_SWINGUP)
                         ? c->swing_mode
                         : ((c->state == DP_ST_BALANCING)
                                ? c->bal_mode
                                : (c->pending_swingup ? c->pending_mode : DP_MODE_DOWN_DOWN));
  o[20] = (float)active;
}

int dpa_n_events(void *h) { return ((api_t *)h)->out.n_events; }

int dpa_event(void *h, int i, int *code, char *buf, int n) {
  api_t *a = (api_t *)h;
  if (i < 0 || i >= a->out.n_events)
    return -1;
  *code = a->out.events[i].code;
  return dp_event_format(&a->out.events[i], buf, n);
}

// [sample?, trial, index, x, v, ticks1, ticks2, trial_done]
void dpa_sysid(void *h, float *o) {
  const dp_output_t *s = &((api_t *)h)->out;
  o[0] = s->sysid_sample ? 1.0f : 0.0f;
  o[1] = (float)s->sysid_trial;
  o[2] = (float)s->sysid_index;
  o[3] = s->sysid_x;
  o[4] = s->sysid_v;
  o[5] = (float)s->sysid_ticks1;
  o[6] = (float)s->sysid_ticks2;
  o[7] = s->sysid_trial_done ? 1.0f : 0.0f;
}

void dpa_get_gains(void *h, float *g) {
  const dp_gains_t *k = &((api_t *)h)->c.gains;
  for (int i = 0; i < DP_NK; i++)
    g[i] = k->k[i];
}

void dpa_set_gains(void *h, const float *g) {
  dp_gains_t *k = &((api_t *)h)->c.gains;
  for (int i = 0; i < DP_NK; i++)
    k->k[i] = g[i];
}

const char *dpa_state_name(int s) { return dp_state_name((dp_state_t)s); }

const char *dpa_mode_name(int m) { return dp_mode_name((dp_mode_t)m); }

const char *dpa_mode_tag(int m) { return dp_mode_tag((dp_mode_t)m); }

void dpa_sysid_profile(int trial, float t, float *x, float *v) { dp_sysid_profile(trial, t, x, v); }

float dpa_sysid_duration(int trial) { return dp_sysid_duration(trial); }

void dpa_model_acc(float th1, float th2, float w1, float w2, float a, float *o2) {
  dp_model_acc(th1, th2, w1, w2, a, &o2[0], &o2[1]);
}

float dpa_const(const char *name) {
#define C(n)                                                                                       \
  if (strcmp(name, #n) == 0)                                                                       \
    return (float)(n);
  C(CTRL_DT)
  C(CTRL_RATE_HZ)
  C(RAIL_CENTER_M)
  C(STEPS_PER_METER)
  C(ENC1_RAD_PER_TICK)
  C(ENC2_RAD_PER_TICK)
  C(MIN_STEP_FREQ)
  C(SYSID_LOG_DECIM)
  C(SYSID_NUM_TRIALS)
#undef C
  return -1.0f;
}

// ТІЛЬКИ ДЛЯ ТЕСТІВ: синхронізувати оцінювач з виміром (миттєво "поставити"
// ланки в заданий стан без перехідного процесу оцінювача).
void dpa_debug_sync(void *h, int32_t t1, int32_t t2, float w1, float w2) {
  dp_t *c = &((api_t *)h)->c;
  c->e_th1 = (float)ENC1_DIR * (float)(t1 - c->enc1_zero) * ENC1_RAD_PER_TICK + c->th1_ref;
  c->e_th2 = c->e_th1 + (float)ENC2_DIR * (float)(t2 - c->enc2_zero) * ENC2_RAD_PER_TICK;
  c->e_w1 = w1;
  c->e_w2 = w2;
  c->e_b1 = c->e_b2 = 0.0f;
}
