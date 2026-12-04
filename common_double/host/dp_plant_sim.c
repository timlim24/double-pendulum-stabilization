// =============================================================================
// Модель стенду ПОДВІЙНОГО маятника (тільки для ПК).
//
// Візок кінематичний, як у одинарного (common/host/plant_sim.c): генератор
// кроків виконує командну швидкість (мертва зона, ціла частота), механіка
// відстає з постійною часу τ, можливий люфт паса. Контролер бачить позицію з
// лічильника кроків.
//
// Ланки — повна нелінійна модель (див. dp_controller.h), кути абсолютні від
// верху. θ1 — СПРАВЖНІЙ кут з обертами, тобто справжній перекрут дроту.
// Енкодери відносні, як на залізі:
//   тіки1 = off1 + round(DIR1·(θ1 − π) / рад_на_тік1)
//   тіки2 = off2 + round(DIR2·(θ2 − θ1) / рад_на_тік2)
// Тож якщо модель стартує з θ1 = −π, а прошивка вважає +π, — облік перекруту
// хибний на 1 оберт, рівно як на стенді.
//
// Параметри (14): [J1, J2, c12, G1, G2, γ1, γ2, d1, d2, c1, c2, q1, q2, τ]
// =============================================================================
#include "dp_config.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define COULOMB_EPS 0.05
#define WALL_OVERTRAVEL 0.003
#define NPAR 14

typedef struct {
  double J1, J2, c12, G1, G2, ga1, ga2, d1, d2, c1, c2, q1, q2, tau;
} dpp_t;

typedef struct {
  dpp_t p;
  double x_true, v_act, th1, th2, w1, w2;
  double v_step;
  double steps;
  double x_off;
  double backlash;
  double x_motor;
  double v_true_last;
  int32_t off1, off2;
  int lost_steps;
} dplant_t;

static void set_p(dpp_t *p, const double *v) {
  p->J1 = v[0];
  p->J2 = v[1];
  p->c12 = v[2];
  p->G1 = v[3];
  p->G2 = v[4];
  p->ga1 = v[5];
  p->ga2 = v[6];
  p->d1 = v[7];
  p->d2 = v[8];
  p->c1 = v[9];
  p->c2 = v[10];
  p->q1 = v[11];
  p->q2 = v[12];
  p->tau = v[13];
}

static void acc(const dpp_t *p, double th1, double th2, double w1, double w2, double a,
                double *a1, double *a2) {
  double d = th1 - th2, sd = sin(d), cd = cos(d);
  double wr = w2 - w1;
  double f1 = -p->d1 * w1 - p->c1 * tanh(w1 / COULOMB_EPS);
  double f2 = -p->d2 * wr - p->c2 * tanh(wr / COULOMB_EPS); // момент тертя ліктя на ланку 2
  double r1 = p->G1 * sin(th1) + p->ga1 * a * cos(th1) - p->c12 * sd * w2 * w2 + f1 - f2 -
              p->q1 * w1 * fabs(w1);
  double r2 = p->G2 * sin(th2) + p->ga2 * a * cos(th2) + p->c12 * sd * w1 * w1 + f2 -
              p->q2 * w2 * fabs(w2);
  double m12 = p->c12 * cd;
  double det = p->J1 * p->J2 - m12 * m12;
  *a1 = (p->J2 * r1 - m12 * r2) / det;
  *a2 = (p->J1 * r2 - m12 * r1) / det;
}

// Миттєва зміна швидкості візка dv => стрибок кутових швидкостей: M·Δω = γ·cosθ·dv
static void impulse(dplant_t *s, double dv) {
  const dpp_t *p = &s->p;
  double b1 = p->ga1 * cos(s->th1) * dv, b2 = p->ga2 * cos(s->th2) * dv;
  double m12 = p->c12 * cos(s->th1 - s->th2);
  double det = p->J1 * p->J2 - m12 * m12;
  s->w1 += (p->J2 * b1 - m12 * b2) / det;
  s->w2 += (p->J1 * b2 - m12 * b1) / det;
}

void *dplant_create(const double *par) {
  dplant_t *s = (dplant_t *)calloc(1, sizeof(dplant_t));
  set_p(&s->p, par);
  return s;
}

void dplant_destroy(void *h) { free(h); }

void dplant_set_params(void *h, const double *par) { set_p(&((dplant_t *)h)->p, par); }

void dplant_reset(void *h, double x, double th1, double th2, double w1, double w2, int32_t off1,
                  int32_t off2) {
  dplant_t *s = (dplant_t *)h;
  s->x_true = x;
  s->v_act = 0.0;
  s->v_step = 0.0;
  s->th1 = th1;
  s->th2 = th2;
  s->w1 = w1;
  s->w2 = w2;
  s->steps = 0.0;
  s->x_off = 0.0;
  s->x_motor = x;
  s->v_true_last = 0.0;
  s->off1 = off1;
  s->off2 = off2;
  s->lost_steps = 0;
}

// "Рука": задати стан ланок напряму (візок не чіпаємо) — підняття рукою в симуляторі
void dplant_set_links(void *h, double th1, double th2, double w1, double w2) {
  dplant_t *s = (dplant_t *)h;
  s->th1 = th1;
  s->th2 = th2;
  s->w1 = w1;
  s->w2 = w2;
}

void dplant_kick(void *h, double dw1, double dw2) {
  dplant_t *s = (dplant_t *)h;
  s->w1 += dw1;
  s->w2 += dw2;
}

void dplant_set_backlash(void *h, double b) {
  dplant_t *s = (dplant_t *)h;
  s->backlash = b;
  s->x_motor = s->x_true;
}

void dplant_set_measured_x(void *h, double value) {
  dplant_t *s = (dplant_t *)h;
  s->x_off = value - s->steps / (double)STEPS_PER_METER;
}

void dplant_step(void *h, double v_cmd, int hard_stop, double dt) {
  dplant_t *s = (dplant_t *)h;
  const dpp_t *p = &s->p;

  double f = fabs(v_cmd) * (double)STEPS_PER_METER;
  s->v_step = (f < (double)MIN_STEP_FREQ) ? 0.0 : copysign(floor(f), v_cmd) / STEPS_PER_METER;
  if (hard_stop) {
    impulse(s, 0.0 - s->v_act);
    s->v_act = 0.0;
  }
  s->steps += s->v_step * (double)STEPS_PER_METER * dt;

  int n = 8;
  double tau = p->tau;
  if (tau > 1e-5) {
    int need = (int)ceil(dt / (0.5 * tau));
    if (need > n)
      n = need;
    if (n > 64)
      n = 64;
  }
  double hh = dt / n;
  const double xl = -(double)RAIL_CENTER_M - WALL_OVERTRAVEL;
  const double xr = (double)RAIL_CENTER_M + WALL_OVERTRAVEL;
  const bool lash = s->backlash > 0.0;

  for (int i = 0; i < n; i++) {
    if (tau <= 1e-5) {
      double dv = s->v_step - s->v_act;
      if (!lash)
        impulse(s, dv);
      s->v_act = s->v_step;
    }
    // RK4 по (x_вала, v_вала, θ1, θ2, ω1, ω2)
    double y[6] = {s->x_motor, s->v_act, s->th1, s->th2, s->w1, s->w2}, k[4][6];
    for (int st = 0; st < 4; st++) {
      double yy[6];
      double fac = (st == 0) ? 0.0 : (st == 3 ? 1.0 : 0.5);
      for (int j = 0; j < 6; j++)
        yy[j] = y[j] + (st == 0 ? 0.0 : fac * hh * k[st - 1][j]);
      double a = (tau > 1e-5) ? (s->v_step - yy[1]) / tau : 0.0;
      double a1, a2;
      acc(p, yy[2], yy[3], yy[4], yy[5], lash ? 0.0 : a, &a1, &a2);
      k[st][0] = yy[1];
      k[st][1] = a;
      k[st][2] = yy[4];
      k[st][3] = yy[5];
      k[st][4] = a1;
      k[st][5] = a2;
    }
    for (int j = 0; j < 6; j++)
      y[j] += hh / 6.0 * (k[0][j] + 2 * k[1][j] + 2 * k[2][j] + k[3][j]);
    s->x_motor = y[0];
    s->v_act = y[1];
    s->th1 = y[2];
    s->th2 = y[3];
    s->w1 = y[4];
    s->w2 = y[5];
    if (lash) {
      double x_prev = s->x_true;
      double half = 0.5 * s->backlash;
      if (s->x_motor - s->x_true > half)
        s->x_true = s->x_motor - half;
      else if (s->x_motor - s->x_true < -half)
        s->x_true = s->x_motor + half;
      double v_true = (s->x_true - x_prev) / hh;
      impulse(s, v_true - s->v_true_last);
      s->v_true_last = v_true;
    } else {
      s->x_true = s->x_motor;
    }

    if ((s->x_true <= xl && s->v_act < 0) || (s->x_true >= xr && s->v_act > 0)) {
      s->x_true = s->x_true <= xl ? xl : xr;
      double v_c = lash ? s->v_true_last : s->v_act;
      impulse(s, 0.0 - v_c);
      s->v_act = 0.0;
      s->v_true_last = 0.0;
      s->x_motor = s->x_true;
      s->lost_steps = 1;
    }
  }
}

// [x_true, v_act, θ1, θ2, ω1, ω2, x_meas, тіки1, тіки2, stop_l, stop_r]
void dplant_get(void *h, double *o) {
  dplant_t *s = (dplant_t *)h;
  o[0] = s->x_true;
  o[1] = s->v_act;
  o[2] = s->th1;
  o[3] = s->th2;
  o[4] = s->w1;
  o[5] = s->w2;
  o[6] = floor(s->steps) / (double)STEPS_PER_METER + s->x_off;
  o[7] = (double)((int32_t)floor(ENC1_DIR * (s->th1 - M_PI) / (double)ENC1_RAD_PER_TICK + 0.5) +
                  s->off1);
  o[8] = (double)((int32_t)floor(ENC2_DIR * (s->th2 - s->th1) / (double)ENC2_RAD_PER_TICK + 0.5) +
                  s->off2);
  o[9] = s->x_true <= -(double)RAIL_CENTER_M ? 1.0 : 0.0;
  o[10] = s->x_true >= (double)RAIL_CENTER_M ? 1.0 : 0.0;
}

// -----------------------------------------------------------------------------
// Відкритий контур для SysID: швидкість візка задана відліками v_in (лінійна
// інтерполяція), s0 = [θ1, θ2, ω1, ω2]. Повертає θ1(t), θ2(t).
// -----------------------------------------------------------------------------
void dplant_simulate(const double *par, const double *s0, int n, double dt, const double *v_in,
                     double *th1_out, double *th2_out) {
  dpp_t p;
  set_p(&p, par);
  double tau = p.tau < 2e-4 ? 2e-4 : p.tau;
  int sub = (int)ceil(dt / (0.5 * tau));
  if (sub < 4)
    sub = 4;
  if (sub > 64)
    sub = 64;
  double hh = dt / sub;
  double y[5] = {v_in[0], s0[0], s0[1], s0[2], s0[3]};
  th1_out[0] = y[1];
  th2_out[0] = y[2];
  for (int i = 0; i + 1 < n; i++) {
    double v0 = v_in[i], slope = (v_in[i + 1] - v_in[i]) / dt;
    for (int ss = 0; ss < sub; ss++) {
      double t0 = ss * hh, k[4][5];
      for (int st = 0; st < 4; st++) {
        double fac = (st == 0) ? 0.0 : (st == 3 ? 1.0 : 0.5);
        double yy[5];
        for (int j = 0; j < 5; j++)
          yy[j] = y[j] + (st == 0 ? 0.0 : fac * hh * k[st - 1][j]);
        double a = (v0 + slope * (t0 + fac * hh) - yy[0]) / tau;
        double a1, a2;
        acc(&p, yy[1], yy[2], yy[3], yy[4], a, &a1, &a2);
        k[st][0] = a;
        k[st][1] = yy[3];
        k[st][2] = yy[4];
        k[st][3] = a1;
        k[st][4] = a2;
      }
      for (int j = 0; j < 5; j++)
        y[j] += hh / 6.0 * (k[0][j] + 2 * k[1][j] + 2 * k[2][j] + k[3][j]);
    }
    th1_out[i + 1] = y[1];
    th2_out[i + 1] = y[2];
  }
}
