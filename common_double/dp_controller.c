// =============================================================================
// ЯДРО КЕРУВАННЯ ПОДВІЙНОГО МАЯТНИКА — див. dp_controller.h
// =============================================================================
#include "dp_controller.h"
#include "dp_config.h"
#include "dp_params.h"
#include "dp_swingup_trajectory.h"

#ifndef DP_SWING_CABLE_TAU
#define DP_SWING_CABLE_TAU 0.0f
#endif

#define DP_SWING_POINT_T_DEFINED
#include "dp_swingup_ud.h"
#ifndef DP_SWING_UD_CABLE_TAU
#define DP_SWING_UD_CABLE_TAU 0.0f
#endif

#include "dp_swingup_du.h"
#ifndef DP_SWING_DU_CABLE_TAU
#define DP_SWING_DU_CABLE_TAU 0.0f
#endif

// Таблиця параметрів 3 нестійких рівноваг (0: ↑↑, 1: ↑↓, 2: ↓↑)
typedef struct {
  const dp_swing_point_t *pts;
  int n;
  float dt, T, cable_tau;
  float s1, s2;
  float catch_th1, catch_th2, catch_rel, catch_w1, catch_w2;
  float fall_th1, fall_th2;
  float catch_frac;
  float k_lqr[DP_NK];
} dp_mode_cfg_t;

static const dp_mode_cfg_t s_modes[3] = {
    [DP_MODE_UP_UP] = {s_dp_swing, DP_SWING_N, DP_SWING_DT, DP_SWING_T, DP_SWING_CABLE_TAU, 1.0f,
                       1.0f, CATCH_TH1, CATCH_TH2, CATCH_REL, CATCH_W1, CATCH_W2, FALL_TH1, FALL_TH2,
                       SWINGUP_CATCH_FRACTION, DP_LQR_K},
    [DP_MODE_UP_DOWN] = {s_dp_swing_ud, DP_SWING_UD_N, DP_SWING_UD_DT, DP_SWING_UD_T,
                         DP_SWING_UD_CABLE_TAU, 1.0f, -1.0f, CATCH_UD_TH1, CATCH_UD_TH2, -1.0f,
                         CATCH_UD_W1, CATCH_UD_W2, FALL_UD_TH1, FALL_UD_TH2, 0.72f, DP_LQR_K_UD},
    [DP_MODE_DOWN_UP] = {s_dp_swing_du, DP_SWING_DU_N, DP_SWING_DU_DT, DP_SWING_DU_T,
                         DP_SWING_DU_CABLE_TAU, -1.0f, 1.0f, CATCH_DU_TH1, CATCH_DU_TH2,
                         CATCH_DU_REL, CATCH_DU_W1, CATCH_DU_W2, FALL_DU_TH1, FALL_DU_TH2, 0.68f,
                         DP_LQR_K_DU},
};

static const dp_mode_cfg_t *mode_cfg(dp_mode_t m) {
  return ((unsigned)m < 3u) ? &s_modes[m] : &s_modes[DP_MODE_UP_UP];
}

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI_F ((float)M_PI)
#define TWO_PI_F (2.0f * (float)M_PI)

// -----------------------------------------------------------------------------
// Допоміжні функції
// -----------------------------------------------------------------------------
static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static inline float wrap_pi(float a) {
  a = fmodf(a + PI_F, TWO_PI_F);
  if (a < 0.0f)
    a += TWO_PI_F;
  return a - PI_F;
}

static inline float signf_(float v) { return v > 0.0f ? 1.0f : (v < 0.0f ? -1.0f : 0.0f); }

static void emit(dp_output_t *out, int code, float a, float b, float c) {
  if (out->n_events < DP_MAX_EVENTS) {
    dp_event_t *e = &out->events[out->n_events++];
    e->code = code;
    e->a = a;
    e->b = b;
    e->c = c;
  }
}

static void set_state(dp_t *c, dp_state_t s) {
  dp_state_t prev = c->state;
  c->state = s;
  c->state_t = 0.0f;
  c->settle_t = 0.0f;
  c->hand_hold_t = 0.0f;
  c->hand_hold_mode = -1;
  switch (s) {
  case DP_ST_HOMING_SEEK:
    c->homing_start_x = c->x;
    break;
  case DP_ST_BALANCING:
    c->x_int = 0.0f;
    // Після підйому зберігаємо оцінку моменту кабелю e_b1/e_b2; при підхопленні з руки обнуляємо
    if (prev != DP_ST_SWINGUP) {
      c->e_b1 = 0.0f;
      c->e_b2 = 0.0f;
      c->th1_eq = 0.0f;
    }
    // захоплення з руки — теж записати (баланс + падіння): double_pendulum/swingup_log.py
    if (!c->rec_active && c->sysid_buffer_free) {
      c->rec_active = true;
      c->rec_k = 0;
      c->rec_after = 0.0f;
    }
    break;
  case DP_ST_SWINGUP:
    c->swing_t = 0.0f;
    c->e_b1 = 0.0f;
    c->e_b2 = 0.0f;
    c->th1_eq = 0.0f;
    // запис підйому (якщо буфер вільний): план vs факт — double_pendulum/swingup_log.py
    c->rec_active = c->sysid_buffer_free;
    c->rec_k = 0;
    c->rec_after = 0.0f;
    break;
  case DP_ST_STOPPING:
    c->catch_armed = false;
    break;
  case DP_ST_ZEROING:
    c->zero_fresh = false; // до ОЧІКУЄ — лише після свіжої корекції нулів
    break;
  default:
    break;
  }
}

// Вихід з балансу/підйому: маятник падає — гасити ОДРАЗУ (без окремої
// зупинки), інакше ланка 1 з енергією верхнього стану долітає до ±360°.
static void drop_to_zeroing(dp_t *c) {
  c->catch_armed = false;
  set_state(c, DP_ST_ZEROING);
}

static float shape_velocity(float v, float x, float lo, float hi, float a_brake) {
  float d_hi = hi - x, d_lo = x - lo;
  float v_hi = d_hi > 0.0f ? sqrtf(2.0f * a_brake * d_hi) : 0.0f;
  float v_lo = d_lo > 0.0f ? sqrtf(2.0f * a_brake * d_lo) : 0.0f;
  if (v > v_hi)
    v = v_hi;
  if (v < -v_lo)
    v = -v_lo;
  return v;
}

static float move_to(const dp_t *c, float x_goal, float v_max, float a_max) {
  float d = x_goal - c->x;
  float ad = fabsf(d);
  float v = fminf(v_max, fminf(sqrtf(2.0f * 0.8f * a_max * ad), 3.0f * ad));
  return signf_(d) * v;
}

// -----------------------------------------------------------------------------
// Модель (оцінювач): в'язке + сухе тертя та зовнішній квадратичний опір повітря
// -----------------------------------------------------------------------------
#define DP_COULOMB_EPS 0.05f

void dp_model_acc(float th1, float th2, float w1, float w2, float a, float *a1, float *a2) {
  float d = th1 - th2;
  float sd = sinf(d), cd = cosf(d);
  float wr = w2 - w1;
  float f1 = -DP_D1 * w1 - DP_C1 * tanhf(w1 / DP_COULOMB_EPS);
  float f2 = -DP_D2 * wr - DP_C2 * tanhf(wr / DP_COULOMB_EPS);
  float r1 = DP_G1 * sinf(th1) + DP_GA1 * a * cosf(th1) - DP_C12 * sd * w2 * w2 + f1 - f2 -
             DP_Q1 * w1 * fabsf(w1);
  float r2 = DP_G2 * sinf(th2) + DP_GA2 * a * cosf(th2) + DP_C12 * sd * w1 * w1 + f2 -
             DP_Q2 * w2 * fabsf(w2);
  float m12 = DP_C12 * cd;
  float det = DP_J1 * DP_J2 - m12 * m12;
  *a1 = (DP_J2 * r1 - m12 * r2) / det;
  *a2 = (DP_J1 * r2 - m12 * r1) / det;
}

#if EST_PREDICT_RK4 || EST_PREDICT_EXP
static void est_deriv(const float s[4], float a, float b1, float b2, float f[4]) {
  float a1, a2;
  dp_model_acc(s[0], s[1], s[2], s[3], a, &a1, &a2);
  f[0] = s[2];
  f[1] = s[3];
  f[2] = a1 + b1;
  f[3] = a2 + b2;
}
#endif

#if EST_PREDICT_RK4
static void predict_rk4(const dp_t *c, float a, float out[4]) {
  const float dt = CTRL_DT;
  const float s0[4] = {c->e_th1, c->e_th2, c->e_w1, c->e_w2};
  float k1[4], k2[4], k3[4], k4[4], st[4];
  est_deriv(s0, a, c->e_b1, c->e_b2, k1);
  for (int i = 0; i < 4; i++)
    st[i] = s0[i] + 0.5f * dt * k1[i];
  est_deriv(st, a, c->e_b1, c->e_b2, k2);
  for (int i = 0; i < 4; i++)
    st[i] = s0[i] + 0.5f * dt * k2[i];
  est_deriv(st, a, c->e_b1, c->e_b2, k3);
  for (int i = 0; i < 4; i++)
    st[i] = s0[i] + dt * k3[i];
  est_deriv(st, a, c->e_b1, c->e_b2, k4);
  for (int i = 0; i < 4; i++)
    out[i] = s0[i] + (dt / 6.0f) * (k1[i] + 2.0f * k2[i] + 2.0f * k3[i] + k4[i]);
}
#elif EST_PREDICT_EXP
// -----------------------------------------------------------------------------
// Прогноз оцінювача "повною експонентою" замість Ейлера.
// Стан s = [θ1, θ2, ω1, ω2], s' = f(s) = [ω1, ω2, α1 + b1, α2 + b2] (a — стале
// на кроці). Модель лінеаризується в поточній точці: s' ≈ f(s0) + J·(s − s0), і
// цей лінійний ОДР розв'язується на кроці ТОЧНО (експоненційний Ейлер):
//   s(t + dt) = s0 + dt·φ1(J·dt)·f(s0),   φ1(M) = (e^M − I)/M = Σ M^k / (k+1)!
// Ряд рахується множенням матриці на вектор (без повної експоненти 4×4); для
// ||J·dt|| ≲ 0.5 сім членів дають похибку < 1e-6. J — скінченні різниці.
// -----------------------------------------------------------------------------
static void predict_exp(const dp_t *c, float a, float out[4]) {
  const float dt = CTRL_DT;
  const float s0[4] = {c->e_th1, c->e_th2, c->e_w1, c->e_w2};
  const float h[4] = {1e-3f, 1e-3f, 1e-2f, 1e-2f}; // кроки різниць: рад, рад, рад/с, рад/с
  float f0[4], Jdt[4][4];
  est_deriv(s0, a, c->e_b1, c->e_b2, f0);
  for (int j = 0; j < 4; j++) {
    float s1[4] = {s0[0], s0[1], s0[2], s0[3]}, f1[4];
    s1[j] += h[j];
    est_deriv(s1, a, c->e_b1, c->e_b2, f1);
    for (int i = 0; i < 4; i++)
      Jdt[i][j] = (f1[i] - f0[i]) / h[j] * dt;
  }
  float term[4], sum[4];
  for (int i = 0; i < 4; i++)
    sum[i] = term[i] = f0[i] * dt;
  for (int k = 2; k <= EST_EXP_TERMS; k++) { // term_k = (J·dt)·term_{k-1} / k
    float nt[4];
    for (int i = 0; i < 4; i++)
      nt[i] = (Jdt[i][0] * term[0] + Jdt[i][1] * term[1] + Jdt[i][2] * term[2] +
               Jdt[i][3] * term[3]) /
              (float)k;
    for (int i = 0; i < 4; i++) {
      term[i] = nt[i];
      sum[i] += nt[i];
    }
  }
  for (int i = 0; i < 4; i++)
    out[i] = s0[i] + sum[i];
}
#endif

// Гасіння обох ланок + центрування візка.
// * Великі коливання / обертання — енергетичний закон. Потужність, яку візок
//   передає ланкам: dE/dt = a·p, p = γ1 cosθ1 ω1 + γ2 cosθ2 ω2, тож a = −K·p
//   дає dE/dt = −K p² ≤ 0 — енергія тільки спадає, за будь-якого руху.
// * Малі коливання — зворотний зв'язок по ω1, ω2 (DP_DOWN_KW): енергетичний
//   закон майже не бачить швидкої моди (ланки в протифазі, p ≈ 0), а цей гасить
//   обидві моди з ζ ≈ 0.3. Кути не використовуються — зсув нуля енкодерів не
//   зсуває візок.
static float down_accel(const dp_t *c) {
  if (fabsf(c->phi1) < DOWN_LIN_PHI1 && fabsf(c->phi2) < DOWN_LIN_PHI2) {
    static const float kw[2] = DP_DOWN_KW;
    float a = -(kw[0] * c->w1 + kw[1] * c->w2) - DOWN_K_X * c->x - DOWN_K_V * c->v;
    return clampf(a, -DOWN_MAX_ACCEL, DOWN_MAX_ACCEL);
  }
  float p = DP_GA1 * cosf(c->e_th1) * c->w1 + DP_GA2 * cosf(c->e_th2) * c->w2;
  float a_d = clampf(-DP_DOWN_K_DAMP * p, -DOWN_DAMP_ACCEL, DOWN_DAMP_ACCEL);
  float a_c = -DOWN_K_X * c->x - DOWN_K_V * c->v;
  return clampf(a_d + a_c, -DOWN_MAX_ACCEL, DOWN_MAX_ACCEL);
}

// Захист від перекруту: ланка 1 крутиться НАЗОВНІ і вже за TWIST_GUARD_RAD —
// візок гальмує її: момент від прискорення візка на ланку 1 = γ1·a·cosθ1, тож
// a = −K·ω1·cosθ1 завжди зменшує |ω1|.
static bool twist_guard_accel(const dp_t *c, float *a) {
  if (fabsf(c->th1) < TWIST_GUARD_RAD || c->th1 * c->w1 <= 0.0f)
    return false;
  // Ігноруємо шум ω1 біля нуля та спокійне висіння на зайвому оберті (±540°):
  // інакше при θ1 ≈ ±540° захист кожну секунду жене візок до ±0.95 м/с у край рейки.
  const float w_min = (c->twist_fault && fabsf(c->phi1) < HANG_OK_RAD) ? 2.5f : 0.8f;
  if (fabsf(c->w1) < w_min)
    return false;
  *a = clampf(-TWIST_GUARD_K * c->w1 * cosf(c->th1), -TWIST_GUARD_ACCEL, TWIST_GUARD_ACCEL);
  return true;
}

static bool is_settled_down(const dp_t *c) {
  return fabsf(c->phi1) < SETTLE_ANGLE_RAD && fabsf(c->phi2) < SETTLE_ANGLE_RAD &&
         fabsf(c->w1) < SETTLE_OMEGA && fabsf(c->w2) < SETTLE_OMEGA && fabsf(c->x) < SETTLE_X_M &&
         fabsf(c->v) < 0.005f;
}

// Ланка 1 висить "правильно": |θ1| ≈ 180° (не перекручена зайвим обертом)
static bool hang_ok(const dp_t *c) { return fabsf(fabsf(c->th1) - PI_F) < HANG_OK_RAD; }

static void refresh_angles(dp_t *c) {
  c->th1 = c->e_th1;
  c->th2 = wrap_pi(c->e_th2);
  c->phi1 = wrap_pi(c->e_th1 + PI_F);
  c->phi2 = wrap_pi(c->e_th2 + PI_F);
  c->w1 = c->e_w1;
  c->w2 = c->e_w2;
}

static float meas_th1(const dp_t *c, int32_t t1) {
  return (float)ENC1_DIR * (float)(t1 - c->enc1_zero) * ENC1_RAD_PER_TICK + c->th1_ref;
}

static float meas_beta(const dp_t *c, int32_t t2) {
  return (float)ENC2_DIR * (float)(t2 - c->enc2_zero) * ENC2_RAD_PER_TICK;
}

static float swing_lerp_a(const dp_swing_point_t *pts, int n, float dt_s, float t_q) {
  float s = clampf(t_q / dt_s, 0.0f, (float)(n - 1));
  int i = (int)s;
  float f = s - (float)i;
  if (i >= n - 1) {
    i = n - 2;
    f = 1.0f;
  }
  return pts[i].a + f * (pts[i + 1].a - pts[i].a);
}

static void mode_dev(const dp_t *c, dp_mode_t m, float *d1, float *d2) {
  if (m == DP_MODE_UP_DOWN) {
    *d1 = c->th1;
    *d2 = c->phi2;
  } else if (m == DP_MODE_DOWN_UP) {
    *d1 = c->phi1;
    *d2 = c->th2;
  } else {
    *d1 = c->th1;
    *d2 = c->th2;
  }
}

static bool mode_match(const dp_t *c, dp_mode_t m, float eq_c) {
  const dp_mode_cfg_t *mc = mode_cfg(m);
  float d1, d2;
  mode_dev(c, m, &d1, &d2);
  bool twist_ok = (m == DP_MODE_DOWN_UP) ? hang_ok(c) : true;
  bool rel_ok = (mc->catch_rel <= 0.0f) || (fabsf(wrap_pi(d2 - (d1 - eq_c))) < mc->catch_rel);
  return twist_ok && fabsf(d1 - eq_c) < mc->catch_th1 && fabsf(d2) < mc->catch_th2 && rel_ok &&
         fabsf(c->w1) < mc->catch_w1 && fabsf(c->w2) < mc->catch_w2;
}

// -----------------------------------------------------------------------------
// Профілі збудження SysID (відкритий контур, X = 0 на початку і в кінці)
// -----------------------------------------------------------------------------
#define SYSID1_AMP 0.030f
#define SYSID1_PERIODS 3.0f
#define SYSID2_AMP 0.010f
#define SYSID2_F0 0.40f
#define SYSID2_F1 2.40f
#define SYSID2_TC 10.0f
#define SYSID2_RAMP 1.0f

float dp_sysid_duration(int trial) {
  switch (trial) {
  case 1:
    return 12.0f;
  case 2:
    return 12.0f;
  case 3:
    return 9.0f;
  default:
    return 0.0f;
  }
}

static void smooth_move(float t, float t0, float dur, float x0, float x1, float *x, float *v) {
  if (t <= t0) {
    *x = x0;
    *v = 0.0f;
    return;
  }
  if (t >= t0 + dur) {
    *x = x1;
    *v = 0.0f;
    return;
  }
  float u = (t - t0) / dur;
  float s = u * u * u * (10.0f - 15.0f * u + 6.0f * u * u);
  float ds = 30.0f * u * u * (1.0f - u) * (1.0f - u) / dur;
  *x = x0 + (x1 - x0) * s;
  *v = (x1 - x0) * ds;
}

void dp_sysid_profile(int trial, float t, float *x, float *v) {
  *x = 0.0f;
  *v = 0.0f;
  if (t < 0.0f)
    return;
  if (trial == 1) {
    // Резонанс повільної моди (3 періоди) + вільне згасання обох мод
    float w = DP_MODE1_W;
    float tex = SYSID1_PERIODS * TWO_PI_F / w;
    if (t >= tex)
      return;
    float e = sinf(PI_F * t / tex), ev = e * e;
    float de = (PI_F / tex) * sinf(TWO_PI_F * t / tex);
    *x = SYSID1_AMP * sinf(w * t) * ev;
    *v = SYSID1_AMP * (w * cosf(w * t) * ev + sinf(w * t) * de);
  } else if (trial == 2) {
    // Chirp 0.4 → 2.4 Гц (обидві моди) з плавним вікном
    if (t >= SYSID2_TC)
      return;
    float k = (SYSID2_F1 - SYSID2_F0) / SYSID2_TC;
    float ph = TWO_PI_F * (SYSID2_F0 * t + 0.5f * k * t * t);
    float f = SYSID2_F0 + k * t;
    float w = 1.0f, dw = 0.0f;
    if (t < SYSID2_RAMP) {
      float s = sinf(0.5f * PI_F * t / SYSID2_RAMP);
      w = s * s;
      dw = (0.5f * PI_F / SYSID2_RAMP) * sinf(PI_F * t / SYSID2_RAMP);
    } else if (t > SYSID2_TC - SYSID2_RAMP) {
      float tr = SYSID2_TC - t;
      float s = sinf(0.5f * PI_F * tr / SYSID2_RAMP);
      w = s * s;
      dw = -(0.5f * PI_F / SYSID2_RAMP) * sinf(PI_F * tr / SYSID2_RAMP);
    }
    *x = SYSID2_AMP * sinf(ph) * w;
    *v = SYSID2_AMP * (TWO_PI_F * f * cosf(ph) * w + sinf(ph) * dw);
  } else if (trial == 3) {
    // Ступінчасті переїзди ±5 см (валідаційний тріал)
    if (t < 2.0f)
      smooth_move(t, 0.3f, 0.3f, 0.0f, 0.05f, x, v);
    else if (t < 4.4f)
      smooth_move(t, 2.3f, 0.4f, 0.05f, -0.05f, x, v);
    else
      smooth_move(t, 4.5f, 0.3f, -0.05f, 0.0f, x, v);
  }
}

// -----------------------------------------------------------------------------
// Ініціалізація: обидві ланки мають висіти спокійно
// -----------------------------------------------------------------------------
void dp_init(dp_t *c, int32_t enc1_at_boot, int32_t enc2_at_boot) {
  static const float k0[DP_NK] = DP_LQR_K;
  memset(c, 0, sizeof(*c));
  c->enc1_zero = enc1_at_boot;
  c->enc2_zero = enc2_at_boot;
  c->th1_ref = (BOOT_HANG_SIDE >= 0 ? 1.0f : -1.0f) * PI_F;
  c->e_th1 = c->th1_ref;
  c->e_th2 = c->th1_ref;
  for (int i = 0; i < DP_NK; i++)
    c->gains.k[i] = k0[i];
  c->sysid_buffer_free = true;
  c->catch_armed = true;
  c->swing_dir = 1.0f;
  c->bal_mode = DP_MODE_UP_UP;
  c->swing_mode = DP_MODE_UP_UP;
  c->pending_mode = DP_MODE_UP_UP;
  c->hand_hold_mode = -1;
  refresh_angles(c);
  set_state(c, DP_ST_HOMING_SEEK);
}

// -----------------------------------------------------------------------------
// Головний крок (CTRL_RATE_HZ)
// -----------------------------------------------------------------------------
void dp_step(dp_t *c, const dp_input_t *in, dp_output_t *out) {
  const float dt = CTRL_DT;
  memset(out, 0, sizeof(*out));

  if (c->t == 0.0f)
    emit(out, DP_EV_BOOT, 0, 0, 0);
  c->t += dt;
  c->state_t += dt;

  // ---- 1. Вимірювання + оцінювач з моделлю (обидва кути нерозгорнуті) ----
  c->x = in->cart_x;
  c->stop_left = in->stop_left;
  c->stop_right = in->stop_right;
  c->sysid_buffer_free = in->sysid_buffer_free;
  bool sw_up = false;
  {
    float v_eff = (fabsf(c->v) * STEPS_PER_METER < (float)MIN_STEP_FREQ) ? 0.0f : c->v;
    float alpha_act = (DP_TAU_ACT > 1e-4f) ? (1.0f - expf(-dt / DP_TAU_ACT)) : 1.0f;
    float v_act_new = c->v_act + alpha_act * (v_eff - c->v_act);
    float a_act = (v_act_new - c->v_act) / dt;
    c->v_act = v_act_new;

    float m1 = meas_th1(c, in->enc1_ticks);
    float m2 = m1 + meas_beta(c, in->enc2_ticks);
#if EST_PREDICT_RK4
    float pr[4];
    predict_rk4(c, a_act, pr);
    float p1 = pr[0], p2 = pr[1], pw1 = pr[2], pw2 = pr[3];
#elif EST_PREDICT_EXP
    // Прогноз "повною експонентою" (експоненційний інтегратор), див. predict_exp()
    float pr[4];
    predict_exp(c, a_act, pr);
    float p1 = pr[0], p2 = pr[1], pw1 = pr[2], pw2 = pr[3];
#else
    // Прогноз за Ейлером: прискорення вважається сталим на кроці 2 мс
    float acc1, acc2;
    dp_model_acc(c->e_th1, c->e_th2, c->e_w1, c->e_w2, a_act, &acc1, &acc2);
    acc1 += c->e_b1; // повільна оцінка похибки моделі (зсув нуля, неточні параметри):
    acc2 += c->e_b2; // без неї зсув кута дає постійну похибку ω
    float p1 = c->e_th1 + c->e_w1 * dt + 0.5f * acc1 * dt * dt;
    float p2 = c->e_th2 + c->e_w2 * dt + 0.5f * acc2 * dt * dt;
    float pw1 = c->e_w1 + acc1 * dt, pw2 = c->e_w2 + acc2 * dt;
#endif
    float r1 = m1 - p1, r2 = m2 - p2;
    c->e_th1 = p1 + EST_ALPHA * r1;
    c->e_w1 = pw1 + (EST_BETA / dt) * r1;
    c->e_th2 = p2 + EST_ALPHA * r2;
    c->e_w2 = pw2 + (EST_BETA / dt) * r2;
    const dp_mode_cfg_t *mc_sw = mode_cfg(c->swing_mode);
    sw_up = (c->state == DP_ST_SWINGUP) && (mc_sw->s1 > 0.0f) &&
            (c->swing_t > EST_UP_FRACTION * mc_sw->T) && (fabsf(c->e_th1) < EST_UP_TH1_MAX);
    const float gamma =
        (c->state == DP_ST_SWINGUP) ? (sw_up ? EST_GAMMA_SWINGUP_UP : EST_GAMMA_SWINGUP) : EST_GAMMA;
    c->e_b1 = clampf(c->e_b1 + (gamma / (dt * dt)) * r1, -EST_BIAS_MAX, EST_BIAS_MAX);
    c->e_b2 = clampf(c->e_b2 + (gamma / (dt * dt)) * r2, -EST_BIAS_MAX, EST_BIAS_MAX);
    refresh_angles(c);
  }

  // Компенсація моменту кабелю / зсуву нуля на ланці 1: θ1_eq = −s1·τ1_hat / G1
  if (sw_up) {
    float tau1_hat = DP_J1 * c->e_b1 + DP_C12 * cosf(c->e_th1 - c->e_th2) * c->e_b2;
    float w_bl = clampf((EST_UP_TH1_MAX - fabsf(c->e_th1)) / EST_UP_BLEND_RAD, 0.0f, 1.0f);
    float tgt = clampf(-TH1_EQ_SW_GAIN * tau1_hat / DP_G1, -TH1_EQ_MAX_RAD, TH1_EQ_MAX_RAD) * w_bl;
    c->th1_eq += clampf(tgt - c->th1_eq, -TH1_EQ_SW_SLEW * dt, TH1_EQ_SW_SLEW * dt);
  } else if (c->state == DP_ST_BALANCING) {
    const dp_mode_cfg_t *mc_b = mode_cfg(c->bal_mode);
    float tau1_hat = DP_J1 * c->e_b1 + DP_C12 * cosf(c->e_th1 - c->e_th2) * c->e_b2;
    float tgt = clampf(-mc_b->s1 * TH1_EQ_BAL_GAIN * tau1_hat / DP_G1, -TH1_EQ_MAX_RAD,
                       TH1_EQ_MAX_RAD);
    c->th1_eq += clampf(tgt - c->th1_eq, -TH1_EQ_BAL_SLEW * dt, TH1_EQ_BAL_SLEW * dt);
  } else {
    c->th1_eq = 0.0f;
  }

  // ---- 2. Кінцевики ----
  bool left_edge = in->stop_left && !c->prev_left;
  bool right_edge = in->stop_right && !c->prev_right;
  c->prev_left = in->stop_left;
  c->prev_right = in->stop_right;
  if (left_edge || right_edge) {
    float side = left_edge ? -1.0f : 1.0f;
    float x_true = side * RAIL_CENTER_M;
    float corr_mm = (c->x - x_true) * 1000.0f;
    out->set_x = true;
    out->set_x_value = x_true;
    c->x = x_true;
    bool was_homed = c->homed;
    c->homed = true;
    if (signf_(c->v) == side) {
      out->hard_stop = true;
      c->v = 0.0f;
      c->v_act = 0.0f;
    }
    if (c->state == DP_ST_HOMING_SEEK) {
      emit(out, DP_EV_HOMED, x_true, was_homed ? corr_mm : 0.0f, side);
      set_state(c, DP_ST_HOMING_CENTER);
    } else {
      emit(out, DP_EV_STOPPER, side, was_homed ? corr_mm : 0.0f, (float)c->state);
      if (c->state != DP_ST_HOMING_CENTER && c->state != DP_ST_STOPPING)
        set_state(c, DP_ST_STOPPING);
    }
  }

  // ---- 3. Команди ----
  uint32_t cmd = in->cmd;
  if (cmd & DP_CMD_HOME) {
    c->pending_swingup = c->pending_sysid = false;
    c->pending_mode = DP_MODE_DOWN_DOWN;
    set_state(c, DP_ST_HOMING_SEEK);
  }
  if (cmd & DP_CMD_ABORT) {
    c->pending_swingup = c->pending_sysid = false;
    c->pending_mode = DP_MODE_DOWN_DOWN;
    if (c->state == DP_ST_BALANCING || c->state == DP_ST_SWINGUP || c->state == DP_ST_SYSID) {
      emit(out, DP_EV_ABORT_CMD, (float)c->state, 0, 0);
      drop_to_zeroing(c);
    } else if (c->state != DP_ST_HOMING_SEEK && c->state != DP_ST_HOMING_CENTER) {
      emit(out, DP_EV_ABORT_CMD, (float)c->state, 0, 0);
      set_state(c, DP_ST_STOPPING);
    }
  }
  if (cmd & DP_CMD_MODE_DD) {
    c->pending_swingup = c->pending_sysid = false;
    c->pending_mode = DP_MODE_DOWN_DOWN;
    if (c->state == DP_ST_BALANCING || c->state == DP_ST_SWINGUP || c->state == DP_ST_SYSID) {
      emit(out, DP_EV_MODE_SET, (float)DP_MODE_DOWN_DOWN, 1.0f, 0);
      drop_to_zeroing(c);
    } else if (c->state == DP_ST_WAITING || c->state == DP_ST_ZEROING ||
               c->state == DP_ST_STOPPING) {
      emit(out, DP_EV_MODE_SET, (float)DP_MODE_DOWN_DOWN, 0.0f, 0);
    } else {
      emit(out, DP_EV_CMD_REJECTED, (float)DP_CMD_MODE_DD, (float)c->state, 0);
    }
  }
  if (cmd & DP_CMD_SET_CENTER) {
    if ((c->state == DP_ST_ZEROING || c->state == DP_ST_WAITING) && fabsf(c->v) < 0.01f) {
      emit(out, DP_EV_MANUAL_CENTER, c->x, 0, 0);
      out->set_x = true;
      out->set_x_value = 0.0f;
      c->x = 0.0f;
      c->homed = true;
      set_state(c, DP_ST_ZEROING);
    } else {
      emit(out, DP_EV_CMD_REJECTED, (float)DP_CMD_SET_CENTER, (float)c->state, 0);
    }
  }
  if (cmd & DP_CMD_FLIP_SIDE) {
    // Облік перекруту: "насправді ланка висить з іншого боку" (±180°).
    bool busy = c->state == DP_ST_BALANCING || c->state == DP_ST_SWINGUP ||
                c->state == DP_ST_SYSID;
    if (!busy && fabsf(c->th1) > 0.5f * PI_F) {
      float d = -TWO_PI_F * signf_(c->th1);
      c->th1_ref += d;
      c->e_th1 += d;
      c->e_th2 += d;
      refresh_angles(c);
      c->unwind_reported = false;
      emit(out, DP_EV_SIDE_SET, c->th1 * 180.0f / PI_F, 0, 0);
    } else {
      emit(out, DP_EV_CMD_REJECTED, (float)DP_CMD_FLIP_SIDE, (float)c->state, 0);
    }
  }
  uint32_t sw_cmd = cmd & (DP_CMD_SWINGUP | DP_CMD_SWING_UD | DP_CMD_SWING_DU);
  if (sw_cmd) {
    dp_mode_t req = (sw_cmd & DP_CMD_SWING_UD) ? DP_MODE_UP_DOWN
                    : ((sw_cmd & DP_CMD_SWING_DU) ? DP_MODE_DOWN_UP : DP_MODE_UP_UP);
    if (mode_cfg(req)->n < 2) {
      emit(out, DP_EV_CMD_REJECTED, (float)sw_cmd, (float)c->state, 0);
    } else if (!c->homed || c->twist_fault) {
      emit(out, DP_EV_CMD_REJECTED, (float)sw_cmd, (float)c->state, c->twist_fault ? 1.0f : 0.0f);
    } else if (c->state == DP_ST_BALANCING && c->bal_mode == req) {
      emit(out, DP_EV_MODE_SET, (float)req, 2.0f, 0);
    } else if (c->state == DP_ST_SWINGUP && c->swing_mode == req) {
      // вже виконується підйом у цей режим
    } else if (c->state == DP_ST_BALANCING || c->state == DP_ST_SWINGUP) {
      drop_to_zeroing(c);
      c->pending_swingup = true;
      c->pending_sysid = false;
      c->pending_mode = req;
      c->pending_t = 0.0f;
      emit(out, DP_EV_MODE_SET, (float)req, 1.0f, 0);
    } else if (c->state == DP_ST_WAITING || c->state == DP_ST_ZEROING) {
      if (!hang_ok(c)) {
        emit(out, DP_EV_CMD_REJECTED, (float)sw_cmd, (float)c->state, 1.0f);
      } else {
        c->pending_swingup = true;
        c->pending_sysid = false;
        c->pending_mode = req;
        c->pending_t = 0.0f;
        if (c->state == DP_ST_ZEROING)
          emit(out, DP_EV_MODE_SET, (float)req, 1.0f, 0);
      }
    } else {
      emit(out, DP_EV_CMD_REJECTED, (float)sw_cmd, (float)c->state, 0);
    }
  }
  if (cmd & DP_CMD_SYSID) {
    if (c->homed && (c->state == DP_ST_WAITING || c->state == DP_ST_ZEROING)) {
      c->pending_swingup = false;
      c->pending_sysid = true;
      c->pending_t = 0.0f;
    } else {
      emit(out, DP_EV_CMD_REJECTED, (float)DP_CMD_SYSID, (float)c->state, 0);
    }
  }
  if (c->pending_swingup || c->pending_sysid) {
    c->pending_t += dt;
    if (c->pending_t > PENDING_TIMEOUT_S)
      c->pending_swingup = c->pending_sysid = false;
  }

  // ---- 4. Перекрут: межа та повернення в норму ----
  float abs1 = fabsf(c->th1);
  if (abs1 > TWIST_LIMIT_RAD && !c->twist_fault) {
    c->twist_fault = true;
    c->unwind_reported = false;
    emit(out, DP_EV_TWIST_LIMIT, c->th1 * 180.0f / PI_F, 0, 0);
  } else if (c->twist_fault && abs1 < PI_F + HANG_OK_RAD) {
    c->twist_fault = false;
    emit(out, DP_EV_TWIST_OK, c->th1 * 180.0f / PI_F, 0, 0);
  }

  // ---- 5. Глобальне перехоплення в рівновагу (↑↑ одразу, ↑↓ / ↓↑ з руки після HAND_ALT_HOLD_S) ----
  float rd1, rd2;
  mode_dev(c, c->bal_mode, &rd1, &rd2);
  if (fabsf(rd1) > CATCH_REARM_RAD || fabsf(rd2) > 1.5f * CATCH_REARM_RAD)
    c->catch_armed = true;
  bool can_catch = c->catch_armed && c->homed && c->zero_valid;
  if (can_catch && c->state == DP_ST_SWINGUP) {
    const dp_mode_cfg_t *mc = mode_cfg(c->swing_mode);
    float eq_c = (mc->s1 > 0.0f) ? c->th1_eq : 0.0f;
    bool catch_win = c->swing_t > mc->catch_frac * mc->T && fabsf(c->x) < X_SWINGUP_CATCH_M &&
                     (c->swing_t > 0.95f * mc->T || fabsf(c->v) < SWINGUP_CATCH_V);
    if (catch_win && mode_match(c, c->swing_mode, eq_c)) {
      c->bal_mode = c->swing_mode;
      emit(out, DP_EV_CATCH, c->th1 * 180.0f / PI_F, c->th2 * 180.0f / PI_F, c->x);
      set_state(c, DP_ST_BALANCING);
    }
  } else if (can_catch &&
             (c->state == DP_ST_ZEROING || c->state == DP_ST_WAITING || c->state == DP_ST_STOPPING) &&
             !(c->pending_swingup || c->pending_sysid) && fabsf(c->v) < CATCH_V &&
             fabsf(c->x) < X_DOWN_LIMIT_M) {
    if (mode_match(c, DP_MODE_UP_UP, 0.0f)) {
      c->bal_mode = DP_MODE_UP_UP;
      emit(out, DP_EV_CATCH, c->th1 * 180.0f / PI_F, c->th2 * 180.0f / PI_F, c->x);
      set_state(c, DP_ST_BALANCING);
    } else {
      int hm = mode_match(c, DP_MODE_UP_DOWN, 0.0f)
                   ? DP_MODE_UP_DOWN
                   : (mode_match(c, DP_MODE_DOWN_UP, 0.0f) ? DP_MODE_DOWN_UP : -1);
      if (hm >= 0 && hm == c->hand_hold_mode) {
        c->hand_hold_t += dt;
        if (c->hand_hold_t >= HAND_ALT_HOLD_S) {
          c->bal_mode = (dp_mode_t)hm;
          emit(out, DP_EV_CATCH, c->th1 * 180.0f / PI_F, c->th2 * 180.0f / PI_F, c->x);
          set_state(c, DP_ST_BALANCING);
        }
      } else {
        c->hand_hold_mode = hm;
        c->hand_hold_t = (hm >= 0) ? dt : 0.0f;
      }
    }
  } else {
    c->hand_hold_mode = -1;
    c->hand_hold_t = 0.0f;
  }

  // ---- 6. Автомат станів ----
  float v_target = 0.0f;
  float a_lim = STOP_DECEL;
  float lo = -X_SOFT_LIMIT_M, hi = X_SOFT_LIMIT_M;
  bool shape = c->homed;
  float a_cmd = 0.0f;
  bool guard_allowed = false;

  switch (c->state) {
  case DP_ST_HOMING_SEEK:
    shape = false;
    a_lim = HOMING_ACCEL;
    v_target = -HOMING_SPEED_MPS;
    if (c->x - c->homing_start_x < -HOMING_MAX_TRAVEL_M) {
      emit(out, DP_EV_HOMING_NO_STOPPER, 0, 0, 0);
      out->set_x = true;
      out->set_x_value = 0.0f;
      c->x = 0.0f;
      c->homed = true;
      set_state(c, DP_ST_STOPPING);
    }
    break;

  case DP_ST_HOMING_CENTER:
    shape = false;
    a_lim = RECENTER_ACCEL;
    v_target = move_to(c, 0.0f, RECENTER_SPEED_MPS, RECENTER_ACCEL);
    if (fabsf(c->x) < 0.002f && fabsf(c->v) < 0.004f) {
      emit(out, DP_EV_CENTERED, c->x, 0, 0);
      set_state(c, DP_ST_ZEROING);
    }
    break;

  case DP_ST_ZEROING:
    guard_allowed = true;
    a_cmd = down_accel(c);
    a_lim = DOWN_MAX_ACCEL;
    v_target = clampf(c->v + a_cmd * dt, -DOWN_MAX_VELOCITY, DOWN_MAX_VELOCITY);
    lo = -X_DOWN_LIMIT_M;
    hi = X_DOWN_LIMIT_M;
    c->settle_t = is_settled_down(c) ? c->settle_t + dt : 0.0f;
    if (c->settle_t >= SETTLE_TIME_S && c->zero_fresh) {
      emit(out, DP_EV_SETTLED, 0, 0, 0);
      set_state(c, DP_ST_WAITING);
    }
    break;

  case DP_ST_WAITING:
    guard_allowed = true;
    a_lim = 0.5f;
    v_target = move_to(c, 0.0f, 0.05f, 0.5f);
    lo = -X_DOWN_LIMIT_M;
    hi = X_DOWN_LIMIT_M;
    if (!hang_ok(c) && !c->unwind_reported) {
      // Ланка висить, але з зайвим обертом дроту: підйом неможливий
      float n = roundf((c->th1 - signf_(c->th1) * PI_F) / TWO_PI_F);
      emit(out, DP_EV_TWIST_UNWIND, c->th1 * 180.0f / PI_F, n, 0);
      c->unwind_reported = true;
    }
    if (hang_ok(c))
      c->unwind_reported = false;
    if (fabsf(c->phi1) > DISTURB_ANGLE_RAD || fabsf(c->phi2) > DISTURB_ANGLE_RAD ||
        fabsf(c->w1) > DISTURB_OMEGA || fabsf(c->w2) > DISTURB_OMEGA) {
      emit(out, DP_EV_DISTURBED, c->phi1 * 180.0f / PI_F, c->phi2 * 180.0f / PI_F, 0);
      set_state(c, DP_ST_ZEROING);
    } else if ((c->pending_swingup || c->pending_sysid) && fabsf(c->x) < 0.005f &&
               fabsf(c->v) < 0.003f) {
      if (c->pending_swingup) {
        if (!hang_ok(c) || c->twist_fault) {
          emit(out, DP_EV_CMD_REJECTED, (float)DP_CMD_SWINGUP, (float)c->state, 1.0f);
        } else {
          c->swing_dir = c->th1 >= 0.0f ? 1.0f : -1.0f;
          c->swing_mode = c->pending_mode;
          emit(out, DP_EV_SWINGUP_START, mode_cfg(c->swing_mode)->T, c->swing_dir,
               (float)c->swing_mode);
          set_state(c, DP_ST_SWINGUP);
        }
      } else {
        emit(out, DP_EV_SYSID_START, 0, 0, 0);
        c->sysid_trial = 1;
        c->sysid_sub = 0;
        c->sysid_tt = 0.0f;
        c->sysid_k = 0;
        set_state(c, DP_ST_SYSID);
      }
      c->pending_swingup = c->pending_sysid = false;
      v_target = 0.0f;
    }
    break;

  case DP_ST_SWINGUP: {
    const dp_mode_cfg_t *mc = mode_cfg(c->swing_mode);
    float s = c->swing_t / mc->dt;
    int i = (int)s;
    float f = s - (float)i;
    if (i >= mc->n - 1) {
      i = mc->n - 2;
      f = 1.0f;
    }
    const dp_swing_point_t *p0 = &mc->pts[i], *p1 = &mc->pts[i + 1];
    const float sg = c->swing_dir; // дзеркало: при старті з −180° усе з мінусом
#define LERP(fld) (p0->fld + f * (p1->fld - p0->fld))
    float th1_r = LERP(th1);
    float eq_ref = 0.0f;
    if (sw_up && fabsf(mc->cable_tau) > 0.0f) {
      float w_bl = clampf((EST_UP_TH1_MAX - fabsf(c->e_th1)) / EST_UP_BLEND_RAD, 0.0f, 1.0f);
      float h_r = 0.5f * (1.0f + cosf(th1_r));
      eq_ref = (-sg * mc->cable_tau * h_r * h_r / DP_G1) * w_bl;
    }
    float e[6];
    e[0] = c->x - sg * LERP(x);
    e[1] = (c->th1 - (c->th1_eq - eq_ref)) - sg * th1_r; // θ1 НЕ загортаємо: траєкторія не виходить за межу
    e[2] = wrap_pi(c->e_th2 - sg * LERP(th2));
    e[3] = c->v - sg * LERP(v);
    e[4] = c->w1 - sg * LERP(w1);
    e[5] = c->w2 - sg * LERP(w2);
    a_cmd = sg * swing_lerp_a(mc->pts, mc->n, mc->dt, c->swing_t + DP_TAU_ACT + 0.5f * dt);
    for (int j = 0; j < 6; j++)
      a_cmd -= LERP(k[j]) * e[j];
#undef LERP
    a_cmd = clampf(a_cmd, -SWINGUP_MAX_ACCEL, SWINGUP_MAX_ACCEL);
    a_lim = SWINGUP_MAX_ACCEL;
    v_target = clampf(c->v + a_cmd * dt, -MAX_CART_VELOCITY, MAX_CART_VELOCITY);
    lo = -X_SWINGUP_ABORT_M;
    hi = X_SWINGUP_ABORT_M;
    c->swing_t += dt;

    if (fabsf(c->x) > X_SWINGUP_ABORT_M - 0.005f) {
      emit(out, DP_EV_SWINGUP_ABORT, 1.0f, c->swing_t, c->x);
      drop_to_zeroing(c);
    } else if (fabsf(e[1]) > SWINGUP_MAX_TH1_ERR) {
      emit(out, DP_EV_SWINGUP_ABORT, 2.0f, c->swing_t, e[1] * 180.0f / PI_F);
      drop_to_zeroing(c);
    } else if (fabsf(e[2]) > SWINGUP_MAX_TH2_ERR) {
      emit(out, DP_EV_SWINGUP_ABORT, 3.0f, c->swing_t, e[2] * 180.0f / PI_F);
      drop_to_zeroing(c);
    } else if (abs1 > SWINGUP_TWIST_ABORT_RAD) {
      emit(out, DP_EV_SWINGUP_ABORT, 4.0f, c->swing_t, c->th1 * 180.0f / PI_F);
      drop_to_zeroing(c);
    } else if (c->swing_t >= mc->T) {
      emit(out, DP_EV_SWINGUP_END, c->th1 * 180.0f / PI_F, c->th2 * 180.0f / PI_F, 0);
      drop_to_zeroing(c);
    }
    break;
  }

  case DP_ST_BALANCING: {
    const dp_mode_cfg_t *mc = mode_cfg(c->bal_mode);
    const float *k_bal = (c->bal_mode == DP_MODE_UP_UP) ? c->gains.k : mc->k_lqr;
    float d1, d2;
    mode_dev(c, c->bal_mode, &d1, &d2);
    c->x_int = clampf(c->x_int + c->x * dt, -BALANCE_I_CLAMP, BALANCE_I_CLAMP);
    const float s[DP_NK] = {c->x, d1 - c->th1_eq, d2, c->v, c->w1, c->w2, c->x_int};
    a_cmd = 0.0f;
    for (int j = 0; j < DP_NK; j++)
      a_cmd -= k_bal[j] * s[j];
    a_cmd = clampf(a_cmd, -MAX_CART_ACCEL, MAX_CART_ACCEL);
    a_lim = MAX_CART_ACCEL;
    v_target = clampf(c->v + a_cmd * dt, -BALANCE_MAX_VELOCITY, BALANCE_MAX_VELOCITY);
    if ((c->bal_mode == DP_MODE_DOWN_UP && !hang_ok(c)) || fabsf(d1) > mc->fall_th1 ||
        fabsf(d2) > mc->fall_th2) {
      emit(out, DP_EV_FALL, c->th1 * 180.0f / PI_F, c->th2 * 180.0f / PI_F, 0);
      drop_to_zeroing(c);
    } else if (fabsf(c->x) > X_SOFT_LIMIT_M - 0.005f) {
      emit(out, DP_EV_SOFT_LIMIT, c->x, 0, 0);
      drop_to_zeroing(c);
    }
    break;
  }

  case DP_ST_STOPPING:
    guard_allowed = true;
    a_lim = STOP_DECEL;
    v_target = 0.0f;
    lo = -RAIL_CENTER_M;
    hi = RAIL_CENTER_M;
    if (fabsf(c->v) < 1e-4f && c->state_t > 0.05f)
      set_state(c, DP_ST_ZEROING);
    break;

  case DP_ST_SYSID:
    lo = -X_DOWN_LIMIT_M;
    hi = X_DOWN_LIMIT_M;
    c->sysid_tt += dt;
    if (c->sysid_sub == 0) {
      float xp, vp;
      dp_sysid_profile(c->sysid_trial, c->sysid_tt, &xp, &vp);
      a_lim = MAX_CART_ACCEL;
      v_target = vp + 3.0f * (xp - c->x);
      if (c->sysid_tt >= dp_sysid_duration(c->sysid_trial)) {
        int n = (c->sysid_k + SYSID_LOG_DECIM - 1) / SYSID_LOG_DECIM;
        emit(out, DP_EV_SYSID_TRIAL_DONE, (float)c->sysid_trial, (float)n, 0);
        out->sysid_trial_done = true;
        c->sysid_sub = 1;
        c->sysid_tt = 0.0f;
        c->settle_t = 0.0f;
      }
    } else {
      guard_allowed = true;
      a_cmd = down_accel(c);
      a_lim = DOWN_MAX_ACCEL;
      v_target = clampf(c->v + a_cmd * dt, -DOWN_MAX_VELOCITY, DOWN_MAX_VELOCITY);
      c->settle_t = is_settled_down(c) ? c->settle_t + dt : 0.0f;
      bool calm = c->settle_t >= SETTLE_TIME_S || c->sysid_tt >= SYSID_DAMP_TIMEOUT_S;
      if (calm && c->sysid_tt > 1.0f && in->sysid_buffer_free && !out->sysid_trial_done) {
        c->sysid_trial++;
        if (c->sysid_trial > SYSID_NUM_TRIALS) {
          emit(out, DP_EV_SYSID_ALL_DONE, 0, 0, 0);
          c->sysid_trial = 0;
          set_state(c, DP_ST_ZEROING);
        } else {
          emit(out, DP_EV_SYSID_NEXT, (float)c->sysid_trial, 0, 0);
          c->sysid_sub = 0;
          c->sysid_tt = 0.0f;
          c->sysid_k = 0;
        }
      }
    }
    break;

  default:
    v_target = 0.0f;
    break;
  }

  // ---- 6б. Захист від перекруту (поверх гасіння/очікування/зупинки) ----
  float a_guard;
  bool guard = guard_allowed && c->homed && twist_guard_accel(c, &a_guard);
  if (guard) {
    if (!c->twist_guard)
      emit(out, DP_EV_TWIST_GUARD, c->th1 * 180.0f / PI_F, c->w1, 0);
    a_lim = TWIST_GUARD_ACCEL;
    v_target = clampf(c->v + a_guard * dt, -MAX_CART_VELOCITY, MAX_CART_VELOCITY);
    lo = -X_SOFT_LIMIT_M;
    hi = X_SOFT_LIMIT_M;
  }
  c->twist_guard = guard;

  // ---- 7. Безпека: гальмівний шлях, межі швидкості, стопери ----
  if (shape)
    v_target = shape_velocity(v_target, c->x, lo, hi, 0.8f * a_lim);
  v_target = clampf(v_target, -MAX_CART_VELOCITY, MAX_CART_VELOCITY);
  const float v_step_max = (float)MAX_STEP_FREQ_HZ / STEPS_PER_METER;
  v_target = clampf(v_target, -v_step_max, v_step_max);

  float dv = clampf(v_target - c->v, -a_lim * dt, a_lim * dt);
  float v_new = c->v + dv;
  if ((in->stop_left && v_new < 0.0f) || (in->stop_right && v_new > 0.0f))
    v_new = 0.0f;
  c->a = (v_new - c->v) / dt;
  c->v = v_new;
  out->v_cmd = c->v;

  // ---- 8. Запис SysID ----
  if (c->state == DP_ST_SYSID && c->sysid_sub == 0) {
    if (c->sysid_k % SYSID_LOG_DECIM == 0) {
      out->sysid_sample = true;
      out->sysid_trial = c->sysid_trial;
      out->sysid_index = c->sysid_k / SYSID_LOG_DECIM;
      out->sysid_x = c->x;
      out->sysid_v = c->v;
      out->sysid_ticks1 = ENC1_DIR * (in->enc1_ticks - c->enc1_zero);
      out->sysid_ticks2 = ENC2_DIR * (in->enc2_ticks - c->enc2_zero);
    }
    c->sysid_k++;
  } else if (c->rec_active) {
    int idx = c->rec_k / SYSID_LOG_DECIM;
    if (c->rec_k % SYSID_LOG_DECIM == 0 && idx < SYSID_MAX_SAMPLES) {
      out->sysid_sample = true;
      out->sysid_trial = DP_SWINGLOG_TRIAL;
      out->sysid_index = idx;
      out->sysid_x = c->x;
      out->sysid_v = c->v;
      out->sysid_ticks1 = ENC1_DIR * (in->enc1_ticks - c->enc1_zero);
      out->sysid_ticks2 = ENC2_DIR * (in->enc2_ticks - c->enc2_zero);
    }
    c->rec_k++;
    if (c->state != DP_ST_SWINGUP && c->state != DP_ST_BALANCING)
      c->rec_after += dt;
    if (c->rec_after >= SWINGLOG_AFTER_S || idx + 1 >= SYSID_MAX_SAMPLES) {
      c->rec_active = false;
      out->sysid_trial_done = true;
      emit(out, DP_EV_SWINGLOG_DONE, (float)(idx + 1), 0, 0);
    }
  }

  // ---- 9. Автокорекція нулів енкодерів (ЗБЕРІГАЄ ОБЕРТИ — це облік перекруту) ----
  bool idle = c->state == DP_ST_ZEROING || c->state == DP_ST_WAITING ||
              (c->state == DP_ST_SYSID && c->sysid_sub == 1);
  if (idle && fabsf(c->v) < 0.003f && fabsf(c->phi1) < REST_MAX_ANGLE_RAD &&
      fabsf(c->phi2) < REST_MAX_ANGLE_RAD) {
    if (c->rest_t == 0.0f) {
      c->rest_min1 = c->rest_max1 = in->enc1_ticks;
      c->rest_min2 = c->rest_max2 = in->enc2_ticks;
    }
    if (in->enc1_ticks < c->rest_min1)
      c->rest_min1 = in->enc1_ticks;
    if (in->enc1_ticks > c->rest_max1)
      c->rest_max1 = in->enc1_ticks;
    if (in->enc2_ticks < c->rest_min2)
      c->rest_min2 = in->enc2_ticks;
    if (in->enc2_ticks > c->rest_max2)
      c->rest_max2 = in->enc2_ticks;
    if (c->rest_max1 - c->rest_min1 > REST_MAX_TICKS1 ||
        c->rest_max2 - c->rest_min2 > REST_MAX_TICKS2) {
      c->rest_t = 0.0f;
    } else {
      c->rest_t += dt;
      if (c->rest_t >= REST_TIME_S) {
        // Ланка 1 висить: θ1 = th1_ref + 2π·n (n — ціле, обертів не губимо)
        int32_t mid1 = c->rest_min1 + (c->rest_max1 - c->rest_min1 + 1) / 2;
        int32_t mid2 = c->rest_min2 + (c->rest_max2 - c->rest_min2 + 1) / 2;
        const int32_t cpr1 = (int32_t)ENC1_CPR, cpr2 = (int32_t)ENC2_CPR;
        int32_t n1 = (int32_t)lroundf((float)(mid1 - c->enc1_zero) / (float)cpr1);
        int32_t n2 = (int32_t)lroundf((float)(mid2 - c->enc2_zero) / (float)cpr2);
        int32_t z1 = mid1 - n1 * cpr1, z2 = mid2 - n2 * cpr2;
        int32_t d1 = z1 - c->enc1_zero, d2 = z2 - c->enc2_zero;
        c->enc1_zero = z1;
        c->enc2_zero = z2;
        c->e_th1 = meas_th1(c, in->enc1_ticks);
        c->e_th2 = c->e_th1 + meas_beta(c, in->enc2_ticks);
        c->e_b1 = c->e_b2 = 0.0f;
        c->zero_valid = c->zero_fresh = true;
        refresh_angles(c);
        if (d1 > 3 || d1 < -3 || d2 > 10 || d2 < -10)
          emit(out, DP_EV_ZERO_CORRECTED, (float)d1 * 360.0f / ENC1_CPR,
               (float)d2 * 360.0f / ENC2_CPR, 0);
        c->rest_t = 0.0f;
      }
    }
  } else {
    c->rest_t = 0.0f;
  }
}

// -----------------------------------------------------------------------------
// Текстові назви
// -----------------------------------------------------------------------------
const char *dp_state_name(dp_state_t s) {
  switch (s) {
  case DP_ST_HOMING_SEEK:
    return "ПОШУК НУЛЯ";
  case DP_ST_HOMING_CENTER:
    return "ВИЇЗД У ЦЕНТР";
  case DP_ST_ZEROING:
    return "ЗАНУЛЕННЯ ВНИЗУ";
  case DP_ST_WAITING:
    return "ОЧІКУЄ '1-4'";
  case DP_ST_SWINGUP:
    return "ПІДЙОМ";
  case DP_ST_BALANCING:
    return "БАЛАНС";
  case DP_ST_STOPPING:
    return "ЗУПИНКА";
  case DP_ST_SYSID:
    return "SYSID";
  default:
    return "?";
  }
}

const char *dp_mode_name(dp_mode_t m) {
  switch (m) {
  case DP_MODE_UP_UP:
    return "обидва вверх";
  case DP_MODE_UP_DOWN:
    return "1-й вверх, 2-й вниз";
  case DP_MODE_DOWN_UP:
    return "1-й вниз, 2-й вверх";
  case DP_MODE_DOWN_DOWN:
    return "обидва вниз";
  default:
    return "?";
  }
}

const char *dp_mode_tag(dp_mode_t m) {
  switch (m) {
  case DP_MODE_UP_UP:
    return "↑↑";
  case DP_MODE_UP_DOWN:
    return "↑↓";
  case DP_MODE_DOWN_UP:
    return "↓↑";
  case DP_MODE_DOWN_DOWN:
    return "↓↓";
  default:
    return "?";
  }
}

int dp_event_format(const dp_event_t *e, char *buf, int n) {
  switch (e->code) {
  case DP_EV_BOOT:
    return snprintf(buf, n,
                    "Старт ядра (подвійний, %d Гц). Обидві ланки мають висіти; θ1 = %+.0f°.",
                    CTRL_RATE_HZ, BOOT_HANG_SIDE >= 0 ? 180.0 : -180.0);
  case DP_EV_HOMED:
    return snprintf(buf, n, "Стопер знайдено: X=%+.4f м (корекція %+.1f мм). Виїзд у центр...",
                    e->a, e->b);
  case DP_EV_HOMING_NO_STOPPER:
    return snprintf(buf, n, "УВАГА: стопер не знайдено! Поточне місце прийнято за X=0.");
  case DP_EV_CENTERED:
    return snprintf(buf, n, "Візок у центрі. Гасіння коливань...");
  case DP_EV_SETTLED:
    return snprintf(buf, n, "Маятник спокійний внизу. Очікую команду [1-4/s] / [i].");
  case DP_EV_DISTURBED:
    return snprintf(buf, n, "Порушення спокою (φ1 %+.1f°, φ2 %+.1f°). Гасіння...", e->a, e->b);
  case DP_EV_SWINGUP_START:
    return snprintf(buf, n, "СТАРТ ПІДЙОМУ %s [%s] (%.1f с + TVLQR, %s)",
                    dp_mode_tag((dp_mode_t)(int)e->c), dp_mode_name((dp_mode_t)(int)e->c), e->a,
                    e->b > 0 ? "θ1: +180°" : "θ1: −180°, дзеркально");
  case DP_EV_SWINGUP_ABORT:
    if (e->a == 1.0f)
      return snprintf(buf, n, "Підйом скасовано: X=%+.3f м за межею (t=%.2f с)", e->c, e->b);
    if (e->a == 4.0f)
      return snprintf(buf, n, "Підйом скасовано: перекрут θ1=%+.0f° (t=%.2f с)", e->c, e->b);
    return snprintf(buf, n, "Підйом скасовано: ланка %d відхилилась від плану на %.0f° (t=%.2f с)",
                    e->a == 2.0f ? 1 : 2, e->c, e->b);
  case DP_EV_SWINGUP_END:
    return snprintf(buf, n, "Траєкторія скінчилась без захоплення (θ1=%+.1f°, θ2=%+.1f°)", e->a,
                    e->b);
  case DP_EV_CATCH:
    return snprintf(buf, n, "ВЕРХ ЗЛОВЛЕНО: БАЛАНС (θ1=%+.1f°, θ2=%+.1f°, X=%+.3f)", e->a, e->b,
                    e->c);
  case DP_EV_FALL:
    return snprintf(buf, n, "Маятник упав (θ1=%+.1f°, θ2=%+.1f°). Гасіння...", e->a, e->b);
  case DP_EV_SOFT_LIMIT:
    return snprintf(buf, n, "Програмна межа рейки X=%+.3f м. Гасіння...", e->a);
  case DP_EV_STOPPER:
    return snprintf(buf, n, "Контакт зі стопером %s! Корекція X %+.1f мм (втрачені кроки?)",
                    e->a < 0 ? "ЛІВИМ" : "ПРАВИМ", e->b);
  case DP_EV_ZERO_CORRECTED:
    return snprintf(buf, n, "Нулі енкодерів скориговано: ланка 1 %+.1f°, ланка 2 %+.1f°", e->a,
                    e->b);
  case DP_EV_SYSID_START:
    return snprintf(buf, n, "СТАРТ SysID (%d тріали)", SYSID_NUM_TRIALS);
  case DP_EV_SYSID_TRIAL_DONE:
    return snprintf(buf, n, "SysID тріал %d завершено (%d зразків)", (int)e->a, (int)e->b);
  case DP_EV_SYSID_NEXT:
    return snprintf(buf, n, "SysID: старт тріалу %d", (int)e->a);
  case DP_EV_SYSID_ALL_DONE:
    return snprintf(buf, n, "SysID: усі тріали завершено");
  case DP_EV_CMD_REJECTED:
    if (e->c == 1.0f)
      return snprintf(buf, n, "Команду відхилено: ланка 1 перекручена (див. θ1), спершу розкрутіть");
    return snprintf(buf, n, "Команду відхилено (код %d) у стані '%s'", (int)e->a,
                    dp_state_name((dp_state_t)(int)e->b));
  case DP_EV_MANUAL_CENTER:
    return snprintf(buf, n, "Ручне встановлення центру (стара X=%+.3f м)", e->a);
  case DP_EV_ABORT_CMD:
    return snprintf(buf, n, "СТОП за командою (стан '%s')",
                    dp_state_name((dp_state_t)(int)e->a));
  case DP_EV_TWIST_GUARD:
    return snprintf(buf, n, "ЗАХИСТ ПЕРЕКРУТУ: θ1=%+.0f°, ω1=%+.1f — візок гальмує ланку 1",
                    e->a, e->b);
  case DP_EV_TWIST_LIMIT:
    return snprintf(buf, n, "!!! МЕЖА ПЕРЕКРУТУ ПЕРЕЙДЕНА: θ1=%+.0f° (дозволено ±360°)", e->a);
  case DP_EV_TWIST_UNWIND:
    return snprintf(buf, n,
                    "Дріт перекручено (θ1=%+.0f°): розкрутіть ланку 1 на %d об., "
                    "проводячи її вгору через %s бік (або [f], якщо облік хибний)",
                    e->a, (int)fabsf(e->b), e->b > 0 ? "ЛІВИЙ (−X)" : "ПРАВИЙ (+X)");
  case DP_EV_TWIST_OK:
    return snprintf(buf, n, "Перекрут у нормі: θ1=%+.0f°", e->a);
  case DP_EV_SWINGLOG_DONE:
    return snprintf(buf, n, "Запис підйому/балансу: %d зразків (double_pendulum/swingup_log.py)",
                    (int)e->a);
  case DP_EV_SIDE_SET:
    return snprintf(buf, n, "Облік перекруту змінено: тепер θ1=%+.0f°", e->a);
  case DP_EV_MODE_SET:
    if ((int)e->b == 2)
      return snprintf(buf, n, "Режим %s (%s) уже активний",
                      dp_mode_tag((dp_mode_t)(int)e->a), dp_mode_name((dp_mode_t)(int)e->a));
    if ((int)e->b == 1)
      return snprintf(buf, n, "Перемикання режиму → %s (%s): гасіння перед запуском...",
                      dp_mode_tag((dp_mode_t)(int)e->a), dp_mode_name((dp_mode_t)(int)e->a));
    return snprintf(buf, n, "Режим: %s (%s)", dp_mode_tag((dp_mode_t)(int)e->a),
                    dp_mode_name((dp_mode_t)(int)e->a));
  default:
    return snprintf(buf, n, "Подія %d", e->code);
  }
}
