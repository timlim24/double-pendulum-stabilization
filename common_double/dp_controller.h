#pragma once
// =============================================================================
// ЯДРО КЕРУВАННЯ: ПОДВІЙНИЙ МАЯТНИК НА ВІЗКУ (портативний C, без ESP-IDF)
//
// Та сама архітектура, що й у одинарного (common/controller.c), але окремий код:
//   * на ESP32 — esp32_double_pendulum/main/main.c викликає dp_step() на 500 Гц
//   * на ПК    — double_pendulum/ через ctypes (common_double/host/dp_host_api.c)
//
// Кути — від ВЕРХНЬОЇ вертикалі, абсолютні (відносно світу):
//   θ1 — ланка 1, рахується З ОБЕРТАМИ (без загортання): це і є перекрут дроту
//        енкодера 2. 0 = вгору, ±π = висить, межа конструкції |θ1| ≤ 2π.
//   θ2 — ланка 2 (абсолютний), у телеметрії загорнутий у (−π, π].
//   θ > 0 — ланка нахилена в бік −X (як у одинарного).
// Модель (кінематичний візок, вхід — прискорення a):
//   [J1          c12·cos(θ1−θ2)] [θ1'']   [G1 sinθ1 + γ1 a cosθ1 − c12 sin(θ1−θ2) ω2² + τ1]
//   [c12·cos(θ1−θ2)          J2] [θ2''] = [G2 sinθ2 + γ2 a cosθ2 + c12 sin(θ1−θ2) ω1² + τ2]
//   τ1, τ2 — тертя в шарнірах (головний — по ω1, лікоть — по ω2−ω1).
// =============================================================================

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  DP_ST_HOMING_SEEK = 0, // пошук стопера
  DP_ST_HOMING_CENTER,   // виїзд у центр
  DP_ST_ZEROING,         // гасіння коливань обох ланок + центрування
  DP_ST_WAITING,         // спокій внизу, очікування команди
  DP_ST_SWINGUP,         // підйом за траєкторією + TVLQR
  DP_ST_BALANCING,       // LQR у верхній точці
  DP_ST_STOPPING,        // плавне гальмування (після контакту зі стопером)
  DP_ST_SYSID,           // автономна ідентифікація
  DP_ST_COUNT
} dp_state_t;

typedef enum {
  DP_MODE_UP_UP = 0,     // [1] / [s]: ↑↑ обидва вверх (θ1=0°, θ2=0°)
  DP_MODE_UP_DOWN = 1,   // [2]: ↑↓ 1-й вверх, 2-й вниз (θ1=0°, θ2=180°)
  DP_MODE_DOWN_UP = 2,   // [3]: ↓↑ 1-й вниз, 2-й вверх (θ1=±180°, θ2=0°)
  DP_MODE_DOWN_DOWN = 3, // [4] / [0]: ↓↓ обидва вниз (активне гасіння + центр)
  DP_MODE_COUNT
} dp_mode_t;

// Команди (бітова маска в dp_input_t.cmd)
enum {
  DP_CMD_SWINGUP = 1u << 0,    // 's' / '1' — підйом ↑↑
  DP_CMD_SET_CENTER = 1u << 1, // 'c'
  DP_CMD_HOME = 1u << 2,       // 'h'
  DP_CMD_SYSID = 1u << 3,      // 'i'
  DP_CMD_ABORT = 1u << 4,      // 'x'
  DP_CMD_FLIP_SIDE = 1u << 5,  // 'f' — облік перекруту: ланка висить з іншого боку (±180°)
  DP_CMD_SWING_UD = 1u << 6,   // '2' — підйом ↑↓ (1-й вверх, 2-й вниз)
  DP_CMD_SWING_DU = 1u << 7,   // '3' — підйом ↓↑ (1-й вниз, 2-й вверх)
  DP_CMD_MODE_DD = 1u << 8,    // '4' / '0' — ↓↓ обидва вниз (активне гасіння)
};

typedef enum {
  DP_EV_NONE = 0,
  DP_EV_BOOT,
  DP_EV_HOMED,             // a = X, b = корекція (мм)
  DP_EV_HOMING_NO_STOPPER,
  DP_EV_CENTERED,
  DP_EV_SETTLED,
  DP_EV_DISTURBED,         // a = φ1°, b = φ2°
  DP_EV_SWINGUP_START,     // a = тривалість, b = напрямок (±1)
  DP_EV_SWINGUP_ABORT,     // a = причина (1 = X, 2 = θ1, 3 = θ2, 4 = перекрут), b = t, c = значення
  DP_EV_SWINGUP_END,
  DP_EV_CATCH,             // a = θ1°, b = θ2°, c = X
  DP_EV_FALL,              // a = θ1°, b = θ2°
  DP_EV_SOFT_LIMIT,        // a = X
  DP_EV_STOPPER,           // a = сторона, b = корекція X (мм), c = стан
  DP_EV_ZERO_CORRECTED,    // a = енкодер 1 (°), b = енкодер 2 (°)
  DP_EV_SYSID_START,
  DP_EV_SYSID_TRIAL_DONE,  // a = тріал, b = к-сть зразків
  DP_EV_SYSID_NEXT,
  DP_EV_SYSID_ALL_DONE,
  DP_EV_CMD_REJECTED,      // a = код команди, b = стан, c = причина (0 = стан, 1 = перекрут)
  DP_EV_MANUAL_CENTER,
  DP_EV_ABORT_CMD,
  DP_EV_TWIST_GUARD,       // a = θ1° — захист від перекруту: візок гальмує ланку 1
  DP_EV_TWIST_LIMIT,       // a = θ1° — межа перекруту перейдена!
  DP_EV_TWIST_UNWIND,      // a = θ1°, b = обертів розкрутити (±) — ланка висить перекручена
  DP_EV_TWIST_OK,          // a = θ1° — перекрут знову в нормі
  DP_EV_SIDE_SET,          // a = новий θ1°
  DP_EV_SWINGLOG_DONE,     // a = к-сть зразків — запис підйому готовий до вивантаження
  DP_EV_MODE_SET,          // a = dp_mode_t, b = 0 (внизу) / 1 (перехід) / 2 (вже активний)
  DP_EV_COUNT
} dp_event_code_t;

typedef struct {
  int code;
  float a, b, c;
} dp_event_t;

typedef struct {
  int32_t enc1_ticks; // сирий лічильник енкодера 1 (з накопиченням переповнень)
  int32_t enc2_ticks; // сирий лічильник енкодера 2
  float cart_x;       // м, з лічильника кроків (+ калібрування)
  bool stop_left;
  bool stop_right;
  uint32_t cmd;
  bool sysid_buffer_free;
} dp_input_t;

#define DP_MAX_EVENTS 4
#define DP_SWINGLOG_TRIAL 10 // номер "тріалу" для запису підйому у вивантаженні SysID

typedef struct {
  float v_cmd;
  bool hard_stop;
  bool set_x;
  float set_x_value;
  int n_events;
  dp_event_t events[DP_MAX_EVENTS];
  // SysID (250 Гц)
  bool sysid_sample;
  int sysid_trial;
  int sysid_index;
  float sysid_x, sysid_v;
  int32_t sysid_ticks1; // тіки енкодера 1 відносно низу (0 = висить)
  int32_t sysid_ticks2; // тіки енкодера 2 відносно "ланки в лінію" (0)
  bool sysid_trial_done;
} dp_output_t;

#define DP_NK 7 // [x, θ1, θ2, v, ω1, ω2, ∫x]

typedef struct {
  float k[DP_NK];
} dp_gains_t;

typedef struct {
  // ---- Публічна телеметрія ----
  dp_state_t state;
  float t;
  float x, v, a;
  float th1;   // θ1 з обертами (перекрут), від верху
  float th2;   // θ2 від верху, (−π, π]
  float phi1;  // ланка 1 від низу, (−π, π]
  float phi2;  // ланка 2 від низу, (−π, π]
  float w1, w2;
  int32_t enc1_zero, enc2_zero;
  float th1_ref; // ±π: кут θ1, що відповідає enc1_zero (сторона висіння)
  bool homed;
  bool stop_left, stop_right;
  float swing_t;
  float swing_dir;        // ±1: напрямок підйому (дзеркало траєкторії)
  dp_mode_t bal_mode;     // поточний або останній режим балансу (↑↑ / ↑↓ / ↓↑)
  dp_mode_t swing_mode;   // режим активного підйому
  dp_mode_t pending_mode; // режим, поставлений у чергу на підйом після заспокоєння
  int sysid_trial;
  bool twist_guard;  // зараз діє захист від перекруту
  bool twist_fault;  // |θ1| > межі (було або є) — підйом заблоковано, доки не розкрутять
  bool zero_valid;   // нулі енкодерів хоч раз скориговано за спокоєм (можна ловити верх)
  bool zero_fresh;   // ... і після останнього входу в гасіння (можна в ОЧІКУЄ)

  // ---- Внутрішнє ----
  dp_gains_t gains;
  float v_act;        // оцінка фактичної швидкості приводу (лаг DP_TAU_ACT)
  float e_th1, e_th2; // оцінювач: абсолютні нерозгорнуті кути
  float e_w1, e_w2;
  float e_b1, e_b2; // оцінка похибки кутового прискорення моделі (рад/с^2)
  float th1_eq;     // оцінений кут рівноваги ланки 1 під моментом кабелю (рад)
  float x_int;
  float state_t;
  float settle_t;
  float homing_start_x;
  bool pending_swingup, pending_sysid;
  float pending_t;
  bool prev_left, prev_right;
  bool catch_armed;
  bool unwind_reported;
  float hand_hold_t;
  int hand_hold_mode;
  float rest_t;
  int32_t rest_min1, rest_max1, rest_min2, rest_max2;
  // запис підйому (через буфер SysID, тріал DP_SWINGLOG_TRIAL)
  bool rec_active;
  int rec_k;
  float rec_after;
  int sysid_sub;
  float sysid_tt;
  int sysid_k;
  bool sysid_buffer_free;
} dp_t;

void dp_init(dp_t *c, int32_t enc1_at_boot, int32_t enc2_at_boot);
void dp_step(dp_t *c, const dp_input_t *in, dp_output_t *out);

const char *dp_state_name(dp_state_t s);
const char *dp_mode_name(dp_mode_t m);
const char *dp_mode_tag(dp_mode_t m);
int dp_event_format(const dp_event_t *ev, char *buf, int n);

float dp_sysid_duration(int trial);
void dp_sysid_profile(int trial, float t, float *x, float *v);

// Модель (та сама, що в оцінювачі): кутові прискорення ланок
void dp_model_acc(float th1, float th2, float w1, float w2, float a, float *a1, float *a2);

#ifdef __cplusplus
}
#endif
