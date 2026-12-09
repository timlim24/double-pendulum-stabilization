// =============================================================================
// ESP32: ПОДВІЙНИЙ маятник на візку — обгортка над ядром common_double/dp_controller.c
//
// Та сама схема, що й у одинарного (esp32_cart_pole/main/main.c):
//  * control_task (ядро 1, макс. пріоритет, 500 Гц): датчики -> dp_step() ->
//    генератор кроків. НІЧОГО не друкує.
//  * io_task (ядро 0): команди з UART, події, телеметрія 10 Гц, вивантаження SysID.
//
// Команди з консолі (double_pendulum/cli_control.py або idf.py monitor):
//   1 / s — ↑↑ обидва вверх, 2 — ↑↓ 1-й вверх 2-й вниз,
//   3 — ↓↑ 1-й вниз 2-й вверх, 4 / 0 — ↓↓ обидва вниз (гасіння),
//   x / пробіл — стоп, h — хомінг, c — поточне місце = центр,
//   i — SysID, f — ланка 1 висить з іншого боку (облік перекруту ±180°)
// =============================================================================
#include "dp_config.h"
#include "dp_controller.h"
#include "encoders.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "stepper.h"
#include "stoppers.h"
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static const char *TAG = "DOUBLE_PEND";

static volatile uint32_t s_cmd_bits = 0;
static QueueHandle_t s_event_q;
static volatile uint32_t s_events_dropped = 0;

typedef struct {
  dp_state_t state;
  dp_mode_t mode;
  float x, v, th1, th2, phi1, phi2, w1, w2;
  int32_t enc1, enc2, zero1, zero2;
  bool homed, stop_l, stop_r, guard, fault;
  uint32_t loop_us_max, period_us_max, overruns;
} telemetry_t;

static telemetry_t s_tel;
static portMUX_TYPE s_tel_mux = portMUX_INITIALIZER_UNLOCKED;

// ---- Буфер SysID ----
typedef struct {
  float x, v;
  int32_t t1, t2;
} sysid_rec_t;
static sysid_rec_t s_sysid_buf[SYSID_MAX_SAMPLES];
static volatile int s_sysid_n = 0;
static volatile int s_sysid_trial = 0;
static volatile bool s_sysid_dump_pending = false;
static volatile bool s_sysid_buffer_free = true;

// =============================================================================
// КОНТУР КЕРУВАННЯ 500 Гц
// =============================================================================
static void control_task(void *arg) {
  static dp_t ctrl;
  dp_input_t in;
  dp_output_t out;

  dp_init(&ctrl, encoder1_get_count(), encoder2_get_count());

  const TickType_t period = pdMS_TO_TICKS(1000 / CTRL_RATE_HZ);
  const TickType_t step_ticks = period > 0 ? period : 1;
  TickType_t last_wake = xTaskGetTickCount();
  int64_t t_prev = 0;
  uint32_t loop_max = 0, period_max = 0, overruns = 0;

  while (1) {
    vTaskDelayUntil(&last_wake, step_ticks);
    TickType_t now_tick = xTaskGetTickCount();
    if ((TickType_t)(now_tick - last_wake) >= step_ticks) {
      last_wake = now_tick;
      overruns++;
    }
    int64_t t0 = esp_timer_get_time();
    if (t_prev > 0) {
      uint32_t per = (uint32_t)(t0 - t_prev);
      if (per > period_max)
        period_max = per;
    }
    t_prev = t0;

    // 1. Датчики
    stoppers_update();
    in.enc1_ticks = encoder1_get_count();
    in.enc2_ticks = encoder2_get_count();
    in.cart_x = stepper_get_position_m();
    in.stop_left = stopper_left_pressed();
    in.stop_right = stopper_right_pressed();
    in.cmd = __atomic_exchange_n(&s_cmd_bits, 0, __ATOMIC_ACQ_REL);
    in.sysid_buffer_free = s_sysid_buffer_free;

    // 2. Ядро керування (той самий код, що в симуляції)
    dp_step(&ctrl, &in, &out);

    // 3. Виконання
    if (out.set_x)
      stepper_set_position_m(out.set_x_value);
    if (out.hard_stop)
      stepper_stop();
    stepper_set_velocity(out.v_cmd);
    stepper_tick(CTRL_DT);

    // 4. Події -> черга
    for (int i = 0; i < out.n_events; i++) {
      if (xQueueSend(s_event_q, &out.events[i], 0) != pdTRUE)
        s_events_dropped++;
    }

    // 5. SysID
    if (out.sysid_sample) {
      if (out.sysid_index == 0)
        s_sysid_n = 0;
      if (s_sysid_n < SYSID_MAX_SAMPLES) {
        s_sysid_buf[s_sysid_n].x = out.sysid_x;
        s_sysid_buf[s_sysid_n].v = out.sysid_v;
        s_sysid_buf[s_sysid_n].t1 = out.sysid_ticks1;
        s_sysid_buf[s_sysid_n].t2 = out.sysid_ticks2;
        s_sysid_n++;
      }
      s_sysid_trial = out.sysid_trial;
    }
    if (out.sysid_trial_done) {
      s_sysid_buffer_free = false;
      s_sysid_dump_pending = true;
    }

    // 6. Знімок телеметрії
    uint32_t loop_us = (uint32_t)(esp_timer_get_time() - t0);
    if (loop_us > loop_max)
      loop_max = loop_us;
    taskENTER_CRITICAL(&s_tel_mux);
    s_tel.state = ctrl.state;
    s_tel.mode = (ctrl.state == DP_ST_SWINGUP)
                     ? ctrl.swing_mode
                     : ((ctrl.state == DP_ST_BALANCING)
                            ? ctrl.bal_mode
                            : (ctrl.pending_swingup ? ctrl.pending_mode : DP_MODE_DOWN_DOWN));
    s_tel.x = ctrl.x;
    s_tel.v = ctrl.v;
    s_tel.th1 = ctrl.th1;
    s_tel.th2 = ctrl.th2;
    s_tel.phi1 = ctrl.phi1;
    s_tel.phi2 = ctrl.phi2;
    s_tel.w1 = ctrl.w1;
    s_tel.w2 = ctrl.w2;
    s_tel.enc1 = in.enc1_ticks;
    s_tel.enc2 = in.enc2_ticks;
    s_tel.zero1 = ctrl.enc1_zero;
    s_tel.zero2 = ctrl.enc2_zero;
    s_tel.homed = ctrl.homed;
    s_tel.stop_l = in.stop_left;
    s_tel.stop_r = in.stop_right;
    s_tel.guard = ctrl.twist_guard;
    s_tel.fault = ctrl.twist_fault;
    s_tel.loop_us_max = loop_max;
    s_tel.period_us_max = period_max;
    s_tel.overruns = overruns;
    taskEXIT_CRITICAL(&s_tel_mux);
  }
}

// =============================================================================
// ВВІД/ВИВІД
// =============================================================================
static void handle_input(void) {
  char c;
  while (read(STDIN_FILENO, &c, 1) > 0) {
    uint32_t bit = 0;
    switch (c) {
    case '1':
    case 's':
    case 'S':
      bit = DP_CMD_SWINGUP;
      break;
    case '2':
      bit = DP_CMD_SWING_UD;
      break;
    case '3':
      bit = DP_CMD_SWING_DU;
      break;
    case '4':
    case '0':
      bit = DP_CMD_MODE_DD;
      break;
    case 'x':
    case 'X':
    case ' ':
      bit = DP_CMD_ABORT;
      break;
    case 'h':
    case 'H':
      bit = DP_CMD_HOME;
      break;
    case 'c':
    case 'C':
      bit = DP_CMD_SET_CENTER;
      break;
    case 'i':
    case 'I':
      bit = DP_CMD_SYSID;
      break;
    case 'f':
    case 'F':
      bit = DP_CMD_FLIP_SIDE;
      break;
    default:
      break;
    }
    if (bit)
      __atomic_fetch_or(&s_cmd_bits, bit, __ATOMIC_ACQ_REL);
  }
}

static void print_events(void) {
  dp_event_t ev;
  char buf[192];
  while (xQueueReceive(s_event_q, &ev, 0) == pdTRUE) {
    dp_event_format(&ev, buf, sizeof(buf));
    printf("EVT:%d %s\r\n", ev.code, buf);
  }
  if (s_events_dropped) {
    printf("EVT:0 (втрачено подій: %lu)\r\n", (unsigned long)s_events_dropped);
    s_events_dropped = 0;
  }
}

static void dump_sysid(void) {
  int n = s_sysid_n;
  float dt = CTRL_DT * SYSID_LOG_DECIM;
  printf("SYSID_BEGIN,%d,%d,%.4f\r\n", s_sysid_trial, n, dt);
  for (int i = 0; i < n; i++) {
    printf("D,%d,%.5f,%.4f,%ld,%ld\r\n", i, s_sysid_buf[i].x, s_sysid_buf[i].v,
           (long)s_sysid_buf[i].t1, (long)s_sysid_buf[i].t2);
    if ((i & 15) == 15)
      vTaskDelay(1);
  }
  printf("SYSID_END,%d\r\n", s_sysid_trial);
  s_sysid_dump_pending = false;
  s_sysid_buffer_free = true;
}

static void io_task(void *arg) {
  int tick = 0;
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(20));
    handle_input();
    print_events();
    if (s_sysid_dump_pending) {
      dump_sysid();
      continue;
    }
    if (++tick < 5) // телеметрія 10 Гц
      continue;
    tick = 0;

    telemetry_t t;
    taskENTER_CRITICAL(&s_tel_mux);
    t = s_tel;
    taskEXIT_CRITICAL(&s_tel_mux);

    const float r2d = 180.0f / (float)M_PI;
    const char *tw = t.fault ? "МЕЖА!" : (t.guard ? "ЗАХИСТ" : "OK");
    char st_buf[36];
    if (t.state == DP_ST_SWINGUP || t.state == DP_ST_BALANCING)
      snprintf(st_buf, sizeof(st_buf), "%s %s", dp_state_name(t.state), dp_mode_tag(t.mode));
    else
      snprintf(st_buf, sizeof(st_buf), "%s", dp_state_name(t.state));
    printf("[%s] X:%+6.3fm | V:%+5.2fm/s | L:%d R:%d | θ1:%+7.1f° θ2:%+6.1f° "
           "(низ %+6.1f° %+6.1f°) | w1:%+5.2f w2:%+5.2f | перекрут:%s | "
           "Тіки:%ld/%ld Нуль:%ld/%ld | %s%s | цикл:%luмкс пер:%luмкс проп:%lu\r\n",
           st_buf, t.x, t.v, t.stop_l ? 0 : 1, t.stop_r ? 0 : 1, t.th1 * r2d,
           t.th2 * r2d, t.phi1 * r2d, t.phi2 * r2d, t.w1, t.w2, tw, (long)t.enc1, (long)t.enc2,
           (long)t.zero1, (long)t.zero2, t.homed ? "home OK" : "НЕ КАЛІБР.",
           stepper_counter_ok() ? "" : " (!PCNT)", (unsigned long)t.loop_us_max,
           (unsigned long)t.period_us_max, (unsigned long)t.overruns);
  }
}

void app_main(void) {
  ESP_LOGI(TAG, "Подвійний маятник: рейка %.1f см, контур %d Гц, межа перекруту ±%.0f°",
           RAIL_BETWEEN_STOPPERS_M * 100.0f, CTRL_RATE_HZ, TWIST_LIMIT_RAD * 180.0f / (float)M_PI);
  if (configTICK_RATE_HZ < CTRL_RATE_HZ)
    ESP_LOGE(TAG, "CONFIG_FREERTOS_HZ=%d < %d — контур не встигне! Встановіть 1000.",
             configTICK_RATE_HZ, CTRL_RATE_HZ);

  int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
  fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);

  s_event_q = xQueueCreate(32, sizeof(dp_event_t));
  stoppers_init();
  stepper_init();
  encoders_init();
  vTaskDelay(pdMS_TO_TICKS(300)); // ланки мають висіти спокійно: старт = низ

  xTaskCreatePinnedToCore(control_task, "control", 6144, NULL, configMAX_PRIORITIES - 1, NULL, 1);
  xTaskCreatePinnedToCore(io_task, "io", 6144, NULL, 3, NULL, 0);
}
