#include "encoders.h"
#include "dp_config.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_err.h"

#define ENC_PCNT_LIMIT 30000

static pcnt_unit_handle_t s_unit1 = NULL;
static pcnt_unit_handle_t s_unit2 = NULL;

// Квадратура x4 на одному PCNT-юніті (той самий режим, що в одинарного)
static pcnt_unit_handle_t quad_init(gpio_num_t pin_a, gpio_num_t pin_b, int glitch_ns) {
  // Open-collector виходи: потрібна підтяжка (внутрішня слабка, краще 2.2–4.7 кОм зовні)
  gpio_config_t io = {
      .pin_bit_mask = (1ULL << pin_a) | (1ULL << pin_b),
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  ESP_ERROR_CHECK(gpio_config(&io));

  pcnt_unit_handle_t unit = NULL;
  pcnt_unit_config_t ucfg = {
      .high_limit = ENC_PCNT_LIMIT,
      .low_limit = -ENC_PCNT_LIMIT,
      .flags.accum_count = true,
  };
  ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &unit));

  pcnt_glitch_filter_config_t filt = {.max_glitch_ns = glitch_ns};
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &filt));

  pcnt_chan_config_t ca = {.edge_gpio_num = pin_a, .level_gpio_num = pin_b};
  pcnt_channel_handle_t cha = NULL;
  ESP_ERROR_CHECK(pcnt_new_channel(unit, &ca, &cha));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_DECREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(cha, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

  pcnt_chan_config_t cb = {.edge_gpio_num = pin_b, .level_gpio_num = pin_a};
  pcnt_channel_handle_t chb = NULL;
  ESP_ERROR_CHECK(pcnt_new_channel(unit, &cb, &chb));
  ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chb, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                               PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  ESP_ERROR_CHECK(pcnt_channel_set_level_action(chb, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

  // Watch point на межах — інакше переповнення губиться (accum_count не працює).
  // Для θ1 це критично: обороти ланки 1 = облік перекруту дроту.
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, ENC_PCNT_LIMIT));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, -ENC_PCNT_LIMIT));

  ESP_ERROR_CHECK(pcnt_unit_enable(unit));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));
  ESP_ERROR_CHECK(pcnt_unit_start(unit));
  return unit;
}

void encoders_init(void) {
  s_unit1 = quad_init(ENC1_PIN_A, ENC1_PIN_B, ENC1_GLITCH_NS);
  s_unit2 = quad_init(ENC2_PIN_A, ENC2_PIN_B, ENC2_GLITCH_NS);
}

static int32_t read_unit(pcnt_unit_handle_t u) {
  int v = 0;
  if (u)
    pcnt_unit_get_count(u, &v);
  return (int32_t)v;
}

int32_t encoder1_get_count(void) { return read_unit(s_unit1); }
int32_t encoder2_get_count(void) { return read_unit(s_unit2); }
