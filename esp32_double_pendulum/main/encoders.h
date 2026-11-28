#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// Два квадратурні енкодери на PCNT (x4, з накопиченням переповнень):
///   енкодер 1 — головний шарнір (LPD3806, 2400 тіків/оберт),
///   енкодер 2 — лікоть (GTS06, 8000 тіків/оберт).
void encoders_init(void);

/// Сирі накопичені лічильники (нулі веде ядро керування).
int32_t encoder1_get_count(void);
int32_t encoder2_get_count(void);

#ifdef __cplusplus
}
#endif
