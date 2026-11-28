// АВТОГЕНЕРОВАНО double_pendulum/params.py з common_double/dp_params.json
// НЕ РЕДАГУВАТИ ВРУЧНУ. Перегенерувати: python double_pendulum/params.py
#pragma once

// Модель ланок (див. dp_controller.h), SI
#define DP_J1 0.02746828f
#define DP_J2 0.008200033f
#define DP_C12 0.009886517f
#define DP_G1 0.8520534f
#define DP_G2 0.2953936f
#define DP_GA1 0.09158923f // γ1 = κ·G1/g
#define DP_GA2 0.03175256f // γ2 = κ·G2/g
#define DP_D1 0.001941218f
#define DP_D2 3.333333e-06f
#define DP_C1 0.0003957596f
#define DP_C2 3.48868e-05f
#define DP_TAU_ACT 0.0024f

// Власні частоти внизу: 0.713 Гц і 1.579 Гц
#define DP_MODE1_W 4.479668f
#define DP_MODE2_W 9.918297f

// LQR балансу: a = -K·[x, θ1, θ2, v, ω1, ω2, ∫x]
// Q = diag(40.0, 200.0, 200.0, 6.0, 5.0, 5.0, 20.0), R = 5.0
#define DP_LQR_K {5.813851f, 140.8546f, -172.8339f, 6.796353f, 5.764816f, -21.77396f, 1.935493f}

// Гасіння внизу: a = -DOWN_K_DAMP·(γ1 cosθ1 ω1 + γ2 cosθ2 ω2); ζ мод = 0.10, 0.03
#define DP_DOWN_K_DAMP 25.01385f

// Гасіння малих коливань: a = -(k1·ω1 + k2·ω2) - DOWN_K_X·x - DOWN_K_V·v
// найгірше затухання мод ζ = 0.34
#define DP_DOWN_KW {-3.0f, 1.5f}
