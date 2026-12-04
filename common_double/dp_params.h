// АВТОГЕНЕРОВАНО double_pendulum/params.py з common_double/dp_params.json
// НЕ РЕДАГУВАТИ ВРУЧНУ. Перегенерувати: python double_pendulum/params.py
#pragma once

// Модель ланок (див. dp_controller.h), SI
#define DP_J1 0.02660511f
#define DP_J2 0.007555163f
#define DP_C12 0.009259237f
#define DP_G1 0.8520534f
#define DP_G2 0.2770093f
#define DP_GA1 0.09158923f // γ1 = κ·G1/g
#define DP_GA2 0.02977638f // γ2 = κ·G2/g
#define DP_D1 9.36917e-20f
#define DP_D2 4.224248e-23f
#define DP_C1 0.003503485f
#define DP_C2 2.359522e-21f
#define DP_Q1 0.0f
#define DP_Q2 0.0001325062f
#define DP_TAU_ACT 0.0024f

// Власні частоти внизу: 0.723 Гц і 1.585 Гц
#define DP_MODE1_W 4.544975f
#define DP_MODE2_W 9.956033f

// LQR балансу: a = -K·[x, θ1, θ2, v, ω1, ω2, ∫x]
// Q = diag(40.0, 200.0, 200.0, 6.0, 5.0, 5.0, 20.0), R = 5.0
#define DP_LQR_K {5.794697f, 124.5979f, -156.0001f, 6.742879f, 4.506667f, -19.80218f, 1.93477f}

// Гасіння внизу: a = -DOWN_K_DAMP·(γ1 cosθ1 ω1 + γ2 cosθ2 ω2); ζ мод = 0.11, 0.03
#define DP_DOWN_K_DAMP 25.01385f

// Гасіння малих коливань: a = -(k1·ω1 + k2·ω2) - DOWN_K_X·x - DOWN_K_V·v
// найгірше затухання мод ζ = 0.05
#define DP_DOWN_KW {-1.75f, -0.375f}
