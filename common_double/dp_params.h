// АВТОГЕНЕРОВАНО double_pendulum/params.py з common_double/dp_params.json
// НЕ РЕДАГУВАТИ ВРУЧНУ. Перегенерувати: python double_pendulum/params.py
#pragma once

// Модель ланок (див. dp_controller.h), SI
#define DP_J1 0.02678621f
#define DP_J2 0.007521363f
#define DP_C12 0.009275148f
#define DP_G1 0.8520534f
#define DP_G2 0.2754533f
#define DP_GA1 0.08917526f // γ1 = κ·G1/g
#define DP_GA2 0.02882873f // γ2 = κ·G2/g
#define DP_D1 0.000585685f
#define DP_D2 4.094834e-16f
#define DP_C1 0.001967299f
#define DP_C2 1.827215e-21f
#define DP_Q1 0.0006666878f
#define DP_Q2 1.382711e-15f
#define DP_TAU_ACT 0.00472244f

// Власні частоти внизу: 0.722 Гц і 1.582 Гц
#define DP_MODE1_W 4.534795f
#define DP_MODE2_W 9.943078f

// LQR балансу: a = -K·[x, θ1, θ2, v, ω1, ω2, ∫x]
// Q = diag(250.0, 200.0, 200.0, 30.0, 5.0, 5.0, 100.0), R = 5.0
#define DP_LQR_K {12.3304f, 137.4914f, -191.0634f, 12.1986f, 2.88813f, -24.78401f, 4.319714f}

// Гасіння внизу: a = -DOWN_K_DAMP·(γ1 cosθ1 ω1 + γ2 cosθ2 ω2); ζ мод = 0.11, 0.03
#define DP_DOWN_K_DAMP 25.98526f

// Гасіння малих коливань: a = -(k1·ω1 + k2·ω2) - DOWN_K_X·x - DOWN_K_V·v
// найгірше затухання мод ζ = 0.05
#define DP_DOWN_KW {-1.75f, -0.375f}
