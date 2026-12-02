// Konfigurasi pra-pemrosesan BP-CAE untuk sampling 100 Hz
// Disesuaikan untuk baseline model Blood Pressure (Ali et al., ICM 2023 / MIMIC II 100 Hz)
#pragma once

#define BP_FS                100
#define BP_WINDOW_SECONDS    30
#define BP_SKIP_SECONDS      2
#define BP_N_SEG             8
#define BP_N_AVG             5
#define BP_THR_FRAC          0.6f
#define BP_REFRACTORY_S      0.33f

// Butterworth orde 2 (scipy.signal.butter @ Fs = 100 Hz), dipakai dua arah (filtfilt)
// LPF 6 Hz @ 100 Hz: Wn = 6 / 50 = 0.12
static const float BP_LP_B[3] = {
  0.0278597661f, 0.0557195322f, 0.0278597661f
};

static const float BP_LP_A[3] = {
  1.0f, -1.4754804436f, 0.5869195081f
};

static const float BP_LP_ZI[2] = {
  0.9721402339f, -0.5590597419f
};

// HPF 0.5 Hz @ 100 Hz: Wn = 0.5 / 50 = 0.01
static const float BP_HP_B[3] = {
  0.9780304792f, -1.9560609584f, 0.9780304792f
};

static const float BP_HP_A[3] = {
  1.0f, -1.9555782403f, 0.9565436765f
};

static const float BP_HP_ZI[2] = {
  -0.9780304792f, 0.9780304792f
};

// Z-score fitur [HR, SV, PW, PVI] dari data latih
static const float BP_FEAT_MEAN[4] = {
  94.4009231f, 0.276072222f, 0.230901747f, 0.452378203f
};

static const float BP_FEAT_SCALE[4] = {
  13.757636f, 0.0551820433f, 0.0676503666f, 0.102580158f
};
