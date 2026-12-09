// =============================================================================
//  kalman_myoki.h  —  Filtro de Kalman del Lab 2 MYOKI (IMU + magnetómetro)
// -----------------------------------------------------------------------------
//  Notación EXACTA del enunciado (lab2-myoki.pdf):
//
//    Estado (17):       x = [ φ  θ  ψ  b_φ  b_θ  b_ψ ]^T  ∈ R^6
//    Entrada:           u_k = ω_b = [p q r]^T   (giróscopo, marco del cuerpo)
//    Modelo (1),(15),(16):
//        η_{k+1} = η_k + (ω_k − b_k) Δt + w_η,k
//        b_{k+1} = b_k + w_b,k
//      ⇒ x_{k+1} = F x_k + G u_k + w_p,k ,   w_p = [w_η ; w_b] ~ N(0, Q)
//
//        F = [ I  −Δt·I ]        G = [ Δt·I ]
//            [ 0    I   ]            [  0   ]
//
//    Observación (2),(21),(22),(26):
//      * Sólo acelerómetro (m = 2):  z_k = [φ_acc θ_acc]^T
//      * Con magnetómetro  (m = 3):  z_k = [φ_acc θ_acc ψ_mag]^T
//        H = primeras m filas de [ 1 0 0 0 0 0 ]
//                                [ 0 1 0 0 0 0 ]
//                                [ 0 0 1 0 0 0 ]
//      El magnetómetro se actualiza más lento que la IMU: en cada paso se usa
//      la H (y la R) que corresponde a las mediciones disponibles.
//
//    Predicción:  x̂⁻_k = F x̂_{k−1} + G u_{k−1}
//                 P⁻_k = F P_{k−1} F^T + Q
//    Corrección:  K_k  = P⁻_k H^T (H P⁻_k H^T + R)^{−1}
//                 x̂_k  = x̂⁻_k + K_k (z_k − H x̂⁻_k)
//                 P_k  = (I − K_k H) P⁻_k
//
//  Se escribe "a mano" con matrices completas para que cada línea se pueda
//  comparar con la ecuación del enunciado. No depende de Arduino.
// =============================================================================
#pragma once
#include <math.h>
#include <string.h>

#define NX 6       // número de estados
#define NU 3       // número de entradas (ω_b)
#define NZ_MAX 3   // mediciones como máximo (φ_acc, θ_acc, ψ_mag)

struct KalmanMyoki {
  float x[NX];            // x̂  (estimación del estado)
  float P[NX][NX];        // P  (covarianza del error de estimación)
  float F[NX][NX];        // F  (transición de estado)
  float G[NX][NU];        // G  (matriz de entrada)
  float H[NZ_MAX][NX];    // H completa (3×6); se usan sus primeras m filas
  float Q[NX][NX];        // Q  (covarianza del ruido de proceso w_p)
  float R[NZ_MAX][NZ_MAX];// R completa (3×3); se usa su bloque m×m
  float K[NX][NZ_MAX];    // K del último paso (columna 3 = 0 si m = 2)
  float innov[NZ_MAX];    // z_k − H x̂⁻_k del último paso
};

// ---------- utilidades de álgebra lineal (matrices pequeñas, row-major) ------
// C(n×p) = A(n×m) · B(m×p)
static inline void mat_mul(const float* A, const float* B, float* C, int n, int m, int p) {
  for (int i = 0; i < n; i++)
    for (int j = 0; j < p; j++) {
      float s = 0.0f;
      for (int k = 0; k < m; k++) s += A[i * m + k] * B[k * p + j];
      C[i * p + j] = s;
    }
}
// Lleva un ángulo a (−π, π]
static inline float envolver_pi(float a) {
  while (a > (float)M_PI)   a -= 2.0f * (float)M_PI;
  while (a <= -(float)M_PI) a += 2.0f * (float)M_PI;
  return a;
}
// Inversa de una matriz m×m (m ≤ 3) por Gauss-Jordan. Devuelve false si es singular.
static inline bool inv_pequena(const float A[NZ_MAX][NZ_MAX], float Ai[NZ_MAX][NZ_MAX], int m) {
  float M[NZ_MAX][2 * NZ_MAX];
  for (int i = 0; i < m; i++)
    for (int j = 0; j < m; j++) { M[i][j] = A[i][j]; M[i][j + m] = (i == j) ? 1.0f : 0.0f; }
  for (int c = 0; c < m; c++) {
    int piv = c;
    for (int i = c + 1; i < m; i++) if (fabsf(M[i][c]) > fabsf(M[piv][c])) piv = i;
    if (fabsf(M[piv][c]) < 1e-30f) return false;
    if (piv != c)
      for (int j = 0; j < 2 * m; j++) { float t = M[c][j]; M[c][j] = M[piv][j]; M[piv][j] = t; }
    float d = M[c][c];
    for (int j = 0; j < 2 * m; j++) M[c][j] /= d;
    for (int i = 0; i < m; i++) {
      if (i == c) continue;
      float f = M[i][c];
      for (int j = 0; j < 2 * m; j++) M[i][j] -= f * M[c][j];
    }
  }
  for (int i = 0; i < m; i++)
    for (int j = 0; j < m; j++) Ai[i][j] = M[i][j + m];
  return true;
}

// ---------- inicialización ---------------------------------------------------
// dt      : periodo de muestreo Δt [s]
// q_eta   : varianza de w_η por paso [rad²] para φ y θ  (diagonal de Q)
// q_psi   : varianza de w_η por paso [rad²] para ψ      (diagonal de Q)
// q_b     : varianza de w_b por paso [(rad/s)²]    (diagonal de Q, sesgos)
// r_phi, r_theta, r_psi : varianzas de φ_acc, θ_acc, ψ_mag [rad²] (diagonal de R)
static inline void kf_init(KalmanMyoki& kf, float dt,
                           float q_eta, float q_psi, float q_b,
                           float r_phi, float r_theta, float r_psi) {
  memset(&kf, 0, sizeof(kf));
  // F = [[I, −Δt I], [0, I]]
  for (int i = 0; i < NX; i++) kf.F[i][i] = 1.0f;
  for (int i = 0; i < 3; i++)  kf.F[i][i + 3] = -dt;
  // G = [[Δt I], [0]]
  for (int i = 0; i < 3; i++)  kf.G[i][i] = dt;
  // H = [[1 0 0 0 0 0], [0 1 0 0 0 0], [0 0 1 0 0 0]]
  for (int i = 0; i < NZ_MAX; i++) kf.H[i][i] = 1.0f;
  // Q = diag(q_η, q_η, q_ψ, q_b, q_b, q_b)
  for (int i = 0; i < 3; i++) { kf.Q[i][i] = q_eta; kf.Q[i + 3][i + 3] = q_b; }
  kf.Q[2][2] = q_psi;
  // R = diag(r_φ, r_θ, r_ψ)
  kf.R[0][0] = r_phi;
  kf.R[1][1] = r_theta;
  kf.R[2][2] = r_psi;
}

// Condición inicial: x̂_0 y P_0 (diagonal)
static inline void kf_set_x0(KalmanMyoki& kf, const float x0[NX], const float p0_diag[NX]) {
  memcpy(kf.x, x0, sizeof(kf.x));
  memset(kf.P, 0, sizeof(kf.P));
  for (int i = 0; i < NX; i++) kf.P[i][i] = p0_diag[i];
}

// ---------- PREDICCIÓN -------------------------------------------------------
//   x̂⁻ = F x̂ + G u
//   P⁻ = F P F^T + Q
static inline void kf_predecir(KalmanMyoki& kf, const float u[NU]) {
  float Fx[NX], Gu[NX];
  mat_mul(&kf.F[0][0], kf.x, Fx, NX, NX, 1);
  mat_mul(&kf.G[0][0], u, Gu, NX, NU, 1);
  for (int i = 0; i < NX; i++) kf.x[i] = Fx[i] + Gu[i];

  float FP[NX][NX], FPFt[NX][NX];
  mat_mul(&kf.F[0][0], &kf.P[0][0], &FP[0][0], NX, NX, NX);
  for (int i = 0; i < NX; i++)                       // (F P) F^T
    for (int j = 0; j < NX; j++) {
      float s = 0.0f;
      for (int k = 0; k < NX; k++) s += FP[i][k] * kf.F[j][k];
      FPFt[i][j] = s;
    }
  for (int i = 0; i < NX; i++)
    for (int j = 0; j < NX; j++) kf.P[i][j] = FPFt[i][j] + kf.Q[i][j];
  kf.x[0] = envolver_pi(kf.x[0]);
  kf.x[2] = envolver_pi(kf.x[2]);
}

// ---------- PREDICCIÓN con la cinemática completa T(φ, θ) (EKF) -------------
// La aproximación T ≈ I del enunciado sólo vale cerca de φ = θ = 0. Con la
// placa inclinada, ω_b no es η̇: la relación exacta es η̇ = T(φ, θ) (ω − b),
//     φ̇ = p + tanθ (q sφ + r cφ)
//     θ̇ = q cφ − r sφ
//     ψ̇ = (q sφ + r cφ) / cθ
// Con T ≈ I, al girar inclinado el modelo y las mediciones discrepan siempre
// en el mismo sentido y esa discrepancia la absorben los sesgos b (que
// reaccionan lento): el filtro "deriva". Aquí se propaga el estado con T
// completa y P con el jacobiano
//     F_k = I + Δt [ ∂(T v)/∂η   −T ]      v = ω − b̂
//                  [     0        0 ]
// (filtro de Kalman extendido; la corrección no cambia porque H es lineal).
// Singular en θ = ±90° (bloqueo de cardán): cos θ se limita a ≥ 0,05.
static inline void kf_predecir_T(KalmanMyoki& kf, const float u[NU], float dt) {
  float sp = sinf(kf.x[0]), cp = cosf(kf.x[0]);
  float st = sinf(kf.x[1]), ct = cosf(kf.x[1]);
  if (fabsf(ct) < 0.05f) ct = (ct < 0 ? -0.05f : 0.05f);
  float tt = st / ct;
  float p = u[0] - kf.x[3], q = u[1] - kf.x[4], r = u[2] - kf.x[5];
  float a = q * sp + r * cp;          // q sφ + r cφ
  float b = q * cp - r * sp;          // q cφ − r sφ

  // T(φ, θ)
  float T[3][3] = { { 1, sp * tt, cp * tt },
                    { 0, cp,      -sp     },
                    { 0, sp / ct, cp / ct } };
  // ∂(T v)/∂[φ θ]  (ψ no aparece en T)
  float J[3][2] = { { tt * b,  a / (ct * ct)      },
                    { -a,      0                  },
                    { b / ct,  a * st / (ct * ct) } };

  // F_k (se guarda en kf.F para que P use la del paso actual)
  memset(kf.F, 0, sizeof(kf.F));
  for (int i = 0; i < NX; i++) kf.F[i][i] = 1.0f;
  for (int i = 0; i < 3; i++) {
    kf.F[i][0] += dt * J[i][0];
    kf.F[i][1] += dt * J[i][1];
    for (int j = 0; j < 3; j++) kf.F[i][3 + j] = -dt * T[i][j];
  }

  // x̂⁻ = x̂ + Δt T(η̂) (ω − b̂)   (los sesgos no cambian)
  float eta_dot[3] = { p + tt * a, b, a / ct };
  for (int i = 0; i < 3; i++) kf.x[i] += dt * eta_dot[i];

  // P⁻ = F P F^T + Q
  float FP[NX][NX];
  mat_mul(&kf.F[0][0], &kf.P[0][0], &FP[0][0], NX, NX, NX);
  for (int i = 0; i < NX; i++)
    for (int j = 0; j < NX; j++) {
      float s = 0.0f;
      for (int k = 0; k < NX; k++) s += FP[i][k] * kf.F[j][k];
      kf.P[i][j] = s + kf.Q[i][j];
    }
  kf.x[0] = envolver_pi(kf.x[0]);
  kf.x[2] = envolver_pi(kf.x[2]);
}

// ---------- CORRECCIÓN -------------------------------------------------------
//   z: m mediciones (m = 2 sólo acelerómetro, m = 3 con ψ_mag)
//   K  = P⁻ H^T (H P⁻ H^T + R)^{-1}
//   x̂  = x̂⁻ + K (z − H x̂⁻)
//   P  = (I − K H) P⁻
static inline void kf_corregir(KalmanMyoki& kf, const float* z, int m) {
  // P⁻ H^T (6×m) y S = H P⁻ H^T + R (m×m)
  float PHt[NX][NZ_MAX], S[NZ_MAX][NZ_MAX], Sinv[NZ_MAX][NZ_MAX];
  for (int i = 0; i < NX; i++)
    for (int j = 0; j < m; j++) {
      float s = 0.0f;
      for (int k = 0; k < NX; k++) s += kf.P[i][k] * kf.H[j][k];
      PHt[i][j] = s;
    }
  for (int i = 0; i < m; i++)
    for (int j = 0; j < m; j++) {
      float s = 0.0f;
      for (int k = 0; k < NX; k++) s += kf.H[i][k] * PHt[k][j];
      S[i][j] = s + kf.R[i][j];
    }
  if (!inv_pequena(S, Sinv, m)) return;   // no debería pasar nunca (R > 0)

  // K = P⁻ H^T S^{-1}  (6×m); las columnas que no se usan quedan en 0
  memset(kf.K, 0, sizeof(kf.K));
  for (int i = 0; i < NX; i++)
    for (int j = 0; j < m; j++) {
      float s = 0.0f;
      for (int k = 0; k < m; k++) s += PHt[i][k] * Sinv[k][j];
      kf.K[i][j] = s;
    }

  // Innovación z − H x̂⁻ (los ángulos que dan la vuelta se envuelven)
  memset(kf.innov, 0, sizeof(kf.innov));
  for (int j = 0; j < m; j++) {
    float Hx = 0.0f;
    for (int k = 0; k < NX; k++) Hx += kf.H[j][k] * kf.x[k];
    kf.innov[j] = z[j] - Hx;
  }
  kf.innov[0] = envolver_pi(kf.innov[0]);         // φ en (−π, π]
  if (m > 2) kf.innov[2] = envolver_pi(kf.innov[2]); // ψ en (−π, π]

  for (int i = 0; i < NX; i++)
    for (int j = 0; j < m; j++) kf.x[i] += kf.K[i][j] * kf.innov[j];
  kf.x[0] = envolver_pi(kf.x[0]);
  kf.x[2] = envolver_pi(kf.x[2]);

  // P = (I − K H) P⁻
  float IKH[NX][NX], Pn[NX][NX];
  for (int i = 0; i < NX; i++)
    for (int j = 0; j < NX; j++) {
      float s = 0.0f;
      for (int k = 0; k < m; k++) s += kf.K[i][k] * kf.H[k][j];
      IKH[i][j] = (i == j ? 1.0f : 0.0f) - s;
    }
  mat_mul(&IKH[0][0], &kf.P[0][0], &Pn[0][0], NX, NX, NX);
  // Detalle numérico (no cambia la teoría): en float de 32 bits la forma
  // (I − K H) P⁻ pierde simetría poco a poco; se re-simetriza.
  for (int i = 0; i < NX; i++)
    for (int j = 0; j < NX; j++) kf.P[i][j] = 0.5f * (Pn[i][j] + Pn[j][i]);
}

// ---------- Observación desde el acelerómetro: ecuaciones (19) y (20) --------
// Recibe g_b = [g_x g_y g_z] (gravedad vista en el marco del cuerpo, NED).
static inline void angulos_acelerometro(const float g_b[3], float z[2]) {
  z[0] = atan2f(g_b[1], g_b[2]);                                       // φ_acc (19)
  z[1] = atan2f(-g_b[0], sqrtf(g_b[1] * g_b[1] + g_b[2] * g_b[2]));    // θ_acc (20)
}

// ---------- Observación desde el magnetómetro: ecuaciones (23)–(25) ----------
// m_b: campo magnético calibrado en el marco del cuerpo (NED). φ, θ: inclinación
// ya estimada. delta: declinación magnética local [rad].
static inline float yaw_magnetometro(const float m_b[3], float phi, float theta, float delta) {
  float sp = sinf(phi), cp = cosf(phi), st = sinf(theta), ct = cosf(theta);
  float Xh = m_b[0] * ct + m_b[1] * sp * st + m_b[2] * cp * st;   // (23)
  float Yh = m_b[1] * cp - m_b[2] * sp;                            // (24)
  return envolver_pi(atan2f(-Yh, Xh) + delta);                     // (25)
}
