#!/usr/bin/env python3
"""
simulador.py — Para probar el puente y los graficadores SIN hardware.

Genera tramas idénticas a las de la ESP32 (mismo formato binario, mismo filtro
de Kalman con F, G, H, Q, R del firmware, magnetómetro a 50 Hz incluido) a
partir de un movimiento simulado, y las publica en ZeroMQ igual que el puente.
Q, R, Δt, la decimación y la tasa del magnetómetro se leen del firmware.
No reemplaza a los sensores: sólo sirve para verificar que la cadena de
software funciona antes de conectar la placa.

También acepta los comandos de sintonizar.py (Q y R en vivo), igual que
la ESP32 a través del puente.

    python simulador.py                 movimiento suave (φ ±20°, θ ±10°, ψ ±60°)
    python simulador.py calibracion     gira en todas las direcciones, para
                                        probar calibrar_mag.py
"""
import argparse
import json
import struct
import time

import numpy as np
import zmq

from myoki import firmware, red
from myoki.protocolo import (FORMATO, PUERTO_ZMQ, Desempaquetador, SYNC, LEN_PAYLOAD,
                             fletcher16, a_mensajes)

_fw = firmware.leer()
DT, DECIM, MAG_DIV = 1.0 / _fw["FS_HZ"], int(_fw["DECIMACION"]), int(_fw["MAG_DIV"])
Q_ETA, Q_B = _fw["Q_ETA"], _fw["Q_B"]
Q_PSI = _fw.get("Q_PSI", Q_ETA)
R_PHI, R_THETA, R_PSI = _fw["R_PHI"], _fw["R_THETA"], _fw["R_PSI"]

# Campo terrestre simulado en NED: 30 µT con inclinación de 30° (hacia abajo)
B_N = 30.0 * np.array([np.cos(np.radians(30)), 0.0, np.sin(np.radians(30))])
HIERRO_DURO = np.array([12.0, -8.0, 5.0])        # offset "real" del sensor [µT]
ESCALA_REAL = np.array([1.0, 1.1, 0.9])          # hierro suave "real"

I3, Z3 = np.eye(3), np.zeros((3, 3))
F = np.block([[I3, -DT * I3], [Z3, I3]])
G = np.vstack([DT * I3, Z3])
H3 = np.hstack([I3, np.zeros((3, 3))])


def R_rpy(phi, th, psi):
    """R = R_z(ψ) R_y(θ) R_x(φ), ec. (6)."""
    cf, sf, ct, st, cp, sp = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th), np.cos(psi), np.sin(psi)
    Rz = np.array([[cp, -sp, 0], [sp, cp, 0], [0, 0, 1]])
    Ry = np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]])
    Rx = np.array([[1, 0, 0], [0, cf, -sf], [0, sf, cf]])
    return Rz @ Ry @ Rx


def envolver(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def yaw_mag(m, phi, th):
    """Ecuaciones (23)–(25) con δ = 0."""
    Xh = m[0] * np.cos(th) + m[1] * np.sin(phi) * np.sin(th) + m[2] * np.cos(phi) * np.sin(th)
    Yh = m[1] * np.cos(phi) - m[2] * np.sin(phi)
    return np.arctan2(-Yh, Xh)


def movimiento(t, calibracion):
    """Ángulos η(t) y sus derivadas."""
    if calibracion:
        A = np.radians([170.0, 80.0, 180.0]); f = np.array([0.031, 0.023, 0.017])
    else:
        A = np.radians([20.0, 10.0, 60.0]); f = np.array([0.2, 0.13, 0.05])
    w = 2 * np.pi * f
    return A * np.sin(w * t), A * w * np.cos(w * t)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("modo", nargs="?", choices=["normal", "calibracion"], default="normal")
    args = ap.parse_args()
    args.calibracion = args.modo == "calibracion"

    rng = np.random.default_rng(0)
    pub, cmd = red.publicador()
    print(f"[simulador] publicando en tcp://*:{PUERTO_ZMQ}  (Ctrl+C para salir)")
    print(f"[simulador] Q = ({Q_ETA:.2e}, {Q_B:.2e})  R = ({R_PHI:.2e}, {R_THETA:.2e}, "
          f"{R_PSI:.2e})  (del firmware)")
    Qs = np.diag([Q_ETA, Q_ETA, Q_PSI] + [Q_B] * 3)
    Rs = np.diag([R_PHI, R_THETA, R_PSI])

    def publicar_cfg(t):
        cfg = dict(q_eta=Qs[0, 0], q_psi=Qs[2, 2], q_b=Qs[3, 3], r_phi=Rs[0, 0], r_theta=Rs[1, 1],
                   r_psi=Rs[2, 2], t=t)
        pub.send_multipart([b"cfg/kf", json.dumps(cfg).encode()])

    sesgo = np.radians([0.5, -0.8, 0.3])            # sesgo "real" del giróscopo
    x = np.zeros(6); P = np.diag([1.2e-3, 1.2e-3, R_PSI, 3e-6, 3e-6, 3e-6])
    x2 = np.zeros(6); P2 = np.diag([1.2e-3, 1.2e-3, 1e-8, 3e-6, 3e-6, 3e-6])  # sin magnetómetro
    eta_g = np.zeros(3)
    m_b, psi_m, mag_nuevo_trama = np.zeros(3), 0.0, False
    K = np.zeros((6, 3))
    des = Desempaquetador()
    k, t_real0 = 0, time.time()
    while True:
        t = k * DT
        eta, deta = movimiento(t, args.calibracion)
        u = deta + sesgo + rng.normal(0, 0.002, 3)      # ω_b medido (≈ η̇ con T≈I)
        Rbn = R_rpy(*eta)
        f_b = -Rbn.T @ np.array([0, 0, 1.0]) + rng.normal(0, 0.005, 3)

        # --- comandos de sintonización (mismo formato que en el firmware) ---
        if k % DECIM == 0:
            while True:
                try:
                    partes = cmd.recv_string(zmq.NOBLOCK).split()
                except zmq.Again:
                    break
                try:
                    v = [float(p) for p in partes[1:]]
                    if partes[0] == "Q" and len(v) >= 2 and min(v[:2]) > 0:
                        q_psi = v[2] if len(v) >= 3 and v[2] > 0 else Qs[2, 2]
                        Qs = np.diag([v[0], v[0], q_psi] + [v[1]] * 3)
                    elif partes[0] == "R" and len(v) >= 2 and min(v) > 0:
                        Rs[0, 0], Rs[1, 1] = v[0], v[1]
                        if len(v) >= 3:
                            Rs[2, 2] = v[2]
                except (IndexError, ValueError):
                    pass
                publicar_cfg(t)

        # --- Kalman (mismas ecuaciones que el firmware) ---
        x = F @ x + G @ u
        x[0], x[2] = envolver(x[0]), envolver(x[2])
        P = F @ P @ F.T + Qs
        g_m = -f_b
        z = [np.arctan2(g_m[1], g_m[2]), np.arctan2(-g_m[0], np.hypot(g_m[1], g_m[2]))]
        m = 2
        if k % MAG_DIV == 0:                       # dato nuevo del magnetómetro
            m_b = (Rbn.T @ B_N) / ESCALA_REAL + HIERRO_DURO + rng.normal(0, 0.3, 3)
            m_cal = (m_b - HIERRO_DURO) * ESCALA_REAL      # "ya calibrado"
            psi_m = yaw_mag(m_cal, x[0], x[1])
            z.append(psi_m); m = 3
            mag_nuevo_trama = True
        z = np.array(z)
        H, Rk = H3[:m], Rs[:m, :m]
        S = H @ P @ H.T + Rk
        Km = P @ H.T @ np.linalg.inv(S)
        innov = z - H @ x
        innov[0] = envolver(innov[0])
        if m == 3:
            innov[2] = envolver(innov[2])
        x = x + Km @ innov
        x[0], x[2] = envolver(x[0]), envolver(x[2])
        P = (np.eye(6) - Km @ H) @ P
        K = np.zeros((6, 3)); K[:, :m] = Km
        # --- Kalman sin magnetómetro (sólo acc + gyro) ---
        x2 = F @ x2 + G @ u
        x2[0], x2[2] = envolver(x2[0]), envolver(x2[2])
        P2 = F @ P2 @ F.T + Qs
        H2 = H3[:2]
        K2 = P2 @ H2.T @ np.linalg.inv(H2 @ P2 @ H2.T + Rs[:2, :2])
        innov2 = z[:2] - H2 @ x2
        innov2[0] = envolver(innov2[0])
        x2 = x2 + K2 @ innov2
        x2[0], x2[2] = envolver(x2[0]), envolver(x2[2])
        P2 = (np.eye(6) - K2 @ H2) @ P2

        eta_g += DT * u
        eta_g[0], eta_g[2] = envolver(eta_g[0]), envolver(eta_g[2])

        if k % DECIM == 0:
            estado = 1 | (2 if mag_nuevo_trama else 0)
            mag_nuevo_trama = False
            payload = struct.pack(FORMATO, k, int(t * 1e6) & 0xFFFFFFFF, 60, 0, 0,
                                  *f_b, *u, *x, *eta_g, *z[:2], *np.diag(P), *K.flatten(),
                                  *m_b, psi_m, estado, *x2[:3])
            trama = SYNC + bytes([LEN_PAYLOAD]) + payload + struct.pack("<H", fletcher16(payload))
            for d in des.alimentar(trama):        # mismo camino que el puente
                for top, msg in a_mensajes(d, d["t_us"] * 1e-6).items():
                    pub.send_multipart([top.encode(), json.dumps(msg).encode()])
            # ir a tiempo real
            atraso = t - (time.time() - t_real0)
            if atraso > 0:
                time.sleep(atraso)
        k += 1


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
