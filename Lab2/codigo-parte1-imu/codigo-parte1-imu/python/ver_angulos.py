#!/usr/bin/env python3
"""
ver_angulos.py — Grafica en tiempo real roll, pitch y yaw de cada estimación:

    est/kf    Kalman completo (acc + gyro + mag)
    est/imu   Kalman sin magnetómetro (acc + gyro)
    est/gyro  sólo giróscopo
    est/acc   sólo acelerómetro (no tiene yaw)
    est/mag   sólo magnetómetro (si está conectado)

    python ver_angulos.py                       mismo PC que el puente
    python ver_angulos.py --host 192.168.1.23   desde otro PC de la red
"""
import argparse
import threading
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from myoki import red

R2D = 57.29577951308232
FUENTES = {  # tópico: (etiqueta, estilo)
    "est/kf":   ("Kalman completo", dict(color="C0", lw=2.0, zorder=5)),
    "est/imu":  ("Kalman acc + gyro", dict(color="C4", lw=1.4, ls="--", zorder=4)),
    "est/gyro": ("Sólo giróscopo", dict(color="C1", lw=1.0)),
    "est/acc":  ("Sólo acelerómetro", dict(color="C2", lw=0.8, alpha=0.7)),
    "est/mag":  ("Sólo magnetómetro", dict(color="C3", lw=1.0)),
}
ANGULOS = [("phi", "Roll φ [°]"), ("theta", "Pitch θ [°]"), ("psi", "Yaw ψ [°]")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost", help="IP del PC donde corre el puente")
    ap.add_argument("--ventana", type=float, default=10.0, help="segundos visibles")
    ap.add_argument("--fs", type=float, default=200.0, help="tasa de mensajes (para el buffer)")
    args = ap.parse_args()

    n = int(args.ventana * args.fs * 1.2)
    datos = {top: {"t": deque(maxlen=n), **{a: deque(maxlen=n) for a, _ in ANGULOS}}
             for top in FUENTES}
    candado = threading.Lock()

    def recibir():
        sub = red.suscriptor(args.host, FUENTES)
        while True:
            top, m = red.recibir(sub)
            if top not in datos:
                continue
            with candado:
                d = datos[top]
                d["t"].append(m["t"])
                for a, _ in ANGULOS:
                    d[a].append(m[a] * R2D if a in m else float("nan"))

    threading.Thread(target=recibir, daemon=True).start()
    print(f"[ver_angulos] conectado a {args.host}")

    fig, ejes = plt.subplots(3, 1, sharex=True, figsize=(10, 7))
    fig.suptitle("Lab 2 MYOKI — estimación de orientación")
    lineas = {}
    for eje, (a, nombre) in zip(ejes, ANGULOS):
        eje.set_ylabel(nombre)
        eje.grid(True, alpha=0.3)
        for top, (etiqueta, estilo) in FUENTES.items():
            (lineas[(top, a)],) = eje.plot([], [], label=etiqueta, **estilo)
    ejes[0].legend(loc="upper left", fontsize=8, ncol=5)
    ejes[-1].set_xlabel("t [s] (reloj de la ESP32)")

    def actualizar(_):
        with candado:
            copia = {top: {k: list(v) for k, v in d.items()} for top, d in datos.items()}
        t_max = max((d["t"][-1] for d in copia.values() if d["t"]), default=None)
        if t_max is None:
            return
        for eje, (a, _) in zip(ejes, ANGULOS):
            vals = []
            for top in FUENTES:
                d = copia[top]
                lineas[(top, a)].set_data(d["t"], d[a])
                vals += [v for v in d[a] if v == v]   # sin NaN
            if vals:
                lo, hi = min(vals), max(vals)
                m = max(1.0, 0.1 * (hi - lo))
                eje.set_ylim(lo - m, hi + m)
        ejes[-1].set_xlim(t_max - args.ventana, t_max)

    _anim = FuncAnimation(fig, actualizar, interval=50, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
