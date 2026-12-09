#!/usr/bin/env python3
"""
ver_PK.py — Muestra en vivo la evolución de la covarianza P (diagonal) y de la
ganancia de Kalman K (tópico diag/kf).

Sirve para la actividad: "Muestre la evolución de la covarianza P y de la
ganancia K. ¿Convergen? ¿Cómo cambian al modificar Q y R?"

Qué esperar:
  * P_φφ, P_θθ y sus sesgos bajan y se estabilizan (los observa el acelerómetro).
  * Con magnetómetro, P_ψψ y P_b_ψ también convergen. K[ψ, ψ_mag] sólo es
    distinta de 0 en los pasos con dato del magnetómetro (1 de cada 20); se
    grafica su último valor.
  * Sin magnetómetro, P_ψψ crece sin límite (ψ no es observable) y la columna
    de ψ_mag de K es 0.

    python ver_PK.py
"""
import argparse
import threading
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from myoki import red

NOMBRES_X = ["φ", "θ", "ψ", "b_φ", "b_θ", "b_ψ"]
# K es 6×3 enviada por filas: índice = 3*fila + columna
K_MOSTRAR = [(0, 0, "K[φ, φ_acc]"), (1, 1, "K[θ, θ_acc]"),
             (3, 0, "K[b_φ, φ_acc]"), (4, 1, "K[b_θ, θ_acc]"),
             (2, 2, "K[ψ, ψ_mag]"), (5, 2, "K[b_ψ, ψ_mag]")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--ventana", type=float, default=60.0, help="segundos visibles")
    args = ap.parse_args()

    n = int(args.ventana * 200 * 1.2)
    t = deque(maxlen=n)
    P = [deque(maxlen=n) for _ in range(6)]
    K = [deque(maxlen=n) for _ in K_MOSTRAR]
    candado = threading.Lock()

    def recibir():
        sub = red.suscriptor(args.host, ("diag/kf",))
        while True:
            _, m = red.recibir(sub)
            with candado:
                t.append(m["t"])
                for i in range(6):
                    P[i].append(max(m["P_diag"][i], 1e-30))
                for j, (f, c, _) in enumerate(K_MOSTRAR):
                    v = m["K"][3 * f + c]
                    # columna de ψ_mag: en los pasos sin dato del magnetómetro K
                    # vale 0; se repite el último valor para que la curva se lea
                    if c == 2 and v == 0.0 and K[j]:
                        v = K[j][-1]
                    K[j].append(v)

    threading.Thread(target=recibir, daemon=True).start()

    fig, (aP, aK) = plt.subplots(2, 1, sharex=True, figsize=(10, 7))
    fig.suptitle("Evolución de P (diagonal) y de K")
    lP = [aP.semilogy([], [], label=f"P[{s},{s}]")[0] for s in NOMBRES_X]
    lK = [aK.plot([], [], label=e)[0] for *_, e in K_MOSTRAR]
    aP.set_ylabel("varianza [rad² ó (rad/s)²]")
    aK.set_ylabel("ganancia")
    aK.set_xlabel("t [s]")
    for a in (aP, aK):
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8, ncol=3, loc="upper right")

    def actualizar(_):
        with candado:
            tt = list(t)
            PP = [list(p) for p in P]
            KK = [list(k) for k in K]
        if not tt:
            return
        for l, p in zip(lP, PP):
            l.set_data(tt, p)
        for l, k in zip(lK, KK):
            l.set_data(tt, k)
        aK.set_xlim(max(tt[0], tt[-1] - args.ventana), tt[-1] + 1e-3)
        aP.relim(); aP.autoscale_view(scalex=False)
        aK.relim(); aK.autoscale_view(scalex=False)

    _anim = FuncAnimation(fig, actualizar, interval=200, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
