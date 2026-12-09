#!/usr/bin/env python3
"""
analizar_allan.py — Desviación de Allan de φ_acc, θ_acc y del giróscopo, e
histograma de φ_acc y θ_acc, a partir de una grabación con la IMU QUIETA (la
misma que usa analizar_R.py).

Si el ruido es blanco, σ(τ) cae con pendiente −1/2 en escala log-log. El
histograma se compara con una normal de la misma varianza.

    python analizar_allan.py                  grabación de la memoria (118 s)
                                              → figuras en lab_docs/images
    python analizar_allan.py 20261208_180733  otra grabación
                                              → figuras en esa carpeta

Las grabaciones hechas con el montaje anterior de la BMI160 (lista
MONTAJE_VIEJO en myoki/datos.py) se pasan solas al montaje actual.
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from myoki.datos import (GRABACION_MEMORIA, IMAGENES, MONTAJE_VIEJO, carpeta, leer_csv,
                         relativa)


def allan(y, dt, n_tau=60):
    """Desviación de Allan solapada. Devuelve (τ, σ(τ))."""
    N = len(y)
    m = np.unique(np.logspace(0, np.log10(N // 9), n_tau).astype(int))
    cs = np.concatenate([[0.0], np.cumsum(y)])
    sig = []
    for mi in m:
        prom = (cs[mi:] - cs[:-mi]) / mi          # promedios de mi muestras
        d = prom[mi:] - prom[:-mi]
        sig.append(np.sqrt(0.5 * np.mean(d ** 2)))
    return m * dt, np.array(sig)


def guardar(fig, nombre, salida):
    os.makedirs(salida, exist_ok=True)
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(salida, f"{nombre}.{ext}"), dpi=300)
    print(f"guardada {os.path.join(salida, nombre)}.(pdf|png)")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("carpeta", nargs="?", default=GRABACION_MEMORIA,
                    help="grabación (por defecto la de la memoria)")
    ap.add_argument("--descartar", type=float, default=2.0)
    ap.add_argument("--salida", help=argparse.SUPPRESS)
    args = ap.parse_args()

    dir_ = carpeta(args.carpeta)
    if args.salida is None:
        args.salida = IMAGENES if os.path.basename(dir_) == GRABACION_MEMORIA else dir_
    d = leer_csv(os.path.join(dir_, "imu_raw.csv"))
    sel = d["t"] >= d["t"][0] + args.descartar
    t = d["t"][sel]
    f = np.vstack([d["ax"], d["ay"], d["az"]])[:, sel]
    w = np.vstack([d["wx"], d["wy"], d["wz"]])[:, sel]
    if os.path.basename(dir_) in MONTAJE_VIEJO:
        # viejo {b}: (x_s, −y_s, −z_s)  →  actual {b}: (y_s, x_s, −z_s)
        print(f"{relativa(dir_)} se grabó con el montaje anterior: se pasa al actual")
        f = np.vstack([-f[1], f[0], f[2]])
        w = np.vstack([-w[1], w[0], w[2]])
    dt = np.median(np.diff(t))

    g = -f                                         # en reposo g_b = −f_b
    phi = np.arctan2(g[1], g[2])                   # ec. (19)
    theta = np.arctan2(-g[0], np.hypot(g[1], g[2]))  # ec. (20)

    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3,
                         "legend.frameon": False, "savefig.bbox": "tight"})

    # --- Allan ---------------------------------------------------------------
    fig, ejes = plt.subplots(1, 2, figsize=(10, 4))
    print(f"{len(t)} muestras, {t[-1] - t[0]:.1f} s, {1 / dt:.0f} Hz")
    for y, nombre, c in ((phi, r"$\phi_{acc}$", "C0"), (theta, r"$\theta_{acc}$", "C1")):
        tau, s = allan(np.degrees(y), dt)
        ejes[0].loglog(tau, s, "o-", ms=2.5, color=c, label=nombre)
        ejes[0].loglog(tau, s[0] * np.sqrt(tau[0] / tau), "--", color=c, lw=0.8)
    for j, (nombre, c) in enumerate(((r"$p$", "C0"), (r"$q$", "C1"), (r"$r$", "C2"))):
        tau, s = allan(np.degrees(w[j]), dt)
        ejes[1].loglog(tau, s, "o-", ms=2.5, color=c, label=nombre)
        ejes[1].loglog(tau, s[0] * np.sqrt(tau[0] / tau), "--", color=c, lw=0.8)
        print(f"giróscopo eje {'xyz'[j]}: σ(1 s) = {np.interp(1.0, tau, s):.4f} °/s")
    ejes[0].set_title("Acelerómetro")
    ejes[0].set_ylabel(r"$\sigma(\tau)$ [°]")
    ejes[1].set_title("Giróscopo")
    ejes[1].set_ylabel(r"$\sigma(\tau)$ [°/s]")
    for e in ejes:
        e.set_xlabel(r"$\tau$ [s]")
        e.plot([], [], "k--", lw=0.8, label="pendiente $-1/2$")
        e.legend(fontsize=9)
    fig.tight_layout()
    guardar(fig, "fig_allan", args.salida)

    # --- Histograma vs. normal de la misma varianza --------------------------
    fig, ejes = plt.subplots(1, 2, figsize=(10, 3.6), sharey=True)
    for e, y, nombre, c in ((ejes[0], phi, r"\phi_{acc}", "C0"),
                            (ejes[1], theta, r"\theta_{acc}", "C1")):
        x = np.degrees(y - y.mean())
        s = x.std(ddof=1)
        golpes = np.abs(x) > 5 * s                   # golpes aislados (no son ruido)
        xs = x[~golpes]
        dentro = [np.mean(np.abs(x) <= k * s) for k in (1, 2, 3)]
        texto = "φ_acc" if "phi" in nombre else "θ_acc"
        print(f"{texto}: {golpes.sum()} muestras > 5σ; dentro de 1/2/3 σ: "
              f"{dentro[0]:.3f} {dentro[1]:.3f} {dentro[2]:.4f} (normal: 0.683 0.954 0.9973)")
        e.hist(xs, bins=70, density=True, histtype="stepfilled", color=c, alpha=0.6, label="medido")
        xx = np.linspace(-4.5 * s, 4.5 * s, 300)
        e.plot(xx, np.exp(-0.5 * (xx / s) ** 2) / (s * np.sqrt(2 * np.pi)), "k", lw=1.2,
               label=rf"$\mathcal{{N}}(0,\ \sigma^2)$, $\sigma$ = {s:.3f}°")
        e.set_xlim(-4.5 * s, 4.5 * s)
        e.set_xlabel(rf"${nombre}$ − media [°]")
        e.set_title(f"{golpes.sum()} muestras > 5σ excluidas (golpes)", fontsize=9)
        e.legend(fontsize=8, loc="upper right")
    ejes[0].set_ylabel("densidad [1/°]")
    fig.tight_layout()
    guardar(fig, "fig_histograma_acc", args.salida)


if __name__ == "__main__":
    main()
