#!/usr/bin/env python3
"""
reposo.py — Ruido de las mediciones con la IMU QUIETA (sección 5.1): graba y
calcula R (varianza de φ_acc, θ_acc y ψ_mag), la desviación de Allan y el
histograma frente a una normal.

    python reposo.py                  graba 60 s y analiza
    python reposo.py 120              graba 120 s y analiza
    python reposo.py ultima           analiza la última grabación
    python reposo.py 20261208_180733  analiza esa grabación

Deje la IMU quieta sobre la mesa antes de empezar; los primeros 2 s no se usan
(--descartar). Las figuras (fig_allan, fig_histograma_acc) quedan en la
carpeta de la grabación; las de la grabación de la memoria, en
lab_docs/images. Al final ofrece escribir R_PHI, R_THETA y R_PSI en el firmware.

Las grabaciones hechas con el montaje anterior de la BMI160 (lista
MONTAJE_VIEJO en myoki/datos.py) se pasan solas al montaje actual.
"""
import argparse
import json
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from grabar import grabar
from myoki import firmware
from myoki.datos import (GRABACION_MEMORIA, IMAGENES, MONTAJE_VIEJO, carpeta, leer_csv,
                         relativa)

R2D = 180.0 / np.pi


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
    print(f"guardada {relativa(os.path.join(salida, nombre))}.(pdf|png)")


# ----------------------------------------------------------------------------
#  R
# ----------------------------------------------------------------------------
def calcular_R(dir_, phi, theta, raw, sel, descartar):
    """Imprime las varianzas y revisiones; devuelve {define: valor} para el firmware."""
    var_phi, var_theta = np.var(phi, ddof=1), np.var(theta, ddof=1)
    rho = np.corrcoef(phi, theta)[0, 1]
    print(f"\nφ_acc: media {phi.mean()*R2D:8.3f}°   σ = {np.sqrt(var_phi)*R2D:.4f}°   σ² = {var_phi:.3e} rad²")
    print(f"θ_acc: media {theta.mean()*R2D:8.3f}°   σ = {np.sqrt(var_theta)*R2D:.4f}°   σ² = {var_theta:.3e} rad²")
    print(f"correlación φ_acc–θ_acc: {rho:+.3f}" + ("  (baja → R diagonal)" if abs(rho) < 0.3 else ""))
    nuevos = {"R_PHI": var_phi, "R_THETA": var_theta}

    ruta_mag = os.path.join(dir_, "est_mag.csv")
    if os.path.exists(ruta_mag):
        mag = leer_csv(ruta_mag)
        s = mag["t"] >= mag["t"][0] + descartar
        psi = np.unwrap(mag["psi"][s])
        var_psi = np.var(psi, ddof=1)
        print(f"ψ_mag: media {np.degrees(psi.mean()):8.3f}°   σ = {np.degrees(np.sqrt(var_psi)):.4f}°   "
              f"σ² = {var_psi:.3e} rad²   ({psi.size} muestras)")
        nuevos["R_PSI"] = var_psi

    f = np.sqrt(raw["ax"][sel]**2 + raw["ay"][sel]**2 + raw["az"][sel]**2)
    print(f"\nAcelerómetro: |f_b| medio = {f.mean():.4f} g (debería ser ≈ 1 g)")

    nuevo = sel & (raw.get("mag_nuevo", np.zeros_like(sel)) == 1)
    if nuevo.any():
        # Revisión del eje z del magnetómetro: con la placa quieta, el campo
        # calibrado llevado a un marco nivelado debe apuntar hacia abajo (≈ +30°).
        m = np.c_[raw["mx"][nuevo], raw["my"][nuevo], raw["mz"][nuevo]].mean(axis=0)
        ruta_cfg = os.path.join(dir_, "config.json")
        if os.path.exists(ruta_cfg):              # calibración con que se grabó
            with open(ruta_cfg) as fh:
                cfg = json.load(fh)
        else:
            cfg = {k: firmware.leer_arreglo(k) for k in ("MAG_OFFSET", "MAG_ESCALA")}
            print("  (la grabación no tiene config.json: uso la calibración actual del firmware)")
        mc = (m - np.array(cfg["MAG_OFFSET"])) * np.array(cfg["MAG_ESCALA"])
        ph, th = phi.mean(), theta.mean()
        zh = (-mc[0] * np.sin(th) + mc[1] * np.sin(ph) * np.cos(th) + mc[2] * np.cos(ph) * np.cos(th))
        xh = mc[0] * np.cos(th) + mc[1] * np.sin(ph) * np.sin(th) + mc[2] * np.cos(ph) * np.sin(th)
        yh = mc[1] * np.cos(ph) - mc[2] * np.sin(ph)
        incl = np.degrees(np.arctan2(zh, np.hypot(xh, yh)))
        print(f"Magnetómetro: |m_cal| = {np.linalg.norm(mc):.1f} µT, inclinación = {incl:+.1f}° "
              "(en Colombia ≈ +30°, hacia abajo)")
        if incl < 0:
            print("  ⚠ Inclinación negativa: el signo de z en C_MS está al revés (o la "
                  "calibración es de otro C_MS).")

    actual = firmware.leer()
    print("\n            firmware      medido")
    for k, v in nuevos.items():
        print(f"  {k:<8}  {actual.get(k, float('nan')):.3e}    {v:.3e}  rad²")
    print("(Es la R en reposo. En movimiento el acelerómetro también mide la aceleración lineal.)")
    return nuevos


# ----------------------------------------------------------------------------
#  Allan e histograma
# ----------------------------------------------------------------------------
def figura_allan(phi, theta, w, dt, salida):
    fig, ejes = plt.subplots(1, 2, figsize=(10, 4))
    for y, nombre, c in ((phi, r"$\phi_{acc}$", "C0"), (theta, r"$\theta_{acc}$", "C1")):
        tau, s = allan(np.degrees(y), dt)
        ejes[0].loglog(tau, s, "o-", ms=2.5, color=c, label=nombre)
        ejes[0].loglog(tau, s[0] * np.sqrt(tau[0] / tau), "--", color=c, lw=0.8)
    print()
    for j, (nombre, c) in enumerate(((r"$p$", "C0"), (r"$q$", "C1"), (r"$r$", "C2"))):
        tau, s = allan(np.degrees(w[j]), dt)
        ejes[1].loglog(tau, s, "o-", ms=2.5, color=c, label=nombre)
        ejes[1].loglog(tau, s[0] * np.sqrt(tau[0] / tau), "--", color=c, lw=0.8)
        print(f"Giróscopo eje {'xyz'[j]}: media {w[j].mean()*R2D:+.4f} °/s, "
              f"σ = {w[j].std(ddof=1)*R2D:.4f} °/s, Allan σ(1 s) = {np.interp(1.0, tau, s):.4f} °/s")
    ejes[0].set_title("Acelerómetro")
    ejes[0].set_ylabel(r"$\sigma(\tau)$ [°]")
    ejes[1].set_title("Giróscopo")
    ejes[1].set_ylabel(r"$\sigma(\tau)$ [°/s]")
    for e in ejes:
        e.set_xlabel(r"$\tau$ [s]")
        e.plot([], [], "k--", lw=0.8, label="pendiente $-1/2$")
        e.legend(fontsize=9)
    fig.tight_layout()
    guardar(fig, "fig_allan", salida)


def figura_histograma(phi, theta, salida):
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
    guardar(fig, "fig_histograma_acc", salida)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("fuente", nargs="?", default="60",
                    help="segundos a grabar (60), 'ultima' o una carpeta de datos/")
    ap.add_argument("--descartar", type=float, default=2.0,
                    help="segundos iniciales que no se usan (cuando se soltó la IMU)")
    ap.add_argument("--host", default="localhost", help="IP del PC del puente")
    ap.add_argument("--salida", help=argparse.SUPPRESS)
    args = ap.parse_args()

    # sólo dígitos = segundos (float() aceptaría "20261209_003407" como número)
    segundos = float(args.fuente) if re.fullmatch(r"\d+(\.\d+)?", args.fuente) else None
    if segundos is not None:
        print(f"[reposo] deje la IMU QUIETA; grabando {segundos:.0f} s")
        dir_ = grabar(segundos, args.host)
        if dir_ is None:
            raise SystemExit("No llegaron datos: no hay nada que analizar.")
    else:
        dir_ = carpeta(None if args.fuente == "ultima" else args.fuente)

    if args.salida is None:
        args.salida = IMAGENES if os.path.basename(dir_) == GRABACION_MEMORIA else dir_

    raw = leer_csv(os.path.join(dir_, "imu_raw.csv"))
    sel = raw["t"] >= raw["t"][0] + args.descartar
    t = raw["t"][sel]
    f = np.vstack([raw["ax"], raw["ay"], raw["az"]])[:, sel]
    w = np.vstack([raw["wx"], raw["wy"], raw["wz"]])[:, sel]
    if os.path.basename(dir_) in MONTAJE_VIEJO:
        # viejo {b}: (x_s, −y_s, −z_s)  →  actual {b}: (y_s, x_s, −z_s)
        print(f"{relativa(dir_)} se grabó con el montaje anterior: se pasa al actual")
        f = np.vstack([-f[1], f[0], f[2]])
        w = np.vstack([-w[1], w[0], w[2]])
    dt = np.median(np.diff(t))
    print(f"\n{relativa(dir_)}: {len(t)} muestras, {t[-1] - t[0]:.1f} s, {1 / dt:.0f} Hz")

    g = -f                                         # en reposo g_b = −f_b
    phi = np.arctan2(g[1], g[2])                   # ec. (19)
    theta = np.arctan2(-g[0], np.hypot(g[1], g[2]))  # ec. (20)

    nuevos = calcular_R(dir_, phi, theta, raw, sel, args.descartar)

    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3,
                         "legend.frameon": False, "savefig.bbox": "tight"})
    figura_allan(phi, theta, w, dt, args.salida)
    figura_histograma(phi, theta, args.salida)

    firmware.preguntar_y_escribir(defines=nuevos, comentario=relativa(dir_))


if __name__ == "__main__":
    main()
