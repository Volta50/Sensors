#!/usr/bin/env python3
"""
analizar_R.py — Calcula R a partir de una grabación con la IMU QUIETA
(actividad de la sección 5.1): varianza de φ_acc, θ_acc y, si hay
magnetómetro, de ψ_mag.

    python grabar.py 60         (IMU quieta sobre la mesa)
    python analizar_R.py        usa la última grabación
    python analizar_R.py 20261208_180733          otra grabación
    python analizar_R.py --grafica                además, series e histogramas

Al final ofrece escribir R_PHI, R_THETA y R_PSI en el firmware.
También muestra el sesgo y el ruido del giróscopo en reposo.
"""
import argparse
import json
import os

import numpy as np

from myoki import firmware
from myoki.datos import carpeta, leer_csv, relativa

R2D = 180.0 / np.pi


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("carpeta", nargs="?", help="grabación (por defecto la última)")
    ap.add_argument("--descartar", type=float, default=2.0,
                    help="segundos iniciales que no se usan (cuando se soltó la IMU)")
    ap.add_argument("--grafica", action="store_true")
    args = ap.parse_args()

    dir_ = carpeta(args.carpeta, requiere="est_acc.csv")
    acc = leer_csv(os.path.join(dir_, "est_acc.csv"))
    sel = acc["t"] >= acc["t"][0] + args.descartar
    phi, theta = acc["phi"][sel], acc["theta"][sel]
    dur = acc["t"][sel][-1] - acc["t"][sel][0]

    var_phi, var_theta = np.var(phi, ddof=1), np.var(theta, ddof=1)
    rho = np.corrcoef(phi, theta)[0, 1]
    print(f"\nMuestras: {phi.size}  ({dur:.1f} s)")
    print(f"φ_acc: media {phi.mean()*R2D:8.3f}°   σ = {np.sqrt(var_phi)*R2D:.4f}°   σ² = {var_phi:.3e} rad²")
    print(f"θ_acc: media {theta.mean()*R2D:8.3f}°   σ = {np.sqrt(var_theta)*R2D:.4f}°   σ² = {var_theta:.3e} rad²")
    print(f"correlación φ_acc–θ_acc: {rho:+.3f}" + ("  (baja → R diagonal)" if abs(rho) < 0.3 else ""))
    nuevos = {"R_PHI": var_phi, "R_THETA": var_theta}

    ruta_mag = os.path.join(dir_, "est_mag.csv")
    if os.path.exists(ruta_mag):
        mag = leer_csv(ruta_mag)
        s = mag["t"] >= mag["t"][0] + args.descartar
        psi = np.unwrap(mag["psi"][s])
        var_psi = np.var(psi, ddof=1)
        print(f"ψ_mag: media {np.degrees(psi.mean()):8.3f}°   σ = {np.degrees(np.sqrt(var_psi)):.4f}°   "
              f"σ² = {var_psi:.3e} rad²   ({psi.size} muestras)")
        nuevos["R_PSI"] = var_psi

    ruta_raw = os.path.join(dir_, "imu_raw.csv")
    if os.path.exists(ruta_raw):
        raw = leer_csv(ruta_raw)
        s = raw["t"] >= raw["t"][0] + args.descartar
        print("\nGiróscopo en reposo (marco del cuerpo):")
        for eje in ("wx", "wy", "wz"):
            w = raw[eje][s]
            print(f"  {eje}: media {w.mean()*R2D:+.4f} °/s   σ = {w.std(ddof=1)*R2D:.4f} °/s")
        f = np.sqrt(raw["ax"][s]**2 + raw["ay"][s]**2 + raw["az"][s]**2)
        print(f"Acelerómetro: |f_b| medio = {f.mean():.4f} g (debería ser ≈ 1 g)")
        nuevo = s & (raw["mag_nuevo"] == 1)
        if nuevo.any():
            # Revisión del eje z del magnetómetro: con la placa quieta y nivelada, el
            # campo calibrado en NED debe apuntar hacia abajo (+z) en Colombia (≈ +30°).
            m = np.c_[raw["mx"][nuevo], raw["my"][nuevo], raw["mz"][nuevo]].mean(axis=0)
            ruta_cfg = os.path.join(dir_, "config.json")
            if os.path.exists(ruta_cfg):          # calibración con que se grabó
                with open(ruta_cfg) as f:
                    cfg = json.load(f)
            else:
                cfg = {k: firmware.leer_arreglo(k) for k in ("MAG_OFFSET", "MAG_ESCALA")}
                print("  (la grabación no tiene config.json: uso la calibración actual del firmware)")
            mc = (m - np.array(cfg["MAG_OFFSET"])) * np.array(cfg["MAG_ESCALA"])
            phi_m, th_m = phi.mean(), theta.mean()
            # se lleva el campo a un marco nivelado con (23)-(24) y su vertical
            zh = (-mc[0] * np.sin(th_m) + mc[1] * np.sin(phi_m) * np.cos(th_m)
                  + mc[2] * np.cos(phi_m) * np.cos(th_m))
            xh = (mc[0] * np.cos(th_m) + mc[1] * np.sin(phi_m) * np.sin(th_m)
                  + mc[2] * np.cos(phi_m) * np.sin(th_m))
            yh = mc[1] * np.cos(phi_m) - mc[2] * np.sin(phi_m)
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

    if args.grafica:
        import matplotlib.pyplot as plt
        fig, ej = plt.subplots(2, 2, figsize=(10, 6))
        for fila, (v, nombre) in enumerate([(phi, "φ_acc"), (theta, "θ_acc")]):
            ej[fila, 0].plot(acc["t"][sel], v * R2D, lw=0.5)
            ej[fila, 0].set_ylabel(f"{nombre} [°]")
            ej[fila, 1].hist((v - v.mean()) * R2D, bins=60, density=True)
            ej[fila, 1].set_xlabel(f"{nombre} − media [°]")
        ej[1, 0].set_xlabel("t [s]")
        fig.suptitle("IMU en reposo: ruido de las mediciones del acelerómetro")
        plt.tight_layout()
        plt.show()

    firmware.preguntar_y_escribir(defines=nuevos, comentario=relativa(dir_))


if __name__ == "__main__":
    main()
