#!/usr/bin/env python3
"""
calibrar_mag.py — Calibración de hierro duro y suave del magnetómetro
(actividad de la sección 8).

Si se gira el sensor en todas las direcciones, las lecturas m_b deberían formar
una esfera centrada en el origen. El hierro duro la desplaza (offset m0) y el
hierro suave la estira en un elipsoide (escala distinta por eje):

    m0_i     = (max(m_i) + min(m_i)) / 2          (hierro duro)
    r_i      = (max(m_i) − min(m_i)) / 2          (radio de cada eje)
    escala_i = promedio(r) / r_i                   (hierro suave, por eje)
    m_cal    = (m_b − m0) · escala

    python calibrar_mag.py          graba 60 s: gire el sensor despacio en TODAS
                                    las direcciones (boca arriba, de lado, boca abajo)
    python calibrar_mag.py 90       graba 90 s
    python calibrar_mag.py datos/mag_calib_AAAAMMDD_HHMMSS.csv   nube ya guardada
    python calibrar_mag.py datos/AAAAMMDD_HHMMSS                 grabación de grabar.py

Muestra la nube antes y después, la guarda en lab_docs/images/fig_mag_calibracion
y ofrece escribir MAG_OFFSET y MAG_ESCALA en el firmware.
"""
import argparse
import os
import time

import numpy as np
import zmq

from myoki import firmware, red
from myoki.datos import DATOS, IMAGENES, carpeta, leer_csv, relativa


def grabar(host, duracion):
    sub = red.suscriptor(host, ("imu/raw",), timeout_ms=500)
    puntos, t0, ultimo_aviso = [], time.time(), 0
    print(f"[calibración] gire el sensor en todas las direcciones durante {duracion:.0f} s...")
    while time.time() - t0 < duracion:
        try:
            _, m = red.recibir(sub)
        except zmq.Again:
            continue
        if m.get("mag_nuevo"):
            puntos.append((m["mx"], m["my"], m["mz"]))
        s = int(time.time() - t0)
        if s >= ultimo_aviso + 10:
            ultimo_aviso = s
            print(f"  {s:3d} s, {len(puntos)} puntos")
    if not puntos:
        raise SystemExit("No llegaron datos del magnetómetro. ¿Está el puente corriendo "
                         "y el firmware detectó el MLX90393?")
    pts = np.array(puntos)
    os.makedirs(DATOS, exist_ok=True)
    ruta = os.path.join(DATOS, time.strftime("mag_calib_%Y%m%d_%H%M%S.csv"))
    # se anota el C_MS del firmware: la calibración sólo vale para ese montaje
    c_ms = " ".join(f"{v:g}" for v in firmware.leer_matriz("C_MS"))
    np.savetxt(ruta, pts, delimiter=",", header=f"# C_MS = {c_ms}\nmx,my,mz", comments="")
    print(f"[calibración] {len(pts)} puntos guardados en {relativa(ruta)}")
    return pts


def leer_nube(ruta):
    """CSV de este script. Avisa si se grabó con otro C_MS."""
    with open(ruta, encoding="utf-8") as f:
        primera = f.readline()
    actual = firmware.leer_matriz("C_MS")
    if primera.startswith("# C_MS ="):
        grabado = [float(v) for v in primera.split("=")[1].split()]
        if grabado != actual:
            print("⚠ Esta nube se grabó con otro C_MS: los valores no sirven para el "
                  "firmware actual. Vuelva a calibrar.")
    else:
        print("⚠ Esta nube no dice con qué C_MS se grabó; si C_MS cambió, no sirve.")
    return np.loadtxt(ruta, delimiter=",", comments="#", skiprows=1 + primera.startswith("#"))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("fuente", nargs="?", default="60",
                    help="segundos a grabar, un CSV de puntos o una carpeta de grabar.py")
    ap.add_argument("--host", default="localhost", help="IP del PC del puente")
    args = ap.parse_args()

    if args.fuente.replace(".", "", 1).isdigit():
        pts = grabar(args.host, float(args.fuente))
    elif args.fuente.endswith(".csv"):
        pts = leer_nube(args.fuente if os.path.exists(args.fuente)
                        else os.path.join(DATOS, os.path.basename(args.fuente)))
    else:
        d = leer_csv(os.path.join(carpeta(args.fuente), "imu_raw.csv"))
        nuevo = d["mag_nuevo"] == 1
        pts = np.c_[d["mx"][nuevo], d["my"][nuevo], d["mz"][nuevo]]

    mx, mn = pts.max(axis=0), pts.min(axis=0)
    m0 = (mx + mn) / 2
    r = (mx - mn) / 2
    escala = r.mean() / r
    cal = (pts - m0) * escala
    norma = np.linalg.norm(cal, axis=1)

    print(f"\n{len(pts)} puntos")
    for i, e in enumerate("xyz"):
        print(f"  m_{e}: min {mn[i]:7.2f}  max {mx[i]:7.2f}  → offset {m0[i]:7.2f} µT, "
              f"radio {r[i]:6.2f} µT, escala {escala[i]:.4f}")
    print(f"  |m_cal|: media {norma.mean():.2f} µT, desviación {norma.std():.2f} µT "
          f"({100 * norma.std() / norma.mean():.1f} %)")
    if (r.max() / r.min()) > 1.5:
        print("  ⚠ Un eje tiene un radio muy distinto: puede que no se haya girado el "
              "sensor en todas las direcciones.")

    # --- nube de puntos antes y después ---------------------------------------
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(10, 4.8))
    lim = 1.1 * np.abs(np.vstack([pts, cal])).max()
    u, v = np.mgrid[0:2 * np.pi:30j, 0:np.pi:15j]
    for k, (datos, titulo) in enumerate([(pts, "Antes de calibrar"),
                                         (cal, "Después de calibrar")]):
        ax = fig.add_subplot(1, 2, k + 1, projection="3d")
        ax.scatter(*datos.T, s=2, alpha=0.5, color="C0" if k == 0 else "C1")
        if k == 1:      # esfera de referencia con la norma media
            R = norma.mean()
            ax.plot_wireframe(R * np.cos(u) * np.sin(v), R * np.sin(u) * np.sin(v),
                              R * np.cos(v), color="gray", lw=0.3, alpha=0.4)
        ax.scatter(0, 0, 0, color="k", s=15)
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(-lim, lim)
        ax.set_box_aspect((1, 1, 1), zoom=0.85)
        ax.set_xlabel("$m_x$ [µT]"); ax.set_ylabel("$m_y$ [µT]"); ax.set_zlabel("$m_z$ [µT]")
        ax.set_title(titulo)
    fig.tight_layout()
    os.makedirs(IMAGENES, exist_ok=True)
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(IMAGENES, f"fig_mag_calibracion.{ext}"), dpi=300,
                    bbox_inches="tight")
    print(f"Figura guardada en {os.path.join(IMAGENES, 'fig_mag_calibracion')}.(pdf|png)")
    print("(cierre la ventana de la figura para seguir)")
    plt.show()

    firmware.preguntar_y_escribir(
        arreglos={"MAG_OFFSET": m0, "MAG_ESCALA": escala},
        comentario=f"calibración {time.strftime('%Y-%m-%d %H:%M')}")


if __name__ == "__main__":
    main()
