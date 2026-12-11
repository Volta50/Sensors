#!/usr/bin/env python3
"""
grabar.py — Guarda todos los tópicos en CSV (uno por tópico) en
datos/AAAAMMDD_HHMMSS/.

    python grabar.py            hasta Ctrl+C
    python grabar.py 60         60 s

Para medir R con la IMU quieta use reposo.py, que graba y analiza.

Los scripts de análisis usan solos la última grabación.
"""
import argparse
import csv
import json
import os
import time

import zmq

from myoki import firmware, red
from myoki.datos import DATOS, relativa


def aplanar(m: dict) -> dict:
    """Listas → columnas: P_diag → P_diag_0..5, K → K_0..17."""
    out = {}
    for k, v in m.items():
        if isinstance(v, list):
            for i, e in enumerate(v):
                out[f"{k}_{i}"] = e
        else:
            out[k] = v
    return out


def guardar_config(carpeta):
    """Guarda el montaje y la calibración del firmware con que se graba: los
    análisis los necesitan aunque después cambien en el firmware."""
    try:
        cfg = {"C_MS": firmware.leer_matriz("C_MS"),
               "MAG_OFFSET": firmware.leer_arreglo("MAG_OFFSET"),
               "MAG_ESCALA": firmware.leer_arreglo("MAG_ESCALA")}
    except SystemExit:
        return
    with open(os.path.join(carpeta, "config.json"), "w") as f:
        json.dump(cfg, f, indent=1)


def grabar(segundos=0, host="localhost"):
    """Graba todos los tópicos durante `segundos` (0 = hasta Ctrl+C). Devuelve
    la carpeta, o None si no llegó nada."""
    carpeta = os.path.join(DATOS, time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(carpeta, exist_ok=True)
    guardar_config(carpeta)
    sub = red.suscriptor(host, hwm=100000, timeout_ms=500)

    archivos, escritores, cuenta = {}, {}, {}
    hasta = f"{segundos:.0f} s" if segundos else "Ctrl+C para terminar"
    print(f"[grabar] guardando en {relativa(carpeta)}/  ({hasta})")
    t0 = ultimo_aviso = time.time()
    avisado = False
    try:
        while not segundos or time.time() - t0 < segundos:
            if time.time() - ultimo_aviso >= 10:
                ultimo_aviso = time.time()
                print(f"  {time.time() - t0:4.0f} s, {cuenta.get('imu/raw', 0)} muestras")
            try:
                top, msg = red.recibir(sub)
            except zmq.Again:
                if not cuenta and time.time() - t0 > 3 and not avisado:
                    print("  (no llegan datos: ¿está corriendo el puente o el simulador?)")
                    avisado = True
                continue
            fila = aplanar(msg)
            if top not in escritores:
                f = open(os.path.join(carpeta, top.replace("/", "_") + ".csv"), "w", newline="")
                w = csv.DictWriter(f, fieldnames=list(fila.keys()), extrasaction="ignore")
                w.writeheader()
                archivos[top], escritores[top], cuenta[top] = f, w, 0
            escritores[top].writerow(fila)
            cuenta[top] += 1
    except KeyboardInterrupt:
        pass
    finally:
        for f in archivos.values():
            f.close()
        print("[grabar] filas guardadas:", cuenta)
        if not cuenta:                             # no llegó nada: no dejar la carpeta
            for f in os.listdir(carpeta):
                os.remove(os.path.join(carpeta, f))
            os.rmdir(carpeta)
            return None
    return carpeta


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("segundos", nargs="?", type=float, default=0, help="duración (0 = hasta Ctrl+C)")
    ap.add_argument("--host", default="localhost", help="IP del PC del puente")
    args = ap.parse_args()
    grabar(args.segundos, args.host)


if __name__ == "__main__":
    main()
