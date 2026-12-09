#!/usr/bin/env python3
"""
iniciar.py — Arranca todo con un solo comando.

    python iniciar.py                 puente + ver_angulos
    python iniciar.py pk qr           además ver_PK y sintonizar
    python iniciar.py avion           además los aviones de papel 3D
    python iniciar.py todo            puente + todas las ventanas
    python iniciar.py sim pk          con el simulador en vez de la placa

Si no encuentra la ESP32, usa el simulador y lo avisa. La salida del puente se
ve en esta terminal. Ctrl+C (o cerrar esta terminal) cierra todo.

Ventanas: angulos, pk, qr (sintonizar), avion.
"""
import argparse
import os
import subprocess
import sys
import time

from myoki.serie import detectar_puerto

AQUI = os.path.dirname(os.path.abspath(__file__))
VENTANAS = {
    "angulos":  ["ver_angulos.py"],
    "pk":       ["ver_PK.py"],
    "qr":       ["sintonizar.py"],
    "avion":    ["ver_avion.py"],
}


def lanzar(script, *extra):
    return subprocess.Popen([sys.executable, os.path.join(AQUI, script), *extra], cwd=AQUI)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("que", nargs="*", help="sim, todo, " + ", ".join(VENTANAS))
    args = ap.parse_args()
    que = [q.lower() for q in args.que]
    malos = [q for q in que if q not in VENTANAS and q not in ("sim", "todo")]
    if malos:
        ap.error(f"no conozco: {', '.join(malos)}")

    ventanas = (["angulos", "pk", "qr", "avion"] if "todo" in que
                else ["angulos"] + [q for q in que if q in VENTANAS and q != "angulos"])

    if "sim" not in que and detectar_puerto(obligatorio=False):
        fuente = lanzar("puente.py")
    else:
        if "sim" not in que:
            print("[iniciar] no encontré la ESP32: uso el simulador")
        fuente = lanzar("simulador.py")

    time.sleep(1.0)            # que el puente abra los puertos ZeroMQ primero
    hijos = [lanzar(*VENTANAS[v]) for v in ventanas]
    try:
        while fuente.poll() is None and any(h.poll() is None for h in hijos):
            time.sleep(0.3)
    except KeyboardInterrupt:
        pass
    finally:
        for p in hijos + [fuente]:
            if p.poll() is None:
                p.terminate()
        print("[iniciar] listo")


if __name__ == "__main__":
    main()
