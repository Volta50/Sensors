"""
datos.py — Rutas del proyecto y lectura de las grabaciones CSV.

Cada grabación de grabar.py es una carpeta datos/AAAAMMDD_HHMMSS/ con un CSV
por tópico (imu_raw.csv, est_kf.csv, est_acc.csv, est_mag.csv, ...).
"""
import csv
import glob
import os

import numpy as np

PYTHON = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATOS = os.path.join(PYTHON, "datos")
FIRMWARE = os.path.normpath(os.path.join(PYTHON, "..", "firmware", "myoki_imu_kf",
                                         "myoki_imu_kf.ino"))
IMAGENES = os.path.normpath(os.path.join(PYTHON, "..", "..", "..", "lab_docs", "images"))

# Grabaciones tomadas con el montaje anterior de la BMI160, C_BS = diag(1, −1, −1).
# analizar_allan.py las pasa solo al montaje actual (x_b = y_s, y_b = x_s, z_b = −z_s).
MONTAJE_VIEJO = {"20261208_001422"}
# Grabación en reposo (118 s) de la que salen las figuras de R en la memoria.
GRABACION_MEMORIA = "20261208_001422"


def grabaciones():
    """Carpetas de datos/ de la más vieja a la más nueva."""
    return sorted(d for d in glob.glob(os.path.join(DATOS, "????????_??????")) if os.path.isdir(d))


def carpeta(arg=None, requiere="imu_raw.csv"):
    """La carpeta dada, o si no se da, la grabación más reciente que tenga `requiere`."""
    if arg:
        for c in (arg, os.path.join(DATOS, arg), os.path.join(PYTHON, arg)):
            if os.path.isdir(c):
                return os.path.abspath(c)
        raise SystemExit(f"No existe la carpeta {arg}")
    validas = [d for d in grabaciones() if os.path.exists(os.path.join(d, requiere))]
    if not validas:
        raise SystemExit(f"No hay grabaciones en {DATOS} (grabe una con: python grabar.py 60)")
    print(f"[datos] usando la última grabación: {os.path.relpath(validas[-1], PYTHON)}")
    return validas[-1]


def leer_csv(ruta):
    """CSV → dict de arreglos numpy (True/False → 1/0)."""
    with open(ruta, newline="") as f:
        filas = list(csv.DictReader(f))
    if not filas:
        raise SystemExit(f"{ruta} está vacío")

    def num(v):
        return {"True": 1.0, "False": 0.0}[v] if v in ("True", "False") else float(v)

    return {k: np.array([num(r[k]) for r in filas]) for k in filas[0]}


def relativa(ruta):
    return os.path.relpath(ruta, PYTHON).replace("\\", "/")
