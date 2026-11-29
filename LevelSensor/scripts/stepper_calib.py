#!/usr/bin/env python3
"""
Calibración voltaje -> nivel (cm) con ESP32.

Uso:
    pip install pyserial numpy
    python stepper_calib.py                    # autodetecta el puerto
    python stepper_calib.py --port COM5        # o /dev/ttyUSB0
    python stepper_calib.py --csv ../data/final/calibracion_Up.csv

Comandos dentro del programa:
    m,<dx_cm>      modo manual: mueve el sensor dx cm (negativo = sentido contrario),
                   espera 5 s y toma 100 lecturas en 1 s. Ej: m,1  m,-0.5  m,2.25
    s              toma las 100 lecturas en la posición actual, sin mover
    z[,<cm>]       define la posición actual como <cm> (0 si se omite). Ej: z  z,10
    p              muestra la posición actual del sensor
    list           muestra las mediciones guardadas
    fit [grado]    ajusta nivel = f(V) por polinomio (grado 1 por defecto)
    undo           borra la última medición (resumen y crudo)
    q              salir

  nivel_cm en los CSV es la posición del sensor que informa el ESP32 (relativa al
  último 'z'). Al encender el ESP32 la posición vale 0: usa 'z' o 'z,<cm>' antes de medir.

Archivos generados (por defecto en data/pruebas/, con fecha y hora en el nombre):
    calibracion_<fecha>.csv         una fila por medición (media, desv. est., min, max, ...)
    calibracion_<fecha>_crudo.csv   las 100 muestras de cada medición
"""

import argparse
import csv
import re
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import serial
from serial.tools import list_ports

DATA_DIR = Path(__file__).resolve().parent.parent / "data"

SUMMARY_FIELDS = [
    "timestamp", "nivel_cm", "n", "mean_mV", "std_mV",
    "min_mV", "max_mV", "median_mV", "mean_V", "std_V", "elapsed_ms",
]
RAW_FIELDS = ["timestamp", "nivel_cm", "idx", "mV"]

NUM = r"([-+]?(?:\d+(?:\.\d*)?|\.\d+))"
CMD_M = re.compile(r"^m[\s,]+" + NUM + r"$", re.IGNORECASE)
CMD_Z = re.compile(r"^z(?:[\s,]+" + NUM + r")?$", re.IGNORECASE)
SETTLE_MARGIN_S = 5.0     # margen extra sobre los tiempos que anuncia el ESP32


# ----------------------------------------------------------------- Serial
def choose_port(port_arg):
    if port_arg:
        return port_arg
    ports = list(list_ports.comports())
    if not ports:
        sys.exit("No se encontró ningún puerto serie. Usa --port.")
    if len(ports) == 1:
        return ports[0].device
    print("Puertos disponibles:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  {p.description}")
    return ports[int(input("Elige el número: "))].device


def measure(ser, cmd, timeout=15.0, begin_timeout=3.0, verbose=True):
    """Envía cmd ("m,<dx>" o "s") y devuelve (nivel_cm, lista de mV, duración en ms).

    nivel_cm es la posición que informa el ESP32 en la línea BEGIN. Mientras el
    motor se mueve y durante la espera de 5 s el plazo se alarga con los tiempos
    que anuncia el ESP32 (líneas MOVE y WAIT).
    """
    ser.reset_input_buffer()
    ser.write(f"{cmd}\n".encode())

    samples, in_block, level = [], False, None
    got_reply = False
    t0 = time.time()
    deadline = t0 + timeout
    while time.time() < deadline:
        if not got_reply and time.time() - t0 > begin_timeout:
            raise TimeoutError(
                "El ESP32 no respondió. ¿Está cargado esp32_MuestreoCSV.ino (versión con motor)? "
                "(¿y el Monitor Serie del Arduino IDE cerrado?)"
            )
        line = ser.readline().decode(errors="replace").strip()
        if not line:
            continue
        if line.startswith("ERR") or line.startswith("Comando desconocido"):
            raise RuntimeError(f"ESP32: {line}")
        if line.startswith("MOVE,"):
            got_reply = True
            _, dx, steps, move_ms = line.split(",")
            deadline = time.time() + int(move_ms) / 1000.0 + SETTLE_MARGIN_S
            if verbose:
                print(f"  moviendo {float(dx):+.3f} cm ({steps} pasos, ~{int(move_ms) / 1000:.1f} s)...")
        elif line.startswith("POS,"):
            if verbose:
                print(f"  posición: {float(line.split(',')[1]):.3f} cm")
        elif line.startswith("WAIT,"):
            wait_ms = int(line.split(",")[1])
            deadline = time.time() + wait_ms / 1000.0 + SETTLE_MARGIN_S
            if verbose:
                print(f"  esperando {wait_ms / 1000:.0f} s a que se estabilice...")
        elif line.startswith("BEGIN"):
            got_reply, in_block, samples = True, True, []
            level = line.split(",", 1)[1]
            deadline = time.time() + timeout
        elif in_block and line.startswith("S,"):
            samples.append(int(line.split(",")[2]))
        elif in_block and line.startswith("END,"):
            _, n_expected, elapsed = line.split(",")
            if len(samples) != int(n_expected):
                raise RuntimeError(
                    f"Se recibieron {len(samples)} muestras de {n_expected}; repite con 's'."
                )
            return level, samples, int(elapsed)
        # cualquier otra línea (lectura continua, mensajes) se ignora
    raise TimeoutError("El ESP32 no respondió a tiempo.")


def query_position(ser, cmd, timeout=3.0):
    """Envía 'p' o 'z[,cm]' y devuelve la posición (cm) que responde el ESP32."""
    ser.reset_input_buffer()
    ser.write(f"{cmd}\n".encode())
    deadline = time.time() + timeout
    while time.time() < deadline:
        line = ser.readline().decode(errors="replace").strip()
        if line.startswith("ERR"):
            raise RuntimeError(f"ESP32: {line}")
        if line.startswith("POS,"):
            return float(line.split(",")[1])
    raise TimeoutError("El ESP32 no respondió a tiempo.")


# ------------------------------------------------------------------ Datos
def compute_stats(samples_mv):
    a = np.asarray(samples_mv, dtype=float)
    return {
        "n": a.size,
        "mean_mV": a.mean(),
        "std_mV": a.std(ddof=1),          # desviación estándar muestral
        "min_mV": a.min(),
        "max_mV": a.max(),
        "median_mV": np.median(a),
        "mean_V": a.mean() / 1000.0,
        "std_V": a.std(ddof=1) / 1000.0,
    }


def append_rows(path, fields, rows):
    new_file = not path.exists() or path.stat().st_size == 0
    with open(path, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        if new_file:
            w.writeheader()
        w.writerows(rows)


def read_rows(path):
    if not path.exists() or path.stat().st_size == 0:
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def write_rows(path, fields, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def save_measurement(summary_path, raw_path, level, samples, elapsed_ms):
    ts = datetime.now().isoformat(timespec="milliseconds")
    st = compute_stats(samples)
    summary = {
        "timestamp": ts,
        "nivel_cm": level,
        "n": st["n"],
        "mean_mV": f"{st['mean_mV']:.3f}",
        "std_mV": f"{st['std_mV']:.3f}",
        "min_mV": int(st["min_mV"]),
        "max_mV": int(st["max_mV"]),
        "median_mV": f"{st['median_mV']:.1f}",
        "mean_V": f"{st['mean_V']:.5f}",
        "std_V": f"{st['std_V']:.5f}",
        "elapsed_ms": elapsed_ms,
    }
    raw = [{"timestamp": ts, "nivel_cm": level, "idx": i, "mV": mv}
           for i, mv in enumerate(samples)]
    append_rows(summary_path, SUMMARY_FIELDS, [summary])
    append_rows(raw_path, RAW_FIELDS, raw)
    return st


# --------------------------------------------------------------- Comandos
def cmd_list(summary_path):
    rows = read_rows(summary_path)
    if not rows:
        print("Aún no hay mediciones.")
        return
    print(f"{'#':>3} {'nivel_cm':>9} {'media_V':>9} {'std_mV':>8} {'min_mV':>7} {'max_mV':>7} {'n':>4}")
    for i, r in enumerate(rows, 1):
        print(f"{i:>3} {r['nivel_cm']:>9} {r['mean_V']:>9} {r['std_mV']:>8} "
              f"{r['min_mV']:>7} {r['max_mV']:>7} {r['n']:>4}")


def cmd_undo(summary_path, raw_path):
    rows = read_rows(summary_path)
    if not rows:
        print("No hay nada que borrar.")
        return
    last = rows[-1]
    write_rows(summary_path, SUMMARY_FIELDS, rows[:-1])
    raw = [r for r in read_rows(raw_path) if r["timestamp"] != last["timestamp"]]
    write_rows(raw_path, RAW_FIELDS, raw)
    print(f"Borrada la medición de nivel {last['nivel_cm']} cm ({last['timestamp']}).")


def cmd_fit(summary_path, degree):
    rows = read_rows(summary_path)
    v = np.array([float(r["mean_V"]) for r in rows])
    y = np.array([float(r["nivel_cm"]) for r in rows])
    if len(set(y)) <= degree:
        print(f"Para un ajuste de grado {degree} necesitas al menos {degree + 1} niveles distintos.")
        return

    coefs = np.polyfit(v, y, degree)
    pred = np.polyval(coefs, v)
    res = y - pred
    rmse = np.sqrt(np.mean(res ** 2))
    ss_tot = np.sum((y - y.mean()) ** 2)
    r2 = 1 - np.sum(res ** 2) / ss_tot if ss_tot > 0 else float("nan")

    terms = [f"{c:.6g}*V^{degree - i}" if degree - i > 0 else f"{c:.6g}"
             for i, c in enumerate(coefs)]
    print(f"\nAjuste grado {degree}:  nivel_cm = " + " + ".join(terms).replace("+ -", "- "))
    print(f"R² = {r2:.6f}   RMSE = {rmse:.4f} cm   error máx = {np.abs(res).max():.4f} cm")
    print(f"Coeficientes (de mayor a menor grado): {[float(f'{c:.8g}') for c in coefs]}")
    if degree == 1:
        print(f"\nPara el ESP32:  float nivel_cm = {coefs[0]:.6f}f * V {"-" if coefs[1] < 0 else "+"} {abs(coefs[1]):.6f}f;")
    print("\n  nivel_cm   V_medio   nivel_ajustado   residuo")
    for yi, vi, pi, ri in zip(y, v, pred, res):
        print(f"  {yi:8.2f}  {vi:8.4f}  {pi:14.3f}  {ri:+8.3f}")
    print()


# ------------------------------------------------------------------- Main
def main():
    ap = argparse.ArgumentParser(description="Calibración voltaje->nivel con ESP32")
    ap.add_argument("--port", help="Puerto serie (COM5, /dev/ttyUSB0...). Autodetecta si se omite.")
    ap.add_argument("--baud", type=int, default=115200)
    default_csv = DATA_DIR / "pruebas" / f"calibracion_{datetime.now():%Y%m%d_%H%M%S}.csv"
    ap.add_argument("--csv", default=str(default_csv), help="CSV de resumen")
    args = ap.parse_args()

    summary_path = Path(args.csv)
    raw_path = summary_path.with_name(summary_path.stem + "_crudo" + summary_path.suffix)
    summary_path.parent.mkdir(parents=True, exist_ok=True)

    port = choose_port(args.port)
    print(f"Conectando a {port} @ {args.baud}...")
    ser = serial.Serial(port, args.baud, timeout=1)
    time.sleep(2)                 # el ESP32 se reinicia al abrir el puerto
    ser.reset_input_buffer()

    print(__doc__.split("Comandos dentro del programa:")[1].split("Archivos generados:")[0])
    print(f"Guardando en: {summary_path}  y  {raw_path}\n")

    try:
        while True:
            try:
                text = input("> ").strip()
            except EOFError:
                break
            if not text:
                continue
            low = text.lower()

            if low in ("q", "quit", "exit"):
                break
            elif low == "list":
                cmd_list(summary_path)
            elif low == "undo":
                cmd_undo(summary_path, raw_path)
            elif low.startswith("fit"):
                parts = low.split()
                try:
                    deg = int(parts[1]) if len(parts) > 1 else 1
                except ValueError:
                    print("Uso: fit [grado]")
                    continue
                if not read_rows(summary_path):
                    print("Aún no hay mediciones.")
                else:
                    cmd_fit(summary_path, deg)
            elif (m := CMD_M.match(text)) or low == "s":
                if m:
                    dx = float(m.group(1))
                    cmd = f"m,{dx:g}"
                    print(f"Moviendo {dx:+g} cm, esperando 5 s y midiendo...")
                else:
                    cmd = "s"
                    print("Midiendo en la posición actual (~1 s)...")
                try:
                    level, samples, elapsed = measure(ser, cmd)
                except (RuntimeError, TimeoutError, ValueError, IndexError) as e:
                    print(f"Error: {e}")
                    continue
                st = save_measurement(summary_path, raw_path, level, samples, elapsed)
                print(f"  nivel {level} cm | media {st['mean_mV']:.1f} mV ({st['mean_V']:.4f} V) | "
                      f"std {st['std_mV']:.2f} mV | min {st['min_mV']:.0f} / max {st['max_mV']:.0f} mV | "
                      f"n={st['n']} | {elapsed} ms  -> guardado")
            elif (m := CMD_Z.match(text)) or low == "p":
                cmd = "p" if low == "p" else (f"z,{float(m.group(1)):g}" if m.group(1) else "z")
                try:
                    pos = query_position(ser, cmd)
                except (RuntimeError, TimeoutError, ValueError) as e:
                    print(f"Error: {e}")
                    continue
                print(f"  posición del sensor: {pos:.3f} cm")
            else:
                print("Comando no reconocido. Usa: m,<dx_cm> | s | z[,cm] | p | list | fit [grado] | undo | q")
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        print("\nPuerto cerrado.")


if __name__ == "__main__":
    main()
