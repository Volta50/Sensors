#!/usr/bin/env python3
"""
calibracion_banco.py — Calibración nivel <-> voltaje con el banco de paso a paso
(firmware LevelSensor_Stepper.ino). Modo MANUAL: tú decides cada movimiento.

La posición del carro (cm, positiva = sube el nivel) se guarda como `nivel_cm`, con el
mismo formato de CSV que calibracion.py, así que se visualiza con plot_calibracion.py
(se abre solo al arrancar) y se analiza con analisis_datasheet.py.

Uso:
    python calibracion_banco.py                       # autodetecta el puerto
    python calibracion_banco.py --port COM5
    python calibracion_banco.py --csv ../../calibracion_Up.csv
    python calibracion_banco.py --sin-visor --grado 2

Comandos de la consola (comas o espacios, da igual):
  Banco
    m <dx>          mueve dx cm (negativo o decimal OK) y toma una ráfaga
    g <x>           va a x cm (absoluto) y toma una ráfaga
    s               ráfaga sin mover
    t <dx>          PRUEBA: mueve dx cm sin límites ni ráfaga
    v <us>          medio periodo de STEP (def. 800; subir si vibra y no gira)
    z [cm]          fija la posición actual como 0 (o como cm)
    p | i           posición | parámetros del banco
    n <N> | dt <ms> | w <ms> | b <cm> | lim <min> <max>|on|off | e 0|1
    live [s]        voltaje en vivo durante s segundos (def. 5); Ctrl+C lo corta
    raw <texto>     envía texto tal cual al ESP32
  Datos
    list            mediciones guardadas
    undo            borra la última medición
    fit [grado]     ajusta nivel = f(V) (grado 1 por defecto)
    visor           reabre plot_calibracion.py si se cerró
    h | q
"""

import argparse
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import serial

HERE = Path(__file__).resolve().parent
LEVEL_DIR = HERE.parent.parent                      # Sensors/LevelSensor
PLOT_SCRIPT = LEVEL_DIR / "plot_calibracion.py"

# Se reutilizan el formato de CSV y los comandos de datos de calibracion.py
sys.path.insert(0, str(LEVEL_DIR))
from calibracion import choose_port, save_measurement, cmd_list, cmd_undo, cmd_fit, read_rows  # noqa: E402

BANCO_HELP = __doc__.split("Comandos de la consola")[1]


class BenchError(Exception):
    pass


# =============================================================================
#                               Comunicación
# =============================================================================
class Bench:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.pos = None
        time.sleep(1.5)                 # abrir el puerto reinicia el ESP32
        self.drain(1.5, show=True)

    def close(self):
        self.ser.close()

    def send(self, text):
        self.ser.write((text.strip() + "\n").encode())

    def readline(self):
        return self.ser.readline().decode(errors="replace").strip()

    def drain(self, seconds=0.3, show=False):
        end = time.time() + seconds
        while time.time() < end:
            ln = self.readline()
            if ln and show and (ln.startswith("#") or ln.startswith("INFO,")):
                print("  " + ln)

    def transact(self, cmd, until, timeout=3.0):
        """Envía cmd y recoge líneas hasta una de tipo `until`.
        El plazo se alarga con lo que anuncian MOVE y WAIT."""
        self.ser.reset_input_buffer()
        self.send(cmd)
        lines = []
        deadline = time.time() + timeout
        while time.time() < deadline:
            ln = self.readline()
            if not ln:
                continue
            kind = ln.split(",", 1)[0]
            if kind == "ERR":
                raise BenchError(ln[4:])
            if ln.startswith("#"):
                print("  " + ln)
                continue
            if kind == "D":
                continue
            f = ln.split(",")
            try:
                if kind == "POS":
                    self.pos = float(f[1])
                elif kind == "MOVE":
                    print(f"  moviendo {float(f[1]):+.3f} cm ({f[2]} pasos, ~{int(f[3]) / 1000:.1f} s)")
                    deadline = time.time() + float(f[3]) / 1000 + 3
                elif kind == "WAIT":
                    print(f"  asentando y midiendo (~{int(f[1]) / 1000:.1f} s)...")
                    deadline = time.time() + float(f[1]) / 1000 + 3
                elif kind in ("BEGIN", "S"):
                    deadline = max(deadline, time.time() + 2)
            except (ValueError, IndexError):
                pass
            lines.append(ln)
            if kind in until:
                return lines
        raise BenchError(f"sin respuesta a '{cmd}' (timeout). ¿Está cargado LevelSensor_Stepper.ino?")

    def burst(self, cmd):
        """Comando que termina en ráfaga (m, g, s). Devuelve (pos_cm, [mV], dur_ms)."""
        pos, samples, end = None, [], None
        for ln in self.transact(cmd, ("END",)):
            f = ln.split(",")
            if f[0] == "BEGIN":
                pos = float(f[1])
            elif f[0] == "S":
                samples.append(int(f[2]))
            elif f[0] == "END":
                end = f
        if end is None or pos is None:
            raise BenchError("ráfaga incompleta")
        if len(samples) != int(end[1]):
            raise BenchError(f"llegaron {len(samples)} muestras de {end[1]}; repite la medición")
        self.pos = pos
        return pos, samples, int(end[2])

    def live(self, seconds):
        self.send("c,1")
        end = time.time() + seconds
        try:
            while time.time() < end:
                ln = self.readline()
                if ln.startswith("D,"):
                    mv = int(ln.split(",")[2])
                    print(f"\r  {mv:5d} mV  ({mv / 1000:.3f} V)   ", end="", flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            self.send("c,0")
            print()
            time.sleep(0.2)
            self.ser.reset_input_buffer()


# =============================================================================
#                               Visor
# =============================================================================
def open_viewer(csv_path, grado):
    if not PLOT_SCRIPT.exists():
        print(f"  No se encontró {PLOT_SCRIPT}")
        return None
    print(f"  Abriendo visor: {PLOT_SCRIPT.name} {csv_path}")
    return subprocess.Popen([sys.executable, str(PLOT_SCRIPT), "--csv", str(csv_path),
                             "--grado", str(grado)])


# =============================================================================
#                               Consola
# =============================================================================
NUM = r"-?\d+(?:\.\d+)?"
CMDS_BURST = re.compile(rf"^(m|g)\s+({NUM})$")
CMDS_SIMPLE = {   # comando -> (regex de argumentos, respuesta esperada)
    "z": (rf"^({NUM})?$", ("POS",)),
    "p": (r"^$", ("POS",)),
    "t": (rf"^{NUM}$", ("POS",)),
    "v": (r"^\d+$", ("INFO",)),
    "i": (r"^$", ("INFO",)),
    "n": (r"^\d+$", ("INFO",)),
    "dt": (rf"^{NUM}$", ("INFO",)),
    "w": (r"^\d+$", ("INFO",)),
    "b": (rf"^{NUM}$", ("INFO",)),
    "lim": (rf"^(on|off|{NUM}\s+{NUM})$", ("INFO",)),
    "e": (r"^[01]$", ("INFO",)),
}
INFO_KEYS = ("pos_cm", "n", "dt_ms", "settle_ms", "backlash_cm", "lim_on",
             "lim_min", "lim_max", "motor_off", "pasos_cm", "step_half_us")


def do_burst(bench, cmd, summary_path, raw_path):
    pos, samples, dur = bench.burst(cmd)
    level = f"{pos:.3f}".rstrip("0").rstrip(".")
    st = save_measurement(summary_path, raw_path, level, samples, dur)
    print(f"  nivel {level} cm | media {st['mean_mV']:.1f} mV ({st['mean_V']:.4f} V) | "
          f"std {st['std_mV']:.2f} mV | min {st['min_mV']:.0f} / max {st['max_mV']:.0f} mV | "
          f"n={st['n']} | {dur} ms  -> guardado")
    if st["max_mV"] > 3050:
        print("  ¡AVISO! lectura cerca del tope del ADC (~3.1 V)")


def print_reply(lines):
    for ln in lines:
        f = ln.split(",")
        if f[0] == "POS":
            print(f"  posición = {float(f[1]):.3f} cm")
        elif f[0] == "INFO":
            print("  " + "  ".join(f"{k}={v}" for k, v in zip(INFO_KEYS, f[1:])))


def main():
    ap = argparse.ArgumentParser(description="Calibración nivel<->voltaje con banco de paso a paso (manual)")
    ap.add_argument("--port", help="Puerto serie (COM5, /dev/ttyUSB0...). Autodetecta si se omite.")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--csv", help="CSV de resumen (def. datos/calib_<fecha>.csv)")
    ap.add_argument("--grado", type=int, default=1, help="grado del ajuste en el visor y en fit")
    ap.add_argument("--sin-visor", action="store_true", help="no abrir plot_calibracion.py")
    args = ap.parse_args()

    if args.csv:
        summary_path = Path(args.csv)
    else:
        (HERE / "datos").mkdir(exist_ok=True)
        summary_path = HERE / "datos" / f"calib_{datetime.now():%Y%m%d_%H%M%S}.csv"
    raw_path = summary_path.with_name(summary_path.stem + "_crudo" + summary_path.suffix)

    port = choose_port(args.port)
    print(f"Conectando a {port} @ {args.baud}...")
    bench = Bench(port, args.baud)
    viewer = None if args.sin_visor else open_viewer(summary_path, args.grado)

    print("Comandos" + BANCO_HELP)
    print(f"Guardando en: {summary_path}  y  {raw_path.name}\n")

    try:
        while True:
            try:
                text = input("> ").strip()
            except EOFError:
                break
            if not text:
                continue
            norm = re.sub(r"[\s,]+", " ", text).strip()
            low = norm.lower()
            head, _, rest = low.partition(" ")

            try:
                if low in ("q", "quit", "exit"):
                    break
                elif low in ("h", "help", "?"):
                    print("Comandos" + BANCO_HELP)
                elif low == "list":
                    cmd_list(summary_path)
                elif low == "undo":
                    cmd_undo(summary_path, raw_path)
                elif head == "fit":
                    deg = int(rest) if rest else args.grado
                    if not read_rows(summary_path):
                        print("Aún no hay mediciones.")
                    else:
                        cmd_fit(summary_path, deg)
                elif low == "visor":
                    if viewer is not None and viewer.poll() is None:
                        print("  El visor ya está abierto.")
                    else:
                        viewer = open_viewer(summary_path, args.grado)
                elif head == "live":
                    bench.live(float(rest) if rest else 5.0)
                elif head == "raw" and rest:
                    bench.send(norm.split(" ", 1)[1])
                    bench.drain(1.0, show=False)
                elif (m := CMDS_BURST.match(low)):
                    do_burst(bench, f"{m.group(1)},{m.group(2)}", summary_path, raw_path)
                elif low == "s":
                    do_burst(bench, "s", summary_path, raw_path)
                elif head in CMDS_SIMPLE and re.match(CMDS_SIMPLE[head][0], rest):
                    cmd = head + ("," + rest.replace(" ", ",") if rest else "")
                    print_reply(bench.transact(cmd, CMDS_SIMPLE[head][1]))
                else:
                    print("Comando no reconocido (h = ayuda).")
            except BenchError as e:
                print(f"  Error: {e}")
            except ValueError:
                print("  Argumento no válido (h = ayuda).")
            except KeyboardInterrupt:
                print("\n  Interrumpido. (El ESP32 termina el movimiento/ráfaga en curso.)")
                time.sleep(0.5)
                bench.ser.reset_input_buffer()
    except KeyboardInterrupt:
        pass
    finally:
        bench.close()
        print("\nPuerto cerrado.")


if __name__ == "__main__":
    main()
