#!/usr/bin/env python3
"""
Gráfica en vivo de la calibración voltaje -> nivel (cm).

Se ejecuta en otra terminal mientras calibracion.py está midiendo: vigila los CSV
y redibuja cada vez que cambian.

Uso:
    pip install matplotlib numpy
    python plot_calibracion.py                         # vigila el CSV más reciente de data/pruebas/
    python plot_calibracion.py --csv otro.csv
    python plot_calibracion.py ../data/pepe/calibracion_upWards.csv ../data/pepe/calibracion_downWards.csv
    python plot_calibracion.py --grado 2 --once        # sin modo en vivo

Paneles:
    izquierda: nivel_cm vs V medio (barras = desv. est.) + ajuste polinómico por archivo
    derecha:   las 100 muestras crudas de la última medición (+ media y ±1σ)
"""

import argparse
import csv
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation


def read_rows(path):
    if not path.exists() or path.stat().st_size == 0:
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def raw_path_for(summary):
    """calibracion.csv -> calibracion_crudo.csv;  calibracion_up.csv -> calibracion_crudo_up.csv también."""
    candidates = [summary.with_name(summary.stem + "_crudo" + summary.suffix)]
    if "_" in summary.stem:
        head, tail = summary.stem.split("_", 1)
        candidates.append(summary.with_name(f"{head}_crudo_{tail}{summary.suffix}"))
    return next((c for c in candidates if c.exists()), candidates[0])


def latest_summary():
    """CSV de resumen más reciente en data/pruebas/ (ignora los *_crudo*)."""
    pruebas = Path(__file__).resolve().parent.parent / "data" / "pruebas"
    cands = [p for p in pruebas.glob("calibracion*.csv") if "crudo" not in p.stem]
    if not cands:
        sys.exit(f"No hay CSV de calibración en {pruebas}; usa --csv o pasa archivos.")
    return max(cands, key=lambda p: p.stat().st_mtime)


def mtime(p):
    try:
        return p.stat().st_mtime_ns
    except FileNotFoundError:
        return None


def main():
    ap = argparse.ArgumentParser(description="Gráfica en vivo de la calibración")
    ap.add_argument("files", nargs="*", help="CSV(s) de resumen a graficar")
    ap.add_argument("--csv", help="CSV de resumen si no se dan archivos (por defecto, el más reciente de data/pruebas/)")
    ap.add_argument("--grado", type=int, default=1, help="grado del ajuste polinómico (1 por defecto)")
    ap.add_argument("--intervalo", type=float, default=1.0, help="segundos entre comprobaciones")
    ap.add_argument("--once", action="store_true", help="dibujar una vez y no vigilar cambios")
    args = ap.parse_args()

    summaries = [Path(f) for f in (args.files or [args.csv or latest_summary()])]
    raws = [raw_path_for(s) for s in summaries]
    watched = summaries + raws

    fig, (ax_cal, ax_raw) = plt.subplots(1, 2, figsize=(13, 5.5))
    fig.canvas.manager.set_window_title("Calibración nivel vs voltaje")
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    last_mtimes = [object()]  # fuerza el primer dibujo

    def draw():
        ax_cal.clear()
        ax_raw.clear()

        # --- Panel izquierdo: curva de calibración ---
        fit_lines = []
        for k, s in enumerate(summaries):
            rows = read_rows(s)
            if not rows:
                continue
            c = colors[k % len(colors)]
            v = np.array([float(r["mean_V"]) for r in rows])
            sv = np.array([float(r["std_V"]) for r in rows])
            y = np.array([float(r["nivel_cm"]) for r in rows])
            ax_cal.errorbar(v, y, xerr=sv, fmt="o", ms=5, capsize=3, color=c,
                            label=f"{s.name} (n={len(rows)})")
            if len(set(y)) > args.grado:
                coefs = np.polyfit(v, y, args.grado)
                res = y - np.polyval(coefs, v)
                rmse = np.sqrt(np.mean(res ** 2))
                vv = np.linspace(v.min(), v.max(), 200)
                ax_cal.plot(vv, np.polyval(coefs, vv), "-", color=c, alpha=0.7)
                if args.grado == 1:
                    eq = f"nivel = {coefs[0]:.3f}·V {'-' if coefs[1] < 0 else '+'} {abs(coefs[1]):.3f}"
                else:
                    eq = "coefs = [" + ", ".join(f"{x:.4g}" for x in coefs) + "]"
                fit_lines.append((c, f"{s.stem}: {eq}   RMSE={rmse:.3f} cm"))
            # resalta la última medición
            ax_cal.plot(v[-1], y[-1], "o", ms=12, mfc="none", mec=c, mew=2)

        for i, (c, txt) in enumerate(fit_lines):
            ax_cal.text(0.02, 0.02 + 0.06 * i, txt, transform=ax_cal.transAxes,
                        color=c, fontsize=9, family="monospace",
                        bbox=dict(fc="white", ec="none", alpha=0.8))
        ax_cal.set_xlabel("Voltaje medio (V)")
        ax_cal.set_ylabel("Nivel (cm)")
        ax_cal.set_title(f"Calibración (ajuste grado {args.grado})")
        ax_cal.grid(True, alpha=0.3)
        if ax_cal.has_data():
            ax_cal.legend(loc="best", fontsize=9)
        else:
            ax_cal.text(0.5, 0.5, "Esperando mediciones…", ha="center", va="center",
                        transform=ax_cal.transAxes, color="gray")

        # --- Panel derecho: muestras crudas de la última medición ---
        latest = None  # (timestamp, nivel, [mV], color, nombre)
        for k, r in enumerate(raws):
            rows = read_rows(r)
            if not rows:
                continue
            ts = rows[-1]["timestamp"]
            if latest is None or ts > latest[0]:
                mv = [int(x["mV"]) for x in rows if x["timestamp"] == ts]
                latest = (ts, rows[-1]["nivel_cm"], mv, colors[k % len(colors)], r.name)

        if latest:
            ts, lvl, mv, c, name = latest
            a = np.asarray(mv, dtype=float)
            m, sd = a.mean(), a.std(ddof=1) if a.size > 1 else 0.0
            ax_raw.plot(np.arange(a.size), a, ".-", color=c, lw=0.8, ms=4)
            ax_raw.axhline(m, color="k", lw=1, label=f"media {m:.1f} mV")
            ax_raw.axhspan(m - sd, m + sd, color=c, alpha=0.15, label=f"±1σ = {sd:.2f} mV")
            ax_raw.set_title(f"Última medición: nivel {lvl} cm  ({ts.replace('T', ' ')})", fontsize=10)
            ax_raw.legend(loc="upper right", fontsize=9)
            ax_raw.text(0.02, 0.02, name, transform=ax_raw.transAxes, fontsize=8, color="gray")
        else:
            ax_raw.text(0.5, 0.5, "Sin muestras crudas aún", ha="center", va="center",
                        transform=ax_raw.transAxes, color="gray")
        ax_raw.set_xlabel("Índice de muestra (10 ms)")
        ax_raw.set_ylabel("mV")
        ax_raw.grid(True, alpha=0.3)

        fig.tight_layout()

    def update(_frame):
        current = [mtime(p) for p in watched]
        if current != last_mtimes[0]:
            last_mtimes[0] = current
            try:
                draw()
            except (ValueError, KeyError) as e:
                # el CSV puede estar a medio escribir; se reintenta en la siguiente vuelta
                print(f"Aviso: no se pudo leer ({e}); reintentando…")
                last_mtimes[0] = None
        return []

    if args.once:
        update(None)
    else:
        print("Vigilando: " + ", ".join(str(p) for p in watched) + "   (cierra la ventana para salir)")
        _anim = FuncAnimation(fig, update, interval=int(args.intervalo * 1000),
                              cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()
