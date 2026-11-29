#!/usr/bin/env python3
"""
Análisis de características estáticas del sensor de nivel (datasheet).

Usa los CSV de subida y bajada generados por calibracion.py (en data/final/):
    calibracion_Up.csv   / calibracion_crudo_Up.csv
    calibracion_Down.csv / calibracion_crudo_Down.csv

Calcula: FSI, FSO, sensibilidad, no linealidad, histéresis, precisión,
exactitud, repetibilidad (estimada) y resolución. Genera figuras en resultados/figuras/
(PDF para LaTeX + PNG) y un resumen en resultados/resultados.md.

Uso:
    python analisis_datasheet.py
    python analisis_datasheet.py --up otro_up.csv --down otro_down.csv --out figs
"""

import argparse
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import MultipleLocator

# ---- Estilo (paleta validada para daltonismo: azul / naranja) ----
C_UP, C_DOWN, C_FIT = "#2a78d6", "#eb6834", "#52514e"
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
ADC_LSB_MV = 3100 / 4095          # ESP32, 12 bits, atenuación 11 dB (~0.76 mV)

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10,
    "axes.edgecolor": GRID, "axes.labelcolor": INK2, "axes.titlecolor": INK,
    "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlelocation": "left",
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "xtick.color": INK2, "ytick.color": INK2, "xtick.major.size": 0, "ytick.major.size": 0,
    "legend.frameon": False, "legend.fontsize": 9,
    "lines.linewidth": 2, "lines.solid_capstyle": "round",
    "figure.dpi": 110, "savefig.dpi": 200, "savefig.bbox": "tight",
    "figure.facecolor": "white", "axes.facecolor": "white",
})
MK = dict(marker="o", ms=6, mec="white", mew=1.5)   # marcador con anillo blanco


def load(summary, raw):
    rows = list(csv.DictReader(open(summary, encoding="utf-8")))
    d = {float(r["nivel_cm"]): (float(r["mean_mV"]), float(r["std_mV"]), r["timestamp"]) for r in rows}
    raws = {}
    if Path(raw).exists():
        ts2lvl = {v[2]: k for k, v in d.items()}
        for r in csv.DictReader(open(raw, encoding="utf-8")):
            if r["timestamp"] in ts2lvl:
                raws.setdefault(ts2lvl[r["timestamp"]], []).append(int(r["mV"]))
    return d, raws


def save(fig, out, name):
    for ext in ("pdf", "png"):
        fig.savefig(out / f"{name}.{ext}")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--up", default=str(ROOT / "data" / "final" / "calibracion_Up.csv"))
    ap.add_argument("--down", default=str(ROOT / "data" / "final" / "calibracion_Down.csv"))
    ap.add_argument("--out", default=str(ROOT / "resultados" / "figuras"))
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    def crudo(p):
        p = Path(p)
        return p.with_name(p.name.replace("calibracion_", "calibracion_crudo_", 1))

    up, raw_up = load(a.up, crudo(a.up))
    dn, raw_dn = load(a.down, crudo(a.down))

    h_up = np.array(sorted(up)); v_up = np.array([up[h][0] for h in h_up]); s_up = np.array([up[h][1] for h in h_up])
    h_dn = np.array(sorted(dn)); v_dn = np.array([dn[h][0] for h in h_dn]); s_dn = np.array([dn[h][1] for h in h_dn])
    common = np.array(sorted(set(h_up) & set(h_dn)))

    # ---- Ajuste lineal V = m·h + b con todos los puntos (subida + bajada) ----
    h_all = np.r_[h_up, h_dn]; v_all = np.r_[v_up, v_dn]
    m, b = np.polyfit(h_all, v_all, 1)
    r2 = 1 - np.sum((v_all - (m * h_all + b)) ** 2) / np.sum((v_all - v_all.mean()) ** 2)
    S = abs(m)                                         # mV/cm

    # ---- FSI / FSO ----
    fsi_lo, fsi_hi = h_all.min(), h_all.max(); FSI = fsi_hi - fsi_lo
    FSO = S * FSI                                      # mV, sobre la recta de calibración
    fso_meas = v_all.max() - v_all.min()               # mV, medido (extremos)

    # ---- No linealidad ----
    nl = v_all - (m * h_all + b)
    NL = np.abs(nl).max()

    # ---- Histéresis ----
    hyst = np.array([up[h][0] - dn[h][0] for h in common])
    i_h = np.argmax(np.abs(hyst)); H = abs(hyst[i_h])

    # ---- Precisión (dispersión de las 100 lecturas en un mismo nivel) ----
    s_all = np.r_[s_up, s_dn]
    sigma = np.sqrt(np.mean(s_all ** 2))               # σ típica (RMS de las σ)
    sigma_max = s_all.max()
    sigma_mean100 = sigma / np.sqrt(100)               # σ de la media de 100 muestras

    # ---- Exactitud: error del nivel estimado con la recta vs nivel real ----
    est = lambda v: (v - b) / m
    e_up = est(v_up) - h_up; e_dn = est(v_dn) - h_dn
    e_all = np.r_[e_up, e_dn]; E = np.abs(e_all).max()
    # Comparación: curva cúbica V = p(h), invertida numéricamente
    p3 = np.polyfit(h_all, v_all, 3)
    hg = np.linspace(fsi_lo, fsi_hi, 3001); vg = np.polyval(p3, hg)
    inv3 = lambda v: hg[np.abs(vg[None, :] - np.atleast_1d(v)[:, None]).argmin(axis=1)]
    E3 = np.abs(np.r_[inv3(v_up) - h_up, inv3(v_dn) - h_dn]).max()

    # ---- Repetibilidad (estimada: solo hay un ciclo por dirección) ----
    rep_2s = 2 * sigma                                 # ±2σ de lecturas repetidas en el mismo punto

    # ---- Resolución ----
    res_adc = ADC_LSB_MV / S                           # cm, límite por cuantización
    res_1 = 2 * sigma / S                              # cm, una lectura (±σ no solapan)
    res_100 = 2 * sigma_mean100 / S                    # cm, promediando 100 lecturas
    steps = np.r_[np.diff(v_up), np.diff(v_dn)]        # cambio por cada cm (h creciente)
    nonmono = [f"subida {h_up[i]:.0f}→{h_up[i + 1]:.0f} cm" for i, d in enumerate(np.diff(v_up)) if d >= 0] + \
              [f"bajada {h_dn[i]:.0f}→{h_dn[i + 1]:.0f} cm" for i, d in enumerate(np.diff(v_dn)) if d >= 0]

    pct = lambda x: 100 * x / FSO
    # =============================== FIGURAS ===============================
    # 1) Curva de calibración
    fig, ax = plt.subplots(figsize=(7, 4.4))
    hh = np.linspace(fsi_lo, fsi_hi, 2)
    ax.plot(hh, m * hh + b, color=C_FIT, lw=1.2, ls=(0, (4, 3)), zorder=1,
            label=f"Ajuste lineal  V = {m:.2f}·h + {b:.0f} mV  (R² = {r2:.4f})")
    ax.fill_between(h_up, v_up - s_up, v_up + s_up, color=C_UP, alpha=0.12, lw=0)
    ax.fill_between(h_dn, v_dn - s_dn, v_dn + s_dn, color=C_DOWN, alpha=0.12, lw=0)
    ax.plot(h_up, v_up, color=C_UP, label="Subida (llenado)", **MK)
    ax.plot(h_dn, v_dn, color=C_DOWN, label="Bajada (vaciado)", **{**MK, "marker": "s"})
    ax.set(xlabel="Nivel de agua h (cm)", ylabel="Voltaje de salida (mV)",
           title="Curva de calibración: subida vs bajada")
    ax.text(0.99, 0.97, "Bandas: ±1σ de las 100 lecturas por nivel", transform=ax.transAxes,
            fontsize=8.5, color=INK2, ha="right", va="top")
    ax.xaxis.set_major_locator(MultipleLocator(1))
    ax.legend(loc="lower left")
    save(fig, out, "1_calibracion")

    # 2) Histéresis por nivel
    fig, ax = plt.subplots(figsize=(7, 3.6))
    cols = [C_UP if x >= 0 else C_DOWN for x in hyst]
    ax.bar(common, hyst, width=0.55, color=cols, zorder=2)
    ax.axhline(0, color=INK2, lw=1)
    nd = 2 * np.sqrt(2) * sigma_mean100              # 95 % de la diferencia de dos medias de 100
    ax.axhspan(-nd, nd, color=INK2, alpha=0.10, lw=0, zorder=0)
    ax.text(common[-1] + 0.45, -nd, f"zona gris: ±{nd:.1f} mV, diferencia atribuible al ruido (95 %)",
            fontsize=8.5, color=INK2, va="top", ha="right")
    ax.set_xlim(common[0] - 0.6, common[-1] + 0.6)
    ax.annotate(f"máx {hyst[i_h]:+.1f} mV\n({pct(H):.1f} % FSO ≈ {H / S:.2f} cm)",
                (common[i_h], hyst[i_h]), xytext=(common[i_h] + 1.3, hyst[i_h] * 0.9),
                fontsize=9, color=INK, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
    ax.set(xlabel="Nivel de agua h (cm)", ylabel="V subida − V bajada (mV)",
           title="Histéresis por nivel")
    ax.xaxis.set_major_locator(MultipleLocator(1))
    save(fig, out, "2_histeresis")

    # 3) Error de nivel (exactitud) con la recta de calibración
    fig, ax = plt.subplots(figsize=(7, 3.8))
    band = sigma / S
    ax.axhspan(-band, band, color=INK2, alpha=0.08, lw=0)
    ax.text(fsi_lo + 4, band - 0.06, f"zona gris: ±1σ de una lectura (±{band:.2f} cm)", fontsize=8.5,
            color=INK2, va="top", ha="left")
    ax.axhline(0, color=INK2, lw=1)
    ax.plot(h_up, e_up, color=C_UP, label="Subida", **MK)
    ax.plot(h_dn, e_dn, color=C_DOWN, label="Bajada", **{**MK, "marker": "s"})
    k = np.argmax(np.abs(e_all)); hk = np.r_[h_up, h_dn][k]
    ax.annotate(f"error máx {e_all[k]:+.2f} cm", (hk, e_all[k]),
                xytext=(hk + 1.2, e_all[k]), fontsize=9, color=INK, va="center",
                arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
    ax.set(xlabel="Nivel real h (cm)", ylabel="Nivel estimado − real (cm)",
           title="Exactitud: error del nivel estimado con la recta")
    ax.xaxis.set_major_locator(MultipleLocator(1))
    ax.legend(loc="upper right", ncol=2)
    save(fig, out, "3_exactitud")

    # 4) Precisión: distribución de las 100 lecturas por nivel
    if raw_up and raw_dn:
        fig, ax = plt.subplots(figsize=(7.5, 4))
        w = 0.36
        for raws, off, c in ((raw_up, -0.2, C_UP), (raw_dn, 0.2, C_DOWN)):
            lv = sorted(raws)
            bp = ax.boxplot([raws[x] for x in lv], positions=np.array(lv) + off, widths=w,
                            patch_artist=True, showfliers=True, manage_ticks=False,
                            medianprops=dict(color="white", lw=1.5),
                            whiskerprops=dict(color=c, lw=1), capprops=dict(color=c, lw=1),
                            flierprops=dict(marker="o", ms=2.5, mfc=c, mec="none", alpha=0.6))
            for p in bp["boxes"]:
                p.set(facecolor=c, edgecolor=c)
        ax.plot([], [], "s", color=C_UP, label="Subida"); ax.plot([], [], "s", color=C_DOWN, label="Bajada")
        ax.set(xlabel="Nivel de agua h (cm)", ylabel="Lectura individual (mV)",
               title="Precisión: dispersión de las 100 lecturas por nivel")
        ax.xaxis.set_major_locator(MultipleLocator(1))
        ax.set_xlim(fsi_lo - 0.6, fsi_hi + 0.6)
        ax.legend(loc="lower left", ncol=2)
        save(fig, out, "4_precision")

    # 5) Sensibilidad local (no linealidad)
    fig, ax = plt.subplots(figsize=(7, 3.6))
    mid_up = (h_up[:-1] + h_up[1:]) / 2; sl_up = -np.diff(v_up) / np.diff(h_up)
    hd, vd = h_dn, v_dn
    mid_dn = (hd[:-1] + hd[1:]) / 2; sl_dn = -np.diff(vd) / np.diff(hd)
    ax.axhline(S, color=C_FIT, lw=1.2, ls=(0, (4, 3)))
    ax.text(fsi_lo, S, f"  promedio {S:.1f} mV/cm", fontsize=8.5, color=INK2, va="bottom")
    ax.axhline(0, color=INK2, lw=1)
    ax.plot(mid_up, sl_up, color=C_UP, label="Subida", **MK)
    ax.plot(mid_dn, sl_dn, color=C_DOWN, label="Bajada", **{**MK, "marker": "s"})
    ax.set(xlabel="Nivel de agua h (cm)", ylabel="|ΔV/Δh| (mV/cm)",
           title="Sensibilidad local entre niveles consecutivos")
    ax.xaxis.set_major_locator(MultipleLocator(1))
    ax.legend(loc="upper left", ncol=2)
    save(fig, out, "5_sensibilidad_local")

    # =============================== RESUMEN ===============================
    lines = [
        "# Características estáticas — análisis inicial", "",
        f"Datos: `{Path(a.up).name}` ({len(h_up)} niveles), `{Path(a.down).name}` ({len(h_dn)} niveles), 100 lecturas/nivel en 1 s.", "",
        "| Especificación | Valor | Cómo se calculó |", "|---|---|---|",
        f"| FSI | {fsi_lo:.0f} – {fsi_hi:.0f} cm ({FSI:.0f} cm) | Rango de nivel medido |",
        f"| FSO | {FSO:.0f} mV (recta) · {fso_meas:.0f} mV medido ({v_all.min():.0f}–{v_all.max():.0f} mV) | \\|m\\|·FSI sobre la recta; medido = máx − mín |",
        f"| Sensibilidad | {m:.2f} mV/cm (R² = {r2:.4f}) | Pendiente del ajuste lineal con subida + bajada |",
        f"| No linealidad | ±{NL:.1f} mV = {pct(NL):.1f} % FSO | Máx. desviación respecto a la recta |",
        f"| Histéresis | {H:.1f} mV = {pct(H):.1f} % FSO (≈ {H / S:.2f} cm) en h = {common[i_h]:.0f} cm | máx \\|V_sub − V_baj\\| al mismo nivel |",
        f"| Precisión | σ = {sigma:.1f} mV (máx {sigma_max:.1f}) → ±{sigma / S:.2f} cm (1σ), ±{2 * sigma / S:.2f} cm (2σ) | Desv. estándar de las 100 lecturas por nivel (RMS) |",
        f"| Exactitud | error máx {E:.2f} cm = {100 * E / FSI:.1f} % FSI | máx \\|h_estimado − h_real\\| usando la recta |",
        f"| Exactitud (curva cúbica) | error máx {E3:.2f} cm = {100 * E3 / FSI:.1f} % FSI | Igual, pero con V = p₃(h) invertida |",
        f"| Repetibilidad (estimada) | ±{rep_2s:.1f} mV = ±{rep_2s / S:.2f} cm ({pct(rep_2s):.1f} % FSO, 2σ) | Dispersión en el mismo punto; falta repetir ciclos |",
        f"| Resolución | ADC: {res_adc:.3f} cm · 1 lectura: {res_1:.2f} cm · media de 100: {res_100:.2f} cm | LSB/S; 2σ/S; 2σ/(√100·S) |",
        "",
        f"Tramos no monótonos (la salida no baja al subir el nivel): {', '.join(nonmono) or 'ninguno'}",
        f"Sensibilidad local entre niveles consecutivos: mín {(-steps).min():.1f} mV/cm, máx {(-steps).max():.1f} mV/cm",
    ]
    (out.parent / "resultados.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"\nFiguras en {out}/  (PDF + PNG)")


if __name__ == "__main__":
    main()
