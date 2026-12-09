"""
Lab 2 MYOKI - Error de la aproximación T(φ,θ) ≈ I

Cinemática de Euler (secuencia ZYX):
    η̇ = T(φ,θ) · ω_b ,  η = [φ, θ, ψ],  ω_b = [p, q, r] (giroscopio)

    T = [[1, sφ·tθ,  cφ·tθ],
         [0, cφ,     -sφ  ],
         [0, sφ/cθ,  cφ/cθ]]

Aproximación simplificada: T ≈ I  →  η̇ ≈ ω_b

Errores reportados (η̇_real = T·ω, η̇_aprox = ω):
    e_rel   = ‖(T − I)·ω‖ / ‖T·ω‖                  (error relativo vectorial)
    e_i     = |((T − I)·ω)_i| / |(T·ω)_i|          (por componente φ̇, θ̇, ψ̇)

ω representativo: ω_b = [1, 1, 1] rad/s (rota igual en los tres ejes, ≈ 99 °/s
por eje). El error relativo NO depende de |ω| (es lineal), solo de su dirección,
por eso además se barre ω sobre todas las direcciones de la esfera unitaria y se
reportan el promedio y el peor caso.

Uso:  python error_T_identidad.py         (requiere numpy y matplotlib)
      python error_T_identidad.py --ver   (además abre las ventanas; la 3D se puede rotar con el mouse)
Salida: fig1_tasas_euler_real_vs_aprox.(png|pdf), fig2_error_vs_angulo.(png|pdf),
        fig3_vectores_3d.(png|pdf)
"""
import os
import sys
import numpy as np
import matplotlib.pyplot as plt

OUT = os.path.dirname(os.path.abspath(__file__))
ANGULOS = [10, 30]                         # φ = θ en grados
OMEGA = np.array([1.0, 1.0, 1.0])          # rad/s, ω representativo

# --- estilo apto para informe -------------------------------------------
AZUL, NARANJA, AQUA, GRIS = "#257de0", "#f47230", "#00b894", "#666666"
plt.rcParams.update({
    "font.size": 11, "axes.titlesize": 12, "axes.labelsize": 11,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.edgecolor": GRIS, "axes.labelcolor": "#191919",
    "xtick.color": GRIS, "ytick.color": GRIS,
    "axes.grid": True, "grid.color": "#e5e5e5", "grid.linewidth": 0.8,
    "axes.axisbelow": True, "legend.frameon": False,
    "savefig.dpi": 300, "savefig.bbox": "tight",
})


def T(phi, theta):
    """Matriz de tasas de Euler ZYX (ángulos en rad)."""
    sp, cp = np.sin(phi), np.cos(phi)
    tt, ct = np.tan(theta), np.cos(theta)
    return np.array([[1.0, sp * tt, cp * tt],
                     [0.0, cp, -sp],
                     [0.0, sp / ct, cp / ct]])


def error_rel(Tm, w):
    """‖(T−I)ω‖/‖Tω‖ para uno o varios ω (columnas)."""
    real = Tm @ w
    return np.linalg.norm(real - w, axis=0) / np.linalg.norm(real, axis=0)


def direcciones_esfera(n=20000):
    """n direcciones casi uniformes sobre la esfera unitaria (Fibonacci)."""
    k = np.arange(n) + 0.5
    z = 1 - 2 * k / n
    r = np.sqrt(1 - z**2)
    a = np.pi * (1 + 5**0.5) * k
    return np.vstack([r * np.cos(a), r * np.sin(a), z])


DIRS = direcciones_esfera()

# --- tabla de resultados en consola --------------------------------------
print(f"ω representativo = {OMEGA} rad/s\n")
for ang in ANGULOS:
    Tm = T(np.radians(ang), np.radians(ang))
    real, aprox = Tm @ OMEGA, OMEGA
    e_comp = np.abs(real - aprox) / np.abs(real)
    e_dirs = error_rel(Tm, DIRS)
    print(f"φ = θ = {ang}°")
    print(f"  η̇ real  (T·ω) = [{real[0]:.3f}, {real[1]:.3f}, {real[2]:.3f}] rad/s")
    print(f"  η̇ aprox (ω)   = [{aprox[0]:.3f}, {aprox[1]:.3f}, {aprox[2]:.3f}] rad/s")
    print(f"  error por componente: φ̇ {100*e_comp[0]:.1f} %, "
          f"θ̇ {100*e_comp[1]:.1f} %, ψ̇ {100*e_comp[2]:.1f} %")
    print(f"  error vectorial (ω repr.): {100*error_rel(Tm, OMEGA[:, None])[0]:.1f} %")
    print(f"  barrido de direcciones: promedio {100*e_dirs.mean():.1f} %, "
          f"peor caso {100*e_dirs.max():.1f} %\n")

# --- Figura 1: componentes real vs aproximado ----------------------------
fig, axes = plt.subplots(1, 2, figsize=(10, 4.2), sharey=True)
etiquetas = [r"$\dot\phi$", r"$\dot\theta$", r"$\dot\psi$"]
x = np.arange(3)
ancho = 0.36
for ax, ang in zip(axes, ANGULOS):
    Tm = T(np.radians(ang), np.radians(ang))
    real, aprox = Tm @ OMEGA, OMEGA
    ax.bar(x - ancho / 2 - 0.01, real, ancho, color=AZUL,
           label=r"Real: $\dot\eta = T(\phi,\theta)\,\omega_b$")
    ax.bar(x + ancho / 2 + 0.01, aprox, ancho, color=NARANJA,
           label=r"Aproximado: $\dot\eta \approx \omega_b$ ($T \approx I$)")
    for i in range(3):
        e = 100 * abs(real[i] - aprox[i]) / abs(real[i])
        tope = max(real[i], aprox[i])
        ax.text(x[i], tope + 0.04, f"error {e:.1f} %", ha="center",
                va="bottom", fontsize=10, color="#191919")
    ev = 100 * error_rel(Tm, OMEGA[:, None])[0]
    ax.set_title(rf"$\phi = \theta = {ang}^\circ$   (error vectorial {ev:.1f} %)")
    ax.set_xticks(x, etiquetas, fontsize=13)
    ax.axhline(0, color=GRIS, lw=0.8)
axes[0].set_ylabel("Tasa de Euler [rad/s]")
axes[0].set_ylim(0, 1.0 + max(T(np.radians(30), np.radians(30)) @ OMEGA) * 0.75)
handles, labels = axes[0].get_legend_handles_labels()
fig.legend(handles, labels, loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.06))
fig.text(0.5, -0.03, r"$\omega_b = [1,\ 1,\ 1]^T$ rad/s", ha="center",
         color=GRIS, fontsize=10)
fig.tight_layout()
for ext in ("png", "pdf"):
    fig.savefig(os.path.join(OUT, f"fig1_tasas_euler_real_vs_aprox.{ext}"))

# --- Figura 2: error relativo vs ángulo ----------------------------------
angs = np.linspace(0, 45, 181)
e_rep, e_med, e_max = [], [], []
for a in angs:
    Tm = T(np.radians(a), np.radians(a))
    e_rep.append(error_rel(Tm, OMEGA[:, None])[0])
    ed = error_rel(Tm, DIRS)
    e_med.append(ed.mean())
    e_max.append(ed.max())
e_rep, e_med, e_max = (100 * np.array(v) for v in (e_rep, e_med, e_max))

fig, ax = plt.subplots(figsize=(7.5, 4.5))
ax.plot(angs, e_max, color=NARANJA, lw=2, label="Peor dirección de $\\omega_b$")
ax.plot(angs, e_rep, color=AZUL, lw=2, label=r"$\omega_b = [1,1,1]^T$")
ax.plot(angs, e_med, color=AQUA, lw=2, label="Promedio sobre todas las direcciones")
for ang in ANGULOS:
    i = np.argmin(abs(angs - ang))
    ax.axvline(ang, color=GRIS, lw=0.8, ls="--")
    # se rotulan peor caso (arriba) y promedio (abajo); ω=[1,1,1] queda casi
    # encima del promedio, su valor sale en la Figura 1 y en consola
    for serie, col, dy, va in ((e_max, NARANJA, 8, "bottom"),
                               (e_med, AQUA, -10, "top")):
        ax.plot(ang, serie[i], "o", ms=7, color=col, mec="white", mew=1.5)
        ax.annotate(f"{serie[i]:.1f} %", (ang, serie[i]), xytext=(-6, dy),
                    textcoords="offset points", fontsize=9, color="#191919",
                    ha="right", va=va)
ax.set_xlabel(r"Ángulo $\phi = \theta$ [°]")
ax.set_ylabel(r"Error relativo $\|(T-I)\,\omega_b\| \,/\, \|T\,\omega_b\|$ [%]")
ax.set_title(r"Error de la aproximación $T(\phi,\theta) \approx I$")
ax.set_xlim(0, 45)
ax.set_ylim(0, None)
ax.legend(loc="upper left")
fig.tight_layout()
for ext in ("png", "pdf"):
    fig.savefig(os.path.join(OUT, f"fig2_error_vs_angulo.{ext}"))

# --- Figura 3: vectores en 3D (real vs aproximado) -----------------------
def flecha(ax, v, color, label, lw=2.5, ls="-"):
    ax.quiver(0, 0, 0, *v, color=color, lw=lw, ls=ls,
              arrow_length_ratio=0.08, label=label)

fig = plt.figure(figsize=(11, 5.4))
lim = 1.9
for k, ang in enumerate(ANGULOS):
    ax = fig.add_subplot(1, 2, k + 1, projection="3d")
    Tm = T(np.radians(ang), np.radians(ang))
    real, aprox = Tm @ OMEGA, OMEGA
    flecha(ax, real, AZUL, r"Real: $\dot\eta = T\,\omega_b$")
    flecha(ax, aprox, NARANJA, r"Aproximado: $\dot\eta \approx \omega_b$")
    # vector error (de la punta aproximada a la real)
    ax.plot(*np.c_[aprox, real], color=GRIS, ls="--", lw=1.5,
            label=r"Error $(T-I)\,\omega_b$")
    # sombras sobre el plano φ̇–θ̇ para ver la profundidad
    for v, c in ((real, AZUL), (aprox, NARANJA)):
        ax.plot([0, v[0]], [0, v[1]], [0, 0], color=c, lw=1, alpha=0.35)
        ax.plot([v[0], v[0]], [v[1], v[1]], [0, v[2]], color=c, lw=0.8,
                ls=":", alpha=0.6)
        ax.scatter(*v, color=c, s=25, depthshade=False)
    cosang = real @ aprox / (np.linalg.norm(real) * np.linalg.norm(aprox))
    desv = np.degrees(np.arccos(np.clip(cosang, -1, 1)))
    ev = 100 * error_rel(Tm, OMEGA[:, None])[0]
    ax.set_title(rf"$\phi = \theta = {ang}^\circ$" "\n"
                 rf"$\|T\omega\|$ = {np.linalg.norm(real):.2f},  "
                 rf"$\|\omega\|$ = {np.linalg.norm(aprox):.2f} rad/s" "\n"
                 f"desviación angular {desv:.1f}°,  error relativo {ev:.1f} %",
                 fontsize=10.5)
    ax.set_xlim(0, lim); ax.set_ylim(0, lim); ax.set_zlim(0, lim)
    ax.set_xlabel(r"$\dot\phi$ [rad/s]"); ax.set_ylabel(r"$\dot\theta$ [rad/s]")
    ax.set_zlabel(r"$\dot\psi$ [rad/s]")
    # vista casi perpendicular al plano que contiene ambos vectores (normal
    # n = ω × Tω), girada un poco para conservar la sensación de profundidad
    n = np.cross(aprox, real); n /= np.linalg.norm(n); n = n if n[2] >= 0 else -n
    ax.view_init(elev=np.degrees(np.arcsin(n[2])) - 12,
                 azim=np.degrees(np.arctan2(n[1], n[0])) + 22)
    ax.set_box_aspect((1, 1, 1))
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.pane.set_facecolor("white"); a.pane.set_edgecolor("#e5e5e5")
handles, labels = ax.get_legend_handles_labels()
fig.legend(handles, labels, loc="upper center", ncol=3, bbox_to_anchor=(0.5, 1.02))
fig.text(0.5, 0.01, r"$\omega_b = [1,\ 1,\ 1]^T$ rad/s", ha="center",
         color=GRIS, fontsize=10)
fig.subplots_adjust(left=0.02, right=0.96, top=0.82, bottom=0.05, wspace=0.12)
for ext in ("png", "pdf"):
    fig.savefig(os.path.join(OUT, f"fig3_vectores_3d.{ext}"))

print("Figuras guardadas en", OUT)
if "--ver" in sys.argv:
    plt.show()
