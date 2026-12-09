#!/usr/bin/env python3
"""
sintonizar.py — Sliders para cambiar Q y R del filtro de Kalman EN VIVO,
sin volver a cargar el firmware.

    Q = diag(q_η, q_η, q_ψ, q_b, q_b, q_b)      R = diag(r_φ, r_θ, r_ψ)

Cada slider se mueve en escala logarítmica (las varianzas cambian en órdenes de
magnitud). Al moverlo se envía a la ESP32, a través del puente, un comando de
texto "Q <q_eta> <q_b> <q_psi>" o "R <r_phi> <r_theta> <r_psi>". La ESP32 responde con los
valores que quedó usando, y se muestran abajo como "ESP32:".

    python sintonizar.py        (con el puente o el simulador corriendo)

Los sliders arrancan en los valores del firmware (myoki_imu_kf.ino). Mire el
efecto en ver_angulos.py y ver_PK.py. Los cambios se pierden al reiniciar la
ESP32: cuando encuentre buenos valores, cópielos en el firmware.

Guía rápida:
  - q_η más grande  → confía menos en el giróscopo: sigue más al acelerómetro.
  - r más grande    → confía menos en el acelerómetro: más suave, más lento.
  - Lo que importa es la relación q_η / r, no cada valor por separado.
  - q_ψ más grande  → el yaw sigue más al magnetómetro; compensa el error del
    modelo T ≈ I al girar con la placa inclinada (más ruido en ψ).
  - q_b más grande  → el sesgo estimado se adapta más rápido (y es más ruidoso).
  - r_ψ más grande  → el yaw sigue menos al magnetómetro (más inmune a
    perturbaciones magnéticas, pero corrige la deriva más despacio).
"""
import argparse
import math
import threading

import matplotlib.pyplot as plt
import zmq
from matplotlib.widgets import Button, Slider

from myoki import firmware, red

# Valores de diseño: los que tiene el firmware
_fw = firmware.leer()
DISENO = dict(q_eta=_fw["Q_ETA"], q_psi=_fw.get("Q_PSI", _fw["Q_ETA"]), q_b=_fw["Q_B"], r_phi=_fw["R_PHI"],
              r_theta=_fw["R_THETA"], r_psi=_fw["R_PSI"])
# (nombre, etiqueta, log10 mínimo, log10 máximo)
SLIDERS = [
    ("q_eta",   r"$q_\eta$ [rad²]",        -14, -4),
    ("q_psi",   r"$q_\psi$ [rad²]",        -14, -4),
    ("q_b",     r"$q_b$ [(rad/s)²]",       -18, -8),
    ("r_phi",   r"$r_\phi$ [rad²]",         -8, -1),
    ("r_theta", r"$r_\theta$ [rad²]",       -8, -1),
    ("r_psi",   r"$r_\psi$ [rad²]",         -8, -1),
]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost", help="IP del PC donde corre el puente")
    args = ap.parse_args()

    push = red.comandos(args.host)

    def enviar(texto):
        try:
            push.send_string(texto, zmq.NOBLOCK)
        except zmq.Again:
            print("[sintonizador] el puente no responde; ¿está corriendo?")

    # --- respuesta de la ESP32 (tópico cfg/kf) -------------------------------
    confirmado = {"txt": "ESP32: (esperando respuesta)"}

    def escuchar():
        sub = red.suscriptor(args.host, ("cfg/kf",))
        while True:
            _, c = red.recibir(sub)
            confirmado["txt"] = ("ESP32:  " + "   ".join(
                f"{k}={c[k]:.2e}" for k in ("q_eta", "q_psi", "q_b", "r_phi", "r_theta", "r_psi") if k in c))

    threading.Thread(target=escuchar, daemon=True).start()

    # --- ventana -------------------------------------------------------------
    fig = plt.figure(figsize=(8.5, 5.4))
    fig.suptitle("Sintonización de Q y R en vivo")
    sliders = {}
    for i, (nombre, etiqueta, lo, hi) in enumerate(SLIDERS):
        eje = fig.add_axes([0.20, 0.84 - 0.095 * i, 0.55, 0.045])
        s = Slider(eje, etiqueta, lo, hi, valinit=math.log10(DISENO[nombre]))
        s.valtext.set_text(f"{DISENO[nombre]:.2e}")
        sliders[nombre] = s

    texto = fig.text(0.02, 0.20, confirmado["txt"], fontsize=9, family="monospace")

    def valor(nombre):
        return 10 ** sliders[nombre].val

    # Al arrastrar un slider se generan muchos eventos: se marca el grupo como
    # pendiente y un temporizador envía como mucho 10 comandos por segundo.
    pendiente = set()

    def al_mover(nombre):
        def cb(_):
            sliders[nombre].valtext.set_text(f"{valor(nombre):.2e}")
            pendiente.add("Q" if nombre.startswith("q") else "R")
        return cb

    for nombre in sliders:
        sliders[nombre].on_changed(al_mover(nombre))

    def tic():
        if "Q" in pendiente:
            enviar(f"Q {valor('q_eta'):.4e} {valor('q_b'):.4e} {valor('q_psi'):.4e}")
        if "R" in pendiente:
            enviar(f"R {valor('r_phi'):.4e} {valor('r_theta'):.4e} {valor('r_psi'):.4e}")
        pendiente.clear()
        if texto.get_text() != confirmado["txt"]:
            texto.set_text(confirmado["txt"])
            fig.canvas.draw_idle()

    timer = fig.canvas.new_timer(interval=100)
    timer.add_callback(tic)
    timer.start()

    # --- botones -------------------------------------------------------------
    b_diseno = Button(fig.add_axes([0.20, 0.05, 0.25, 0.08]), "Valores del firmware")
    b_leer = Button(fig.add_axes([0.50, 0.05, 0.25, 0.08]), "Consultar ESP32")

    def restablecer(_):
        for nombre, s in sliders.items():
            s.set_val(math.log10(DISENO[nombre]))   # dispara al_mover → se envía

    b_diseno.on_clicked(restablecer)
    b_leer.on_clicked(lambda _: enviar("?"))

    enviar("?")   # mostrar desde el inicio lo que tiene la ESP32
    plt.show()


if __name__ == "__main__":
    main()
