#!/usr/bin/env python3
"""
puente.py — Lee las tramas de la ESP32 por UART y las publica en ZeroMQ.

    python puente.py            busca la ESP32 sola (CP210x, CH340, ...)
    python puente.py COM7       si hay varias placas y quiere otra

Publica en tcp://*:5556 los tópicos imu/raw, est/kf, est/gyro, est/acc,
est/mag, diag/kf y cfg/kf (ver myoki/protocolo.py). Recibe en tcp://*:5557 los
comandos de sintonizar.py y los reenvía a la ESP32.

Sólo este programa abre el puerto serie. Si se desconecta el cable, espera y
se vuelve a conectar solo.
"""
import argparse
import time

import serial
import zmq

from myoki import red
from myoki.protocolo import PUERTO_CMD, PUERTO_ZMQ, Desempaquetador, a_mensajes, leer_cfg
from myoki.serie import detectar_puerto

BAUDIOS = 921600
R2D = 57.29577951308232


def abrir(puerto_fijo, primera=True):
    """Abre el puerto (lo busca si no se dio). Reintenta hasta que aparezca."""
    avisado = False
    while True:
        puerto = puerto_fijo or detectar_puerto(obligatorio=False)
        if puerto:
            try:
                ser = serial.Serial(puerto, BAUDIOS, timeout=0.05)
                print(f"[puente] leyendo {puerto} a {BAUDIOS} baudios "
                      "(la ESP32 se reinicia: déjela quieta 2 s)")
                return ser
            except serial.SerialException as e:
                ocupado = any(s in str(e) for s in ("PermissionError", "denied", "denegado", "busy"))
                if ocupado and primera:
                    raise SystemExit(f"{puerto} está ocupado: cierre el monitor serie del "
                                     "Arduino IDE u otro puente.")
        if not avisado:
            print("[puente] esperando a que se conecte la ESP32 por USB... (Ctrl+C para salir)")
            avisado = True
        time.sleep(1.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("puerto", nargs="?", help="puerto serie (por defecto se detecta)")
    args = ap.parse_args()

    pub, cmd = red.publicador()
    print(f"[puente] publicando en tcp://*:{PUERTO_ZMQ}, comandos en tcp://*:{PUERTO_CMD}")
    ser = abrir(args.puerto)

    des = Desempaquetador()
    t_us_ant, t_vueltas = None, 0       # micros() de la ESP32 da la vuelta cada ~71 min
    n_ok, k_ant, perdidas, paso_normal = 0, None, 0, None
    n_mag = 0
    t_info, t, ultimo = time.time(), None, None

    try:
        while True:
            # comandos de sintonización pendientes → ESP32
            while True:
                try:
                    c = cmd.recv_string(zmq.NOBLOCK).strip()
                except zmq.Again:
                    break
                if c:
                    ser.write((c + "\n").encode())
                    print(f"[puente] → esp32: {c}")

            try:
                datos = ser.read(ser.in_waiting or 1)
            except serial.SerialException:
                print("[puente] se perdió la conexión con la ESP32")
                ser.close()
                ser = abrir(args.puerto, primera=False)
                des, t_us_ant, k_ant, paso_normal = Desempaquetador(), None, None, None
                continue
            if not datos:
                continue

            for d in des.alimentar(datos):
                # tiempo continuo en segundos a partir del reloj de la ESP32
                if t_us_ant is not None and d["t_us"] < t_us_ant:
                    t_vueltas += 1
                t_us_ant = d["t_us"]
                t = (t_vueltas * 2**32 + d["t_us"]) * 1e-6

                # tramas perdidas (se envía 1 de cada DECIMACION muestras)
                if k_ant is not None and d["k"] > k_ant:
                    paso = d["k"] - k_ant
                    if paso_normal is None:
                        paso_normal = paso
                    elif paso > paso_normal:
                        perdidas += paso // paso_normal - 1
                k_ant = d["k"]

                for topico, msg in a_mensajes(d, t).items():
                    red.publicar(pub, topico, msg)
                n_ok += 1
                n_mag += d["mag_nuevo"]
                ultimo = d

            for linea in des.lineas_texto():
                print(f"[esp32] {linea}")
                cfg = leer_cfg(linea)
                if cfg is not None:
                    cfg["t"] = t      # para el CSV: cuándo cambió Q o R
                    red.publicar(pub, "cfg/kf", cfg)

            ahora = time.time()
            if ahora - t_info >= 2.0 and n_ok:
                x = ultimo["x"]
                mag = (f" | mag {n_mag / (ahora - t_info):3.0f}/s"
                       if ultimo["mag_presente"] else " | sin magnetómetro")
                print(f"[puente] {n_ok / (ahora - t_info):5.1f} tramas/s | malas {des.malas} | "
                      f"perdidas {perdidas} | lazo {ultimo['loop_us']} us | "
                      f"overruns {ultimo['overruns']} | err I2C {ultimo['err_i2c']}{mag} | "
                      f"φ={x[0]*R2D:7.2f}° θ={x[1]*R2D:7.2f}° ψ={x[2]*R2D:7.2f}°")
                n_ok = n_mag = 0
                t_info = ahora
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        pub.close(linger=0)
        cmd.close(linger=0)


if __name__ == "__main__":
    main()
