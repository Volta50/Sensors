"""
myoki — código común de los scripts del Lab 2 (no se ejecuta solo).

    protocolo  formato de la trama UART y de los mensajes ZeroMQ
    red        sockets ZeroMQ (suscriptor, comandos)
    serie      autodetección del puerto de la ESP32
    datos      rutas, grabaciones CSV y la última grabación
    firmware   leer y escribir constantes de myoki_imu_kf.ino
    avion      avión de papel 3D y rotación R = R_z(ψ) R_y(θ) R_x(φ)
"""
import sys

# En Windows la consola o una tubería pueden usar cp1252, que no tiene φ, θ, σ...
for _flujo in (sys.stdout, sys.stderr):
    try:
        _flujo.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass
