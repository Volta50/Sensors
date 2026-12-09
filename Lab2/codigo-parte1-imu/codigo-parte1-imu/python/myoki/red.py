"""
red.py — Sockets ZeroMQ que comparten los scripts.

El puente (o el simulador) publica en tcp://*:PUERTO_ZMQ y recibe comandos en
tcp://*:PUERTO_CMD. Los demás programas se conectan con estas funciones; host
es "localhost" en el mismo PC o la IP del PC del puente desde otro PC.
"""
import json

import zmq

from .protocolo import PUERTO_CMD, PUERTO_ZMQ


def suscriptor(host="localhost", topicos=("",), hwm=None, timeout_ms=None):
    """Socket SUB conectado al puente. topicos=("",) = todos."""
    sub = zmq.Context.instance().socket(zmq.SUB)
    if hwm:
        sub.setsockopt(zmq.RCVHWM, hwm)
    if timeout_ms:
        sub.setsockopt(zmq.RCVTIMEO, timeout_ms)
    sub.connect(f"tcp://{host}:{PUERTO_ZMQ}")
    for t in topicos:
        sub.setsockopt_string(zmq.SUBSCRIBE, t)
    return sub


def recibir(sub):
    """(tópico, dict) del siguiente mensaje. Lanza zmq.Again si se agota el timeout."""
    top, cuerpo = sub.recv_multipart()
    return top.decode(), json.loads(cuerpo)


def publicador():
    """Socket PUB del puente/simulador y socket PULL para los comandos Q/R."""
    ctx = zmq.Context.instance()
    pub, cmd = ctx.socket(zmq.PUB), ctx.socket(zmq.PULL)
    pub.setsockopt(zmq.SNDHWM, 10000)
    try:
        pub.bind(f"tcp://*:{PUERTO_ZMQ}")
        cmd.bind(f"tcp://*:{PUERTO_CMD}")
    except zmq.ZMQError:
        raise SystemExit(f"El puerto {PUERTO_ZMQ} o {PUERTO_CMD} ya está en uso: "
                         "¿ya hay un puente o un simulador corriendo?")
    return pub, cmd


def publicar(pub, topico, msg):
    pub.send_multipart([topico.encode(), json.dumps(msg).encode()])


def comandos(host="localhost"):
    """Socket PUSH para mandar comandos ("Q a b", "R a b c", "?") a la ESP32."""
    push = zmq.Context.instance().socket(zmq.PUSH)
    push.setsockopt(zmq.LINGER, 0)
    push.connect(f"tcp://{host}:{PUERTO_CMD}")
    return push
