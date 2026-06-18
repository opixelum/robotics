#!/usr/bin/env python3
# Telecommande clavier executee sur le PC.
#
# Elle parle au port serie de la micro:bit PONT (pont_radio.py) branchee en
# USB, qui rediffuse les ordres par radio vers le robot (main.py).
#
# Le robot avance UNIQUEMENT tant qu'une touche est maintenue : on detecte les
# vrais appuis/relachements clavier via pynput (un terminal classique ne voit
# que la repetition auto du systeme, avec un a-coup au demarrage).
#
# Touches :
#   Z = avancer     S = reculer
#   Q = gauche      D = droite        (virage, une roue ralentie)
#   A = pivot gauche  E = pivot droite  (rotation sur place)
#   B = danse (choregraphie + musique)
#   + / - = vitesse   I = statut   Echap/Ctrl-C = quitter
import argparse
import signal
import threading
import time

import serial
from serial.tools import list_ports
from pynput import keyboard

MICROBIT_VID = 0x0D28      # identifiant USB du fabricant des micro:bit

MOVE_KEYS = {
    "z": "forward",
    "s": "back",
    "q": "left",
    "d": "right",
    "a": "rotleft",
    "e": "rotright",
}


def find_port():
    ports = list(list_ports.comports())
    for info in ports:                       # une vraie micro:bit (VID USB)
        if info.vid == MICROBIT_VID:
            return info.device
    for info in ports:
        if info.description and "microbit" in info.description.lower():
            return info.device
    if ports:
        return ports[0].device
    raise RuntimeError("micro:bit introuvable (aucun port serie detecte)")


def send(port, command):
    port.write((command + "\n").encode("utf-8"))
    port.flush()


def print_responses(port):
    while port.in_waiting:
        print(port.readline().decode("utf-8", "replace").rstrip())


def interactive(port):
    print("Z=avancer  S=reculer  Q=gauche  D=droite  A=pivot G  E=pivot D")
    print("B=danse  +/-=vitesse  I=statut  Echap/Ctrl-C=quitter")

    pressed = []               # pile des touches de deplacement maintenues
    speed = [80]
    lock = threading.Lock()
    stop_event = threading.Event()

    def key_char(key):
        try:
            return key.char.lower()
        except AttributeError:
            return None

    def on_press(key):
        if key == keyboard.Key.esc:
            stop_event.set()
            return False
        ch = key_char(key)
        if ch is None:
            return
        if ch in MOVE_KEYS:
            with lock:
                if ch not in pressed:
                    pressed.append(ch)
        elif ch in ("+", "-"):
            speed[0] = max(0, min(240, speed[0] + (10 if ch == "+" else -10)))
            send(port, "speed {}".format(speed[0]))
        elif ch == "b":
            send(port, "dance")
        elif ch == "i":
            send(port, "status")

    def on_release(key):
        ch = key_char(key)
        if ch in MOVE_KEYS:
            with lock:
                if ch in pressed:
                    pressed.remove(ch)

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    current = None
    last_send = 0.0
    try:
        while not stop_event.is_set():
            with lock:
                # La derniere touche encore enfoncee gagne ; aucune -> stop.
                desired = MOVE_KEYS[pressed[-1]] if pressed else "stop"
            now = time.monotonic()
            # On (re)emet sur changement. Tant qu'on bouge, on rafraichit toutes
            # les 0.15 s (watchdog 700 ms cote robot). A l'arret on n'envoie
            # "stop" qu'une fois : pas de flot continu, sinon il interromprait la
            # danse aussitot (le robot interrompt la danse a tout message recu).
            if desired != current or (desired != "stop" and now - last_send >= 0.15):
                send(port, desired)
                current = desired
                last_send = now
            print_responses(port)
            time.sleep(0.02)
    finally:
        listener.stop()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--command",
        choices=["stop", "status", "forward", "back", "left", "right",
                 "rotleft", "rotright", "dance"],
        help="envoie une seule commande puis quitte (sinon mode interactif)",
    )
    parser.add_argument("--port", help="port serie a forcer (sinon detection auto)")
    args = parser.parse_args()

    port = serial.Serial(args.port or find_port(), 115200, timeout=0.2)

    def stop_and_exit(*_):
        send(port, "stop")
        port.close()
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, stop_and_exit)

    try:
        time.sleep(0.5)
        if args.command:
            send(port, args.command)
            time.sleep(1)
            print_responses(port)
        else:
            interactive(port)
    except KeyboardInterrupt:
        pass
    finally:
        if port.is_open:
            send(port, "stop")
            time.sleep(0.1)
            port.close()


if __name__ == "__main__":
    main()
