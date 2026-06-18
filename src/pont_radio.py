from microbit import *
import radio

# ---------------------------------------------------------------------------
# Pont serie <-> radio, a flasher sur la micro:bit RELIEE AU PC par USB.
#
#   clavier PC --USB serie--> ce pont --radio--> robot (main.py)
#   robot (STATUS, ...) --radio--> ce pont --USB serie--> PC
#
# Le PC envoie des lignes texte ("forward\n", "speed 120\n", ...) sur le port
# serie ; le pont les rediffuse telles quelles par radio. En retour, tout
# message radio recu du robot est imprime sur le port serie pour le PC.
# ---------------------------------------------------------------------------

RADIO_GROUP = 7        # DOIT etre identique au robot (main.py)
RADIO_CHANNEL = 7

radio.config(group=RADIO_GROUP, channel=RADIO_CHANNEL, queue=6, power=7)
radio.on()

display.show(Image.YES)

buffer = b""
while True:
    # PC -> radio : on accumule les octets serie et on emet ligne par ligne.
    if uart.any():
        buffer += uart.read(uart.any())
        while b"\n" in buffer:
            line, buffer = buffer.split(b"\n", 1)
            command = line.strip()
            if command:
                radio.send(command.decode("utf-8"))
                display.show(Image.ARROW_E)

    # radio -> PC : on renvoie les reponses du robot sur le port serie.
    reply = radio.receive()
    if reply is not None:
        print(reply)

    sleep(5)
