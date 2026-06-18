from microbit import *
import radio

# ---------------------------------------------------------------------------
# Recepteur radio sur le robot (Maqueen Plus V1).
#
# Le robot ne peut pas rester relie au PC par USB puisqu'il roule. La chaine
# de commande est donc :
#
#   clavier PC --USB--> micro:bit pont (pont_radio.py) --radio--> ce robot
#
# Ce programme ecoute la radio, traduit les ordres recus en mouvements moteur
# et s'arrete tout seul si la liaison est coupee (watchdog).
# Le protocole texte est identique a l'ancienne telecommande filaire :
#   forward / back / left / right / stop / status / speed N
# ---------------------------------------------------------------------------

ADDR = 0x10            # adresse I2C du driver moteur Maqueen Plus
FORWARD = 1
BACKWARD = 2

RADIO_GROUP = 7        # DOIT etre identique au pont (pont_radio.py)
RADIO_CHANNEL = 7
WATCHDOG_MS = 700      # stop auto si plus aucun ordre recu depuis ce delai

speed = 80
moving = False
last_motion = running_time()
connected = False


def write_motors(left_dir, left_speed, right_dir, right_speed):
    # Ecriture directe des deux moteurs en une trame I2C.
    global connected
    try:
        i2c.write(ADDR, bytes([0x00, left_dir, left_speed, right_dir, right_speed]))
        connected = True
        return True
    except OSError:
        connected = False
        display.show(Image.NO)
        return False


def stop():
    global moving
    write_motors(0, 0, 0, 0)
    moving = False
    display.show(Image.SQUARE_SMALL)


def move(left_dir, right_dir, left_speed=None, right_speed=None):
    # Sans vitesses explicites, les deux roues tournent a `speed`.
    # left/right_speed permettent les virages (une roue ralentie ou a l'arret).
    global last_motion, moving
    ls = speed if left_speed is None else left_speed
    rs = speed if right_speed is None else right_speed
    if not write_motors(left_dir, ls, right_dir, rs):
        moving = False
        return
    last_motion = running_time()
    moving = True


def status():
    # Renvoie l'etat au PC via radio (le pont relaiera vers le port serie).
    global connected
    try:
        i2c.write(ADDR, bytes([0x00]))
        motors = list(i2c.read(ADDR, 4))
        connected = True
        radio.send("STATUS speed={} motors={}".format(speed, motors))
    except OSError:
        connected = False
        radio.send("STATUS Maqueen indisponible")


def handle(command):
    global speed
    command = command.strip().lower()
    if command in ("forward", "f"):
        move(FORWARD, FORWARD)
        display.show(Image.ARROW_N)
    elif command in ("back", "b"):
        move(BACKWARD, BACKWARD)
        display.show(Image.ARROW_S)
    elif command in ("left", "l"):
        # Virage a gauche : roue gauche a l'arret, roue droite en avant.
        move(FORWARD, FORWARD, 0, speed)
        display.show(Image.ARROW_W)
    elif command in ("right", "r"):
        # Virage a droite : roue droite a l'arret, roue gauche en avant.
        move(FORWARD, FORWARD, speed, 0)
        display.show(Image.ARROW_E)
    elif command in ("rotleft", "rl"):
        # Rotation sur place anti-horaire : roues en sens oppose.
        move(BACKWARD, FORWARD)
        display.show(Image.ARROW_W)
    elif command in ("rotright", "rr"):
        # Rotation sur place horaire : roues en sens oppose.
        move(FORWARD, BACKWARD)
        display.show(Image.ARROW_E)
    elif command in ("stop", "x", ""):
        stop()
    elif command == "status":
        status()
    elif command.startswith("speed "):
        speed = max(0, min(240, int(command.split()[1])))
        radio.send("SPEED {}".format(speed))
    else:
        radio.send("UNKNOWN {}".format(command))


# ---- Demarrage --------------------------------------------------------------
radio.config(group=RADIO_GROUP, channel=RADIO_CHANNEL, queue=6)
radio.on()

# Attend le driver moteur sur le bus I2C.
display.show(Image.NO)
while ADDR not in i2c.scan():
    sleep(100)
stop()
connected = True
display.show(Image.HAPPY)
radio.send("READY robot, speed={}".format(speed))

while True:
    message = radio.receive()
    if message is not None:
        try:
            handle(message)
        except Exception:
            stop()

    # Watchdog : si on roulait mais que plus rien n'arrive, on coupe.
    if moving and running_time() - last_motion > WATCHDOG_MS:
        stop()
        radio.send("WATCHDOG stop")

    sleep(10)
