from microbit import *
import radio
import music
import utime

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
LEFT = 0x00            # registre moteur gauche (pour la danse)
RIGHT = 0x02           # registre moteur droit (pour la danse)
FORWARD = 1
BACKWARD = 2

RADIO_GROUP = 7        # DOIT etre identique au pont (pont_radio.py)
RADIO_CHANNEL = 7
WATCHDOG_MS = 700      # stop auto si plus aucun ordre recu depuis ce delai

speed = 80
moving = False
last_motion = running_time()
connected = False
pending_command = None   # ordre radio recu pendant la danse (a rejouer apres)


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


# ---------------------------------------------------------------------------
# Choregraphie de danse (copiee depuis src/dance.py : on ne peut flasher qu'un
# seul script sur la micro:bit, donc le code est inline ici plutot qu'importe).
# `stop()` de dance.py est renomme `dance_stop()` pour ne pas ecraser le stop()
# du recepteur radio ci-dessus.
# ---------------------------------------------------------------------------

class _DanceInterrupt(Exception):
    # Levee des qu'un ordre radio arrive pendant la danse : la choregraphie
    # remonte la pile d'appels et s'arrete immediatement.
    pass


def _dance_radio_guard():
    # A appeler regulierement pendant la danse. Si une touche a ete pressee
    # cote PC, un message radio est arrive -> on le memorise et on interrompt.
    global pending_command
    message = radio.receive()
    if message is not None:
        pending_command = message
        raise _DanceInterrupt()


def _dance_sleep_guard(ms):
    # Sommeil par tranches de 50 ms en surveillant la radio (sans ultrason).
    elapsed = 0
    while elapsed < ms:
        _dance_radio_guard()
        sleep(50)
        elapsed += 50


def _motor(reg, direction, dance_speed):
    # dance_speed borne entre 0 et 240
    dance_speed = max(0, min(240, dance_speed))
    i2c.write(ADDR, bytes([reg, direction, dance_speed]))


def avancer(dance_speed=120):
    _motor(LEFT, FORWARD, dance_speed)
    _motor(RIGHT, FORWARD, dance_speed)


def reculer(dance_speed=120):
    _motor(LEFT, BACKWARD, dance_speed)
    _motor(RIGHT, BACKWARD, dance_speed)


def tourner_gauche(dance_speed=120):
    _motor(LEFT, BACKWARD, dance_speed)
    _motor(RIGHT, FORWARD, dance_speed)


def tourner_droite(dance_speed=120):
    _motor(LEFT, FORWARD, dance_speed)
    _motor(RIGHT, BACKWARD, dance_speed)


def dance_stop():
    _motor(LEFT, FORWARD, 0)
    _motor(RIGHT, FORWARD, 0)


# ---- Capteur ultrason + evitement d'obstacle ----
TARGET_TICKS = 80 / (2 * 3.14159265 * 0.0215)  # ticks codeur par metre
OBSTACLE_CM = 20                               # seuil de detection
# Borne l'echo juste au-dela du seuil : en espace libre (pas de retour) chaque
# mesure attend ce delai au lieu des ~30 ms d'un timeout pleine portee.
ECHO_TIMEOUT_US = int((OBSTACLE_CM + 15) * 2 / 0.0343)


def measure_distance_cm():
    # Trigger 10us sur pin8, puis chronometre l'echo sur pin12.
    pin8.write_digital(0)
    utime.sleep_us(2)
    pin8.write_digital(1)
    utime.sleep_us(10)
    pin8.write_digital(0)

    t0 = utime.ticks_us()
    while pin12.read_digital() == 0:
        if utime.ticks_diff(utime.ticks_us(), t0) > ECHO_TIMEOUT_US:
            return 999
    start = utime.ticks_us()
    while pin12.read_digital() == 1:
        if utime.ticks_diff(utime.ticks_us(), start) > ECHO_TIMEOUT_US:
            return 999
    return utime.ticks_diff(utime.ticks_us(), start) * 0.0343 / 2


def read_register(register):
    i2c.write(ADDR, bytes([register]))
    return i2c.read(ADDR, 4)


def coders():
    data = read_register(4)
    return (data[0] << 8) | data[1], (data[2] << 8) | data[3]


def drive_distance(meters, direct, dance_speed=255):
    # Roule une distance fixe en mesurant le trajet avec les codeurs.
    # TARGET_TICKS = ticks par metre, donc l'objectif est meters * TARGET_TICKS.
    target = meters * TARGET_TICKS
    i2c.write(ADDR, bytes([4, 0, 0, 0]))  # remet les codeurs a zero
    sleep(20)
    prev_left, prev_right = coders()
    travelled = 0
    dance_speed = max(0, min(255, int(dance_speed)))
    # Ecriture directe des deux moteurs : contourne le plafond a 240 de _motor()
    # pour atteindre la pleine vitesse 255.
    i2c.write(ADDR, bytes([0, direct, dance_speed, direct, dance_speed]))
    while travelled < target:
        _dance_radio_guard()                 # interruptible meme en pleine course
        sleep(10)
        left, right = coders()
        left_delta = (left - prev_left) & 0xFFFF
        right_delta = (right - prev_right) & 0xFFFF
        if left_delta < 100 and right_delta < 100:  # filtre anti-parasite
            travelled += (left_delta + right_delta) / 2
        prev_left, prev_right = left, right
    dance_stop()


def avoid_obstacle():
    dance_stop()
    display.show(Image.ARROW_S)
    drive_distance(0.1, BACKWARD, 255)  # recule 0.2 m a fond
    display.show(Image.ARROW_N)
    drive_distance(0.3, FORWARD, 255)   # avance 0.5 m a fond
    dance_stop()


def dance_sleep(ms):
    # Dort par tranches en surveillant le capteur. Des qu'un obstacle est
    # detecte, declenche l'evitement puis rend la main pour reprendre la danse.
    elapsed = 0
    while elapsed < ms:
        _dance_radio_guard()                 # une touche pressee -> on interrompt
        if measure_distance_cm() < OBSTACLE_CM:
            avoid_obstacle()
            return
        sleep(50)
        elapsed += 50


# ---- Figures de danse ----

def shimmy(repet=6):
    # Tremblement gauche/droite rapide
    for i in range(repet):
        tourner_gauche(150)
        display.show(Image.ARROW_W)
        dance_sleep(180)
        tourner_droite(150)
        display.show(Image.ARROW_E)
        dance_sleep(180)
    dance_stop()


def pirouette(sens="droite", duree=1500):
    # Tour complet sur soi-meme
    if sens == "droite":
        tourner_droite(160)
    else:
        tourner_gauche(160)
    for img in (Image.CLOCK12, Image.CLOCK3, Image.CLOCK6, Image.CLOCK9):
        display.show(img)
        dance_sleep(duree // 4)
    dance_stop()


def pulsations(repet=4):
    # Coups avant / arriere saccades
    for i in range(repet):
        avancer(170)
        display.show(Image.ARROW_N)
        dance_sleep(250)
        reculer(170)
        display.show(Image.ARROW_S)
        dance_sleep(250)
    dance_stop()


def coeur_clignote(repet=3):
    dance_stop()
    for i in range(repet):
        display.show(Image.HEART)
        _dance_sleep_guard(250)
        display.clear()
        _dance_sleep_guard(150)


# ---- Musique : theme Tetris (Korobeiniki) ----
# Adapte depuis src/tetris.ino. Durees en ticks (ticks=4 par temps) :
# noire=4, croche=2, blanche=8, ronde=16, noire pointee=6.
TETRIS = [
    "e5:4", "b4:2", "c5:2", "d5:4", "c5:2", "b4:2",
    "a4:4", "a4:2", "c5:2", "e5:4", "d5:2", "c5:2",
    "b4:6", "c5:2", "d5:4", "e5:4",
    "c5:4", "a4:4", "a4:4", "r:4",

    "r:2", "d5:4", "f5:2", "a5:4", "g5:2", "f5:2",
    "e5:6", "c5:2", "e5:4", "d5:2", "c5:2",
    "b4:4", "b4:2", "c5:2", "d5:4", "e5:4",
    "c5:4", "a4:4", "a4:4", "r:4",

    "e5:8", "c5:8",
    "d5:8", "b4:8",
    "c5:8", "a4:8",
    "b4:16",

    "e5:8", "c5:8",
    "d5:8", "b4:8",
    "c5:4", "e5:4", "a5:8",
    "g#5:16",

    "e5:4", "b4:2", "c5:2", "d5:4", "c5:2", "b4:2",
    "a4:4", "a4:2", "c5:2", "e5:4", "d5:2", "c5:2",
    "b4:6", "c5:2", "d5:4", "e5:4",
    "c5:4", "a4:4", "a4:4", "r:4",

    "r:2", "d5:4", "f5:2", "a5:4", "g5:2", "f5:2",
    "r:2", "e5:4", "c5:2", "e5:4", "d5:2", "c5:2",
    "r:2", "b4:4", "c5:2", "d5:4", "e5:4",
    "r:2", "c5:4", "a4:2", "a4:4", "r:4",
]


def run_dance():
    # Lance la musique de fond en boucle puis enchaine la choregraphie.
    # Bloquant, MAIS interruptible : les figures surveillent la radio et
    # remontent une _DanceInterrupt des qu'une touche est pressee cote PC.
    global moving, pending_command
    moving = False                       # neutralise le watchdog du recepteur
    pending_command = None
    music.set_tempo(ticks=4, bpm=144)
    music.play(TETRIS, wait=False, loop=True)
    try:
        shimmy(6)              # 1) tremblement
        pulsations(4)          # 2) avant/arriere
        pirouette("droite")    # 3) pirouette a droite
        shimmy(4)
        pirouette("gauche")    # 4) pirouette a gauche
        coeur_clignote(3)      # 5) pose finale
    except _DanceInterrupt:
        pass                   # touche pressee : on sort immediatement
    music.stop()
    stop()                     # remet le robot a l'arret cote recepteur
    # Danse interrompue par une touche : on execute l'ordre recu pour que le
    # robot reagisse tout de suite (avancer, tourner, relancer la danse, ...).
    if pending_command is not None:
        cmd, pending_command = pending_command, None
        handle(cmd)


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
    elif command == "dance":
        run_dance()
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
