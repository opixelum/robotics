from microbit import *
import music
import utime

ADDR = 0x10        # adresse I2C du driver moteur Maqueen Plus
LEFT = 0x00        # registre moteur gauche
RIGHT = 0x02       # registre moteur droit
FORWARD = 1
BACKWARD = 2


def _motor(reg, direction, speed):
    # speed borne entre 0 et 240
    speed = max(0, min(240, speed))
    i2c.write(ADDR, bytes([reg, direction, speed]))


def avancer(speed=120):
    _motor(LEFT, FORWARD, speed)
    _motor(RIGHT, FORWARD, speed)


def reculer(speed=120):
    _motor(LEFT, BACKWARD, speed)
    _motor(RIGHT, BACKWARD, speed)


def tourner_gauche(speed=120):
    _motor(LEFT, BACKWARD, speed)
    _motor(RIGHT, FORWARD, speed)


def tourner_droite(speed=120):
    _motor(LEFT, FORWARD, speed)
    _motor(RIGHT, BACKWARD, speed)


def stop():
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


def drive_distance(meters, direct, speed=255):
    # Roule une distance fixe en mesurant le trajet avec les codeurs.
    # TARGET_TICKS = ticks par metre, donc l'objectif est meters * TARGET_TICKS.
    target = meters * TARGET_TICKS
    i2c.write(ADDR, bytes([4, 0, 0, 0]))  # remet les codeurs a zero
    sleep(20)
    prev_left, prev_right = coders()
    travelled = 0
    speed = max(0, min(255, int(speed)))
    # Ecriture directe des deux moteurs : contourne le plafond a 240 de _motor()
    # pour atteindre la pleine vitesse 255.
    i2c.write(ADDR, bytes([0, direct, speed, direct, speed]))
    while travelled < target:
        sleep(10)
        left, right = coders()
        left_delta = (left - prev_left) & 0xFFFF
        right_delta = (right - prev_right) & 0xFFFF
        if left_delta < 100 and right_delta < 100:  # filtre anti-parasite
            travelled += (left_delta + right_delta) / 2
        prev_left, prev_right = left, right
    stop()


def avoid_obstacle():
    stop()
    display.show(Image.ARROW_S)
    drive_distance(0.1, BACKWARD, 255)  # recule 0.2 m a fond
    display.show(Image.ARROW_N)
    drive_distance(0.3, FORWARD, 255)   # avance 0.5 m a fond
    stop()


def dance_sleep(ms):
    # Dort par tranches en surveillant le capteur. Des qu'un obstacle est
    # detecte, declenche l'evitement puis rend la main pour reprendre la danse.
    elapsed = 0
    while elapsed < ms:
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
    stop()


def pirouette(sens="droite", duree=1500):
    # Tour complet sur soi-meme
    if sens == "droite":
        tourner_droite(160)
    else:
        tourner_gauche(160)
    for img in (Image.CLOCK12, Image.CLOCK3, Image.CLOCK6, Image.CLOCK9):
        display.show(img)
        dance_sleep(duree // 4)
    stop()


def pulsations(repet=4):
    # Coups avant / arriere saccades
    for i in range(repet):
        avancer(170)
        display.show(Image.ARROW_N)
        dance_sleep(250)
        reculer(170)
        display.show(Image.ARROW_S)
        dance_sleep(250)
    stop()


def coeur_clignote(repet=3):
    stop()
    for i in range(repet):
        display.show(Image.HEART)
        sleep(250)
        display.clear()
        sleep(150)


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

while True:
    if button_a.was_pressed():
        sleep(2000)
        # ---- Lancement : musique de fond en boucle + choregraphie ----
        music.set_tempo(ticks=4, bpm=144)
        music.play(TETRIS, wait=False, loop=True)   # joue en arriere-plan
        shimmy(6)              # 1) tremblement
        pulsations(4)          # 2) avant/arriere
        pirouette("droite")    # 3) pirouette a droite
        shimmy(4)
        pirouette("gauche")    # 4) pirouette a gauche
        coeur_clignote(3)      # 5) pose finale
