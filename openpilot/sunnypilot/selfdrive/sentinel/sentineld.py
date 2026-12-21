#!/usr/bin/env python3
"""
Mode sentinelle : surveille la voiture garee et n'enregistre que ce qui se passe.

Arme depuis le panneau « sentinelle » (parametre SentryMode), le service tourne hors
route aux cotes de camerad, qui est demarre par la meme porte. Deux declencheurs :
le mouvement vu par les trois cameras, celle de l'habitacle comprise puisqu'elle couvre
les cotes, et toute trame CAN entendue par le panda. Pendant un evenement, une image par seconde et par camera est ecrite en JPEG,
precedee des dernieres images gardees en memoire, de quoi voir ce qui s'est passe juste
avant. Le NAS en fait ensuite un timelapse.

La sentinelle se desarme seule au demarrage du moteur, et s'arrete si la tension 12 V
descend sous SentryMinVoltage : hors contact, la batterie ne se recharge pas.

Le nom « sentinel » evite la collision avec system/sentry.py, qui est le rapport de
crash Sentry.io.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import threading
import wave
import re
import shutil
import signal
import time
from collections import deque

import numpy as np

from typing import BinaryIO

from openpilot.sunnypilot.selfdrive.common.boot_time import (TIME_FORMAT, TIME_SLACK, boot_id,
                                                             clock_is_set, real_time)
from openpilot.sunnypilot.selfdrive.sentinel import state
from openpilot.sunnypilot.selfdrive.sentinel.state import write_status

SENTRY_DIR = "/data/media/0/sentry"
# Les evenements sont ranges par jour : <SENTRY_DIR>/<AAAAMMJJ>/<AAAAMMJJ_HHMMSS>. Sur
# plusieurs nuits de veille la liste plate devenait illisible, dans le lecteur comme sur
# le NAS. Les evenements plats d'avant ce classement restent lus (voir event_dirs).
DAY_FORMAT = "%Y%m%d"
EVENT_FORMAT = "%Y%m%d_%H%M%S"
DAY_RE = re.compile(r"\d{8}$")

# Cameras : prefixe de fichier -> nom du flux VisionIPC
CAMERAS = {"f": "VISION_STREAM_NARROW_ROAD", "e": "VISION_STREAM_WIDE_ROAD", "d": "VISION_STREAM_CABIN"}
# Les trois cameras declenchent : celle de l'habitacle regarde par les vitres laterales,
# donc elle voit venir ce que les deux autres, tournees vers l'avant, manquent.
MOTION_CAMERAS = tuple(CAMERAS)

# Ce qu'on retient du bus CAN. Une trame ne dit rien par elle-meme : pendant une recharge
# le reseau bavarde des heures sans que personne n'approche (nuit du 21/09/2026, un seul
# evenement de 3 h 16). Ce qui a du sens, c'est le changement d'etat d'un organe que l'on
# ne touche pas en passant : une porte, le coffre, le capot, une poignee, la telecommande.
# Message de la DBC -> signal -> libelle affiche. Sans accents, comme le reste du fichier ;
# le lecteur les remet.
CAN_SIGNALS = {
  "CGW1": {
    "CF_Gway_DrvDrSw": "porte conducteur",
    "CF_Gway_AstDrSw": "porte passager",
    "CF_Gway_TrunkTgSw": "coffre",
    "CF_Gway_HoodSw": "capot",
    "CF_Gway_DrvKeyLockSw": "verrouillage par cle",
    "CF_Gway_DrvKeyUnlockSw": "deverrouillage par cle",
    "CF_Gway_PassiveAccessLock": "poignee verrouillage",
    "CF_Gway_PassiveAccessUnlock": "poignee deverrouillage",
    "CF_Gway_RKECmd": "telecommande",
    "CF_Gway_HazardSw": "warnings",
    "CF_Gway_IGNSw": "contact",
  },
  "CGW2": {
    "CF_Gway_RLDrSw": "porte arriere gauche",
    "CF_Gway_RRDrSw": "porte arriere droite",
    "CF_Gway_SMKRKECmd": "cle mains libres",
    "CF_Gway_WngBuz": "avertisseur",
  },
  # Une vitre qui descend sur une voiture garee en dit autant qu'une porte qui s'ouvre.
  "CGW4": {
    "CF_Gway_DrvWdwStat": "vitre conducteur",
    "CF_Gway_AstWdwStat": "vitre passager",
    "CF_Gway_RLWdwState": "vitre arriere gauche",
    "CF_Gway_RRWdwState": "vitre arriere droite",
  },
}
CAN_DBC = "hyundai_can_generated"
CAN_BUS = 0              # le faisceau camera, seul bus encore ecoute en veille
CAN_QUIET_S = 60.        # silence exige avant de considerer un reveil du reseau
SHOCK_SAMPLES = 3        # echantillons au-dessus du seuil avant de crier au choc
SHOCK_TRACKING = 0.002   # vitesse a laquelle le repos suit la derive (~5 s a 105 Hz)

# Micro : capture continue, en 16 kHz mono. Une seconde pese 32 ko, un evenement de 30 s
# 1 Mo -- contre 15 Mo d'images. Le son precedant le declencheur est garde en memoire,
# comme la pre-memoire des cameras : on entend l'approche, pas seulement le fracas.
AUDIO_RATE = 16000
AUDIO_CHUNK = 1600       # 0,1 s, la granularite du detecteur
AUDIO_PRE_ROLL = 10.     # secondes de son gardees avant le declencheur
AUDIO_RETRY_S = 5.       # delai avant de relancer un enregistreur mort
NOISE_CHUNKS = 2         # tranches consecutives au-dessus du seuil (0,2 s)
NOISE_WINDOW = 300       # tranches gardees pour estimer le fond sonore (30 s)
NOISE_READY = 20         # tranches minimales avant de juger (2 s)
MAX_EVENT_S = 300.       # un evenement se ferme et se rouvre plutot que de durer des heures

FRAME_INTERVAL = 1.0      # une image par seconde et par camera
PRE_ROLL = 10             # images gardees en memoire avant le declencheur
POST_EVENT_S = 20.        # on continue a enregistrer apres le dernier declencheur
# Plancher de place libre. Il doit rester SOUS celui du nettoyeur de trajets
# (system/loggerd/deleter.py : MIN_PERCENT = 10, MIN_BYTES = 5 Go), sinon les deux visent
# la meme ligne : le nettoyeur maintient le disque a 10 % en effacant des trajets, et la
# sentinelle, qui s'arrete au meme 10 %, cesse d'enregistrer sans que rien ne le signale.
# Mesure du 21/09/2026 : disque a 10,13 %, soit 0,13 point au-dessus de l'arret. En
# laissant deux points de marge, le nettoyeur libere la place avant que la veille ne cede.
MIN_FREE_PERCENT = 8.
LOW_VOLTAGE_S = 60.       # duree sous le seuil avant de s'arreter
JPEG_QUALITY = 80

# Flux encodes par encoderd, et drapeau d'image cle de V4L2. Le GOP vaut 20 images a
# 20 img/s (system/loggerd/loggerd.h, MainEncoderSettings) : une image cle par seconde,
# donc un fichier peut toujours s'ouvrir sur une image cle sans perdre plus d'une seconde.
ENCODE_SOCKETS = {"f": "narrowRoadEncodeData", "e": "wideRoadEncodeData", "d": "cabinEncodeData"}
V4L2_BUF_FLAG_KEYFRAME = 8
ENCODE_TIMEOUT_MS = 200   # au-dela, le fil repasse voir si l'evenement est toujours ouvert

# Releve de consommation : l'appareil mesure lui-meme la puissance tiree de la voiture
# (/sys/class/hwmon/hwmon1/power1_input). Une ligne toutes les 30 s suffit a tracer une
# nuit, et permet de dimensionner une batterie auxiliaire sur des chiffres.
TRACE_PATH = "/data/sentry_power.csv"
TRACE_INTERVAL = 30.
TRACE_MAX_BYTES = 512 * 1024
TRACE_KEEP_LINES = 2000
TRACE_HEADER = "time,mono,boot,voltage_mv,power_w,som_w,recording,events\n"

# Mouvement : pas de sous-echantillonnage. L'ecart et la surface sont dans state.py,
# reglables par fichier sans toucher au code.
MOTION_STEP = 16


class MotionDetector:
  """Compare deux images sur le plan de luminance seul, sous-echantillonne.

  Deux filtres, chacun contre une fausse alerte precise :

  - l'ecart median est retire avant le seuillage, car un nuage qui passe ou un lampadaire
    qui s'allume decalent toute l'image d'un bloc ;
  - seules les cellules formant un carre de 2x2 sont comptees, car le vent dans les arbres
    fait du grain disperse la ou une personne fait une tache. Mesure sur des evenements
    reels : ce filtre fait passer le rapport entre les deux de 5 a 33.

  Un troisieme filtre porte sur la duree, dans update() : devant une haie en plein vent,
  l'amplitude seule ne suffit plus (voir state.py).

  Les deux reglages dependent de la camera : ce qu'une personne occupe du cadre n'a rien de
  commun entre la camera avant et le fisheye de l'habitacle (voir CAMERA_MOTION).
  """

  def __init__(self, cam: str | None = None, step: int = MOTION_STEP, delta: int | None = None,
               area: float | None = None, hold: int | None = None):
    self.cam = cam
    self.step = step
    self.delta = state.motion_delta() if delta is None else delta
    self.area = state.motion_area(cam) if area is None else area
    self.hold = state.motion_hold(cam) if hold is None else hold
    self.streak = 0
    self.previous: np.ndarray | None = None

  def score(self, y: np.ndarray) -> float:
    """Part des cellules en mouvement groupe, entre 0 et 1. -1 sans image precedente."""
    cells = y[::self.step, ::self.step].astype(np.int16)
    previous, self.previous = self.previous, cells
    if previous is None or previous.shape != cells.shape:
      return -1.

    diff = cells - previous
    moved = np.abs(diff - np.median(diff)) > self.delta
    if moved.shape[0] < 2 or moved.shape[1] < 2:
      return float(moved.mean())
    grouped = moved[:-1, :-1] & moved[1:, :-1] & moved[:-1, 1:] & moved[1:, 1:]
    return float(grouped.mean())

  def update(self, y: np.ndarray) -> bool:
    """Vrai quand le mouvement se confirme sur assez d'images d'affilee.

    Une rafale fait des pointes isolees, une personne reste dans le champ. La pre-memoire
    garde les images precedant le declenchement, donc ces secondes d'attente sont
    enregistrees quand meme : on retarde l'ouverture, on ne perd pas la scene.
    """
    self.streak = self.streak + 1 if self.score(y) > self.area else 0
    return self.streak >= self.hold


def extract_y(buf) -> np.ndarray:
  """Plan de luminance seul : suffit au mouvement, et ne coute presque rien (0,2 ms)."""
  return np.array(buf.data[:buf.uv_offset], dtype=np.uint8).reshape((-1, buf.stride))[:buf.height, :buf.width]


def nv12_to_ycbcr(buf) -> np.ndarray:
  """NV12 vers YCbCr pleine resolution, en reprenant le decoupage de snapshot.py.

  On s'arrete a YCbCr : le JPEG est nativement dans cet espace, passer par le RGB
  revenait a faire deux conversions pour rien. Mesure sur l'appareil, image 1344x760 :
  484 ms par le RGB, 47 ms ici, pour la meme image.
  """
  uv_height = ((buf.height // 2) + 15) // 16 * 16
  uv = buf.data[buf.uv_offset:buf.uv_offset + buf.stride * uv_height]

  y = extract_y(buf)
  u = np.array(uv[::2], dtype=np.uint8).reshape((-1, buf.stride // 2))[:buf.height // 2, :buf.width // 2]
  v = np.array(uv[1::2], dtype=np.uint8).reshape((-1, buf.stride // 2))[:buf.height // 2, :buf.width // 2]

  ul = np.repeat(np.repeat(u, 2, axis=1), 2, axis=0)[:y.shape[0], :y.shape[1]]
  vl = np.repeat(np.repeat(v, 2, axis=1), 2, axis=0)[:y.shape[0], :y.shape[1]]
  return np.dstack((y, ul, vl))


def encode_jpeg(buf, quality: int = JPEG_QUALITY) -> bytes:
  from io import BytesIO

  from PIL import Image

  out = BytesIO()
  Image.fromarray(nv12_to_ycbcr(buf), mode="YCbCr").save(out, "JPEG", quality=quality)
  return out.getvalue()


def dir_size(path: str) -> int:
  total = 0
  for root, _, files in os.walk(path):
    for name in files:
      try:
        total += os.path.getsize(os.path.join(root, name))
      except OSError:
        continue
  return total


class HevcWriter:
  """Ecrit les flux HEVC pleine cadence pendant un evenement, sans encoder en continu.

  A une image par seconde on peut manquer le visage de quelqu'un selon la facon dont il
  se tourne. L'encodeur materiel resout ca a 20 img/s, et pour trois fois moins d'octets
  par image que le JPEG (mesure sur des fichiers reels : 30,8 ko contre 88,2 ko).
  Monter la cadence du JPEG etait exclu : 47 ms par image et par camera, soit 70 % d'un
  coeur a 5 img/s et 2,8 coeurs a 20.

  encoderd n'est demarre que sur declenchement, par le drapeau state.mark_recording et la
  porte sentinel_recording. La pre-memoire reste en JPEG : c'est exactement son role, et
  elle couvre la seconde que le manager met a lever le processus.

  Un fil par camera, comme pour le son : a 2 Hz la boucle principale ne viderait pas les
  files assez vite pour 60 paquets par seconde, et le flux serait troue.
  """

  def __init__(self, cameras: dict[str, str] | None = None):
    self.sockets = ENCODE_SOCKETS if cameras is None else cameras
    self.lock = threading.Lock()
    self.files: dict[str, BinaryIO] = {}
    self.path: str | None = None
    self.waiting: set[str] = set()     # cameras en attente d'une image cle
    self.frames: dict[str, int] = {}
    self.dropped: dict[str, int] = {}
    self.stopped = False
    self.threads: list[threading.Thread] = []

  def start(self) -> None:
    """Les fils tournent en permanence : ils ne recoivent rien tant que encoderd dort."""
    for cam in self.sockets:
      t = threading.Thread(target=self._read, args=(cam,), daemon=True)
      t.start()
      self.threads.append(t)

  def open(self, path: str) -> None:
    """Declare l'evenement. Aucun fichier n'est cree ici : le premier paquet utile le fera.

    Si encoderd ne se leve pas, ou pas a temps, il ne reste donc aucun fichier vide a
    ramasser - et rien n'est ouvert du tout quand personne ne publie, par exemple sous les
    tests.
    """
    with self.lock:
      self._close_files()
      self.path = path
      self.waiting = set(self.sockets)
      self.frames = {cam: 0 for cam in self.sockets}
      self.dropped = {cam: 0 for cam in self.sockets}

  def close(self) -> dict[str, int]:
    with self.lock:
      ecrites = dict(self.frames)
      self._close_files()
      self.path = None
      self.waiting = set()
      return ecrites

  def _close_files(self) -> None:
    for f in self.files.values():
      try:
        f.close()
      except Exception:
        pass
    self.files = {}

  def stop(self) -> None:
    self.stopped = True
    self.close()

  def _read(self, cam: str) -> None:
    import openpilot.cereal.messaging as messaging

    nom = self.sockets[cam]
    sock = messaging.sub_sock(nom, conflate=False, timeout=ENCODE_TIMEOUT_MS)
    while not self.stopped:
      try:
        msg = messaging.recv_one(sock)
      except Exception:
        continue
      if msg is None:
        continue
      self.handle(cam, getattr(msg, nom))

  def handle(self, cam: str, edata) -> None:
    """Un paquet encode : ouvre le fichier sur la premiere image cle, puis ecrit."""
    with self.lock:
      if self.path is None:
        return
      f = self.files.get(cam)
      if f is None:
        # Sans l'entete VPS/SPS/PPS, et sans demarrer sur une image cle, le fichier est
        # illisible : meme regle que write_encode_data dans system/loggerd/loggerd.cc.
        # Le GOP valant une seconde, l'attente ne coute jamais plus que ca.
        if not (edata.idx.flags & V4L2_BUF_FLAG_KEYFRAME):
          self.dropped[cam] = self.dropped.get(cam, 0) + 1
          return
        try:
          f = open(os.path.join(self.path, "%s.hevc" % cam), "wb")
          f.write(edata.header)
        except OSError:
          return
        self.files[cam] = f
        self.waiting.discard(cam)
      try:
        f.write(edata.data)
      except OSError:
        return
      self.frames[cam] = self.frames.get(cam, 0) + 1


class EventRecorder:
  """Ouvre un dossier par evenement, y deverse la pre-memoire puis les images suivantes."""

  def __init__(self, root: str = SENTRY_DIR, pre_roll: int = PRE_ROLL, post_event_s: float = POST_EVENT_S,
               max_event_s: float = MAX_EVENT_S, video: HevcWriter | None = None):
    self.root, self.post_event_s, self.max_event_s = root, post_event_s, max_event_s
    self.video = video
    self.buffers: dict[str, deque] = {cam: deque(maxlen=pre_roll) for cam in CAMERAS}
    # le son garde sa propre memoire : dix secondes, comme les images, mais en continu
    self.audio: deque = deque(maxlen=int(AUDIO_PRE_ROLL * AUDIO_RATE / AUDIO_CHUNK))
    self.wav: wave.Wave_write | None = None
    self.path: str | None = None
    self.index = 0
    self.last_trigger = 0.
    self.triggers: list[str] = []
    self.details: dict = {}
    self.frames = 0
    self.started_at = self.started_mono = self.opened = 0.

  @property
  def recording(self) -> bool:
    return self.path is not None

  def offer(self, cam: str, jpeg: bytes) -> None:
    """Chaque image passe par la : ecrite si un evenement est ouvert, gardee sinon.

    Une image par camera et par tour de boucle, puis tick() : les trois cameras partagent
    le meme numero d'image, ce qui permet de les recoller au montage. Deux images offertes
    pour la meme camera sans tick() intercale ecrasent le meme fichier.
    """
    if self.recording:
      self._write(cam, jpeg, self.index)
    else:
      self.buffers[cam].append(jpeg)

  def trigger(self, kind: str, now: float, meta: dict | None = None) -> None:
    self.last_trigger = now
    if kind not in self.triggers:
      self.triggers.append(kind)
    self._merge(meta or {})
    if not self.recording:
      self._open(now)
    else:
      self._write_meta(self._meta())   # une camera peut s'ajouter en cours d'evenement

  def _merge(self, meta: dict) -> None:
    """Le detail s'accumule : une deuxieme camera qui voit bouger s'ajoute a la premiere,
    sans doublon, plutot que de remplacer ce qui etait deja note."""
    for key, value in meta.items():
      if isinstance(value, list):
        known = self.details.setdefault(key, [])
        known.extend(v for v in value if v not in known)
      else:
        self.details[key] = value

  def _meta(self) -> dict:
    meta = dict(self.details)
    meta.update({"time": self.started_at, "mono": self.started_mono, "boot_id": boot_id(),
                 "triggers": self.triggers, "frames": self.frames})
    return meta

  def tick(self, now: float) -> None:
    """Avance d'une image, et ferme l'evenement passe le delai sans declencheur."""
    if not self.recording:
      return
    self.index += 1
    # Un evenement qui dure se referme et laisse le suivant s'ouvrir : une nuit de recharge
    # avait produit un seul dossier de 3 h 16, inexploitable dans le lecteur comme sur le
    # disque. Ce qui continue reste enregistre, en morceaux lisibles.
    if now - self.opened > self.max_event_s or now - self.last_trigger > self.post_event_s:
      self.close()

  def _open(self, now: float) -> None:
    self.started_at, self.started_mono = time.time(), time.monotonic()
    self.opened = now          # meme base que les declencheurs, pour borner la duree
    self.path = event_path(self.root, self.started_at)
    os.makedirs(self.path, exist_ok=True)  # cree aussi le dossier du jour
    self.index, self.frames = 0, 0
    # Le drapeau avant tout le reste : c'est lui qui fait lever encoderd, et chaque
    # dixieme de seconde gagne est de la video en plus au debut de l'evenement.
    state.mark_recording()
    if self.video is not None:
      self.video.open(self.path)
    self._write_meta(self._meta())

    self._open_wav()

    # la pre-memoire part en indices negatifs : ce qui precede l'evenement
    for cam, buffered in self.buffers.items():
      for offset, jpeg in enumerate(buffered):
        self._write(cam, jpeg, offset - len(buffered))
      buffered.clear()

  def offer_audio(self, blocs) -> None:
    """Pendant un evenement le son part au fichier, sinon il alimente la memoire."""
    if not blocs:
      return
    if self.wav is not None:
      try:
        for bloc in blocs:
          self.wav.writeframes(bloc)
      except Exception:
        self._close_wav()
    else:
      self.audio.extend(blocs)

  def _open_wav(self) -> None:
    if self.path is None:
      return
    try:
      w = wave.open(os.path.join(self.path, "audio.wav"), "wb")
      w.setnchannels(1)
      w.setsampwidth(2)
      w.setframerate(AUDIO_RATE)
      for bloc in self.audio:        # les dix secondes qui precedent le declencheur
        w.writeframes(bloc)
      self.wav = w
    except Exception:
      self.wav = None

  def _close_wav(self) -> None:
    if self.wav is not None:
      try:
        self.wav.close()
      except Exception:
        pass
      self.wav = None

  def _write(self, cam: str, jpeg: bytes, index: int) -> None:
    assert self.path is not None
    name = "%s_%s%03d.jpg" % (cam, "m" if index < 0 else "", abs(index))
    try:
      with open(os.path.join(self.path, name), "wb") as f:
        f.write(jpeg)
      self.frames += 1
    except OSError:
      pass

  def _write_meta(self, meta: dict) -> None:
    assert self.path is not None
    try:
      with open(os.path.join(self.path, "meta.json"), "w") as f:
        json.dump(meta, f)
    except OSError:
      pass

  def close(self) -> str | None:
    if not self.recording:
      return None
    path = self.path
    self._close_wav()
    meta = self._meta()
    meta["closed"] = time.time()
    if self.video is not None:
      # Compte par camera : un zero signale que encoderd n'a pas eu le temps de se lever,
      # ou qu'il n'a pas demarre du tout.
      meta["hevc"] = self.video.close()
    state.clear_recording()
    self._write_meta(meta)
    self.path, self.triggers, self.details, self.index = None, [], {}, 0
    return path


def append_trace(row: dict, path: str = TRACE_PATH) -> None:
  """Ajoute une ligne au releve, et borne le fichier comme le journal du diagnostic.

  L'heure murale est fausse au reveil, d'ou mono et boot : l'analyse recale ensuite
  (voir sunnypilot/selfdrive/common/boot_time.py).
  """
  try:
    new_file = not os.path.exists(path)
    with open(path, "a") as f:
      if new_file:
        f.write(TRACE_HEADER)
      f.write("%.0f,%.1f,%s,%d,%.2f,%.2f,%d,%d\n" % (
        row["time"], row["mono"], row["boot"], row["voltage_mv"],
        row["power_w"], row["som_w"], row["recording"], row["events"]))
  except OSError:
    return

  try:
    if os.path.getsize(path) <= TRACE_MAX_BYTES:
      return
    with open(path) as f:
      lines = f.readlines()
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
      f.write(TRACE_HEADER)
      f.writelines(lines[-TRACE_KEEP_LINES:])
    os.replace(tmp, path)
  except OSError:
    pass


def read_json(path: str) -> dict:
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


class AudioWatch:
  """Ecoute continue du micro, avec memoire du son qui precede.

  arecord tourne en permanence et son flux brut est lu par un fil separe : a 2 Hz, la
  boucle principale ne viderait pas le tube assez vite pendant un encodage JPEG, et le
  son serait hache. Le fil ne fait que remplir une file ; tout le calcul reste dans la
  boucle.

  Le service audio d'openpilot (micd) ne tourne qu'en roulage et ne publie qu'un niveau,
  pas le son : on prend donc la carte son directement.
  """

  def __init__(self, ratio: float | None = None, floor: int | None = None,
               chunks: int = NOISE_CHUNKS):
    self.ratio = state.noise_ratio() if ratio is None else ratio
    self.floor = state.noise_floor() if floor is None else floor
    self.chunks = chunks
    self.streak = 0
    self.level = 0
    self.background = 0
    self.window: deque = deque(maxlen=NOISE_WINDOW)
    self.restarts = 0
    self.last_start = 0.
    self.queue: deque = deque(maxlen=int(AUDIO_PRE_ROLL * AUDIO_RATE / AUDIO_CHUNK) * 4)
    self.lock = threading.Lock()
    self.proc: subprocess.Popen | None = None
    self.stopped = False
    if state.mic_enabled():
      self._start(0.)

  def _start(self, now: float) -> None:
    self.last_start = now
    try:
      proc = subprocess.Popen(
        ["arecord", "-D", "hw:0,0", "-f", "S16_LE", "-r", str(AUDIO_RATE), "-c", "1", "-t", "raw"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    except Exception:
      # micro indisponible : l'etat le signale, la surveillance continue sans lui
      self.proc = None
      return
    self.proc = proc
    threading.Thread(target=self._read, args=(proc,), daemon=True).start()

  def check(self, now: float) -> None:
    """Suit l'interrupteur de l'ecran, et relance l'enregistreur s'il est mort.

    Au demarrage la carte son n'est pas toujours prete : arecord sort aussitot, et sans
    cette reprise le micro resterait muet jusqu'au prochain redemarrage, en silence.
    """
    if self.stopped:
      return

    if not state.mic_enabled():
      if self.proc is not None:
        self._terminate()      # coupe depuis l'ecran : on jette aussi ce qui restait
      return

    if self.proc is not None and self.proc.poll() is None:
      return
    if now - self.last_start < AUDIO_RETRY_S:
      return
    self.restarts += 1
    self._start(now)

  def _read(self, proc) -> None:
    taille = AUDIO_CHUNK * 2          # 16 bits par echantillon
    while proc.stdout is not None:
      bloc = proc.stdout.read(taille)
      if not bloc:
        break
      with self.lock:
        self.queue.append(bloc)

  def drain(self) -> list[bytes]:
    with self.lock:
      blocs = list(self.queue)
      self.queue.clear()
    return blocs

  def loud(self, blocs) -> int:
    """Niveau du passage le plus fort, ou 0 si rien ne rompt avec le fond du moment.

    Le fond est la mediane des trente dernieres secondes : une mediane ne se laisse pas
    entrainer par le bruit qu'on cherche justement a detecter, contrairement a une moyenne.
    Et il faut aussi depasser le plancher, sinon le silence complet ferait de chaque
    craquement une alerte.
    """
    pic = 0
    for bloc in blocs:
      ech = np.frombuffer(bloc, dtype=np.int16).astype(np.float32)
      niveau = int(np.sqrt(np.mean(ech * ech))) if len(ech) else 0
      self.level = niveau

      if len(self.window) >= NOISE_READY:
        fond = float(np.median(self.window))
        self.background = int(fond)
        seuil = max(fond * self.ratio, self.floor)
        if niveau > seuil:
          self.streak += 1
          pic = max(pic, niveau)
        else:
          self.streak = 0
      self.window.append(niveau)
    return pic if self.streak >= self.chunks else 0

  def _terminate(self) -> None:
    if self.proc is not None:
      try:
        self.proc.terminate()
      except Exception:
        pass
      self.proc = None
    with self.lock:
      self.queue.clear()

  def stop(self) -> None:
    self.stopped = True
    self._terminate()


class ShockDetector:
  """Un choc sur la carrosserie arrive au pare-brise, donc au comma.

  C'est le seul capteur qui puisse voir une voiture vous rentrer dedans sur un parking :
  le reseau de bord dort a ce moment-la, et aucun message de la voiture ne rapporte un
  impact. On compare chaque echantillon a une valeur de repos qui suit lentement la
  derive thermique, mais pas un choc.
  """

  def __init__(self, threshold: float | None = None, samples: int = SHOCK_SAMPLES):
    self.threshold = state.shock_threshold() if threshold is None else threshold
    self.samples = samples
    self.reference: float | None = None

  def update(self, magnitudes) -> float:
    """Ecart maximal au repos dans ce lot, ou 0 si rien ne ressort."""
    hits, peak = 0, 0.
    for magnitude in magnitudes:
      if self.reference is None:
        self.reference = magnitude
        continue
      gap = abs(magnitude - self.reference)
      self.reference += (magnitude - self.reference) * SHOCK_TRACKING
      if gap > self.threshold:
        hits += 1
        peak = max(peak, gap)
    return peak if hits >= self.samples else 0.


class CanWatch:
  """Traduit le bus en evenements comprehensibles, et ne retient que ce qui change.

  Le decodage passe par la DBC de la voiture, comme le reste d'openpilot. Si elle n'est pas
  disponible (autre modele, fichier absent), on retombe sur l'ancien comportement : le
  reveil du reseau seul fait evenement.
  """

  def __init__(self, dbc: str = CAN_DBC, bus: int = CAN_BUS):
    self.parser = None
    self.previous: dict[tuple[str, str], float] = {}
    # au demarrage le bus est silencieux depuis toujours : la premiere trame est un reveil,
    # quelle que soit la valeur de l'horloge monotone du moment
    self.last_frame_at = float("-inf")
    self.errors = 0
    try:
      from opendbc.can.parser import CANParser
      self.parser = CANParser(dbc, [(m, bus) for m in CAN_SIGNALS], bus)
    except Exception:
      # l'absence de decodeur se lit dans l'etat (Sentry.status), pas dans un journal que
      # personne n'ouvre la nuit ; la surveillance continue sur le reveil du reseau seul
      self.parser = None

  def changes(self, frames, mono_ns: int) -> list[str]:
    """Libelles des organes dont l'etat vient de changer."""
    if self.parser is None or not frames:
      return []

    try:
      self.parser.update([(mono_ns, [(f.address, bytes(f.dat), f.src) for f in frames])])
    except Exception:
      self.errors += 1
      return []

    changed = []
    for message, signals in CAN_SIGNALS.items():
      for signal, label in signals.items():
        # tant qu'un message n'a jamais ete recu, le decodeur renvoie une valeur par
        # defaut : la prendre pour un etat ferait un faux declenchement au premier reveil
        if not self.parser.ts_nanos[message][signal]:
          continue
        value = self.parser.vl[message][signal]
        was = self.previous.get((message, signal))
        self.previous[(message, signal)] = value
        if was is not None and value != was:
          changed.append(label)
    return changed

  def woke_up(self, now: float) -> bool:
    """Vrai quand le reseau reprend la parole apres un silence : un reveil, pas un bavardage."""
    reveil = now - self.last_frame_at > CAN_QUIET_S
    self.last_frame_at = now
    return reveil


def event_path(root: str, when: float) -> str:
  """Chemin d'un evenement : <root>/<AAAAMMJJ>/<AAAAMMJJ_HHMMSS>."""
  stamp = time.localtime(when)
  return os.path.join(root, time.strftime(DAY_FORMAT, stamp), time.strftime(EVENT_FORMAT, stamp))


def event_dirs(root: str = SENTRY_DIR) -> list[str]:
  """Les evenements, du plus ancien au plus recent.

  Un dossier dont le nom est une date seule (AAAAMMJJ) est un dossier de jour : ses enfants
  sont les evenements. Les autres sont des evenements ranges a plat, d'avant ce classement.
  """
  try:
    entries = sorted(os.listdir(root))
  except OSError:
    return []

  dirs = []
  for name in entries:
    path = os.path.join(root, name)
    if not os.path.isdir(path):
      continue
    if DAY_RE.fullmatch(name):
      try:
        dirs += [os.path.join(path, d) for d in sorted(os.listdir(path))
                 if os.path.isdir(os.path.join(path, d))]
      except OSError:
        continue
    else:
      dirs.append(path)
  return sorted(dirs, key=lambda d: os.path.getmtime(d))


def prune_empty_days(root: str = SENTRY_DIR) -> None:
  """Retire les dossiers de jour restes vides apres une purge ou un recalage."""
  try:
    entries = sorted(os.listdir(root))
  except OSError:
    return
  for name in entries:
    path = os.path.join(root, name)
    if DAY_RE.fullmatch(name) and os.path.isdir(path):
      try:
        os.rmdir(path)  # echoue si le dossier n'est pas vide, c'est voulu
      except OSError:
        pass


def prune(root: str = SENTRY_DIR, max_bytes: int | None = None, keep: str | None = None) -> list[str]:
  """Supprime les evenements les plus anciens au-dela du quota. Ne touche qu'a SENTRY_DIR,
  jamais aux trajets : ceux-la ont leur propre nettoyage (system/loggerd/deleter.py)."""
  max_bytes = state.max_bytes() if max_bytes is None else max_bytes
  dirs = event_dirs(root)
  sizes = {d: dir_size(d) for d in dirs}
  total = sum(sizes.values())
  removed = []
  for d in dirs:
    if total <= max_bytes:
      break
    if d == keep:
      continue
    try:
      shutil.rmtree(d)
    except OSError:
      continue
    total -= sizes[d]
    removed.append(d)
  if removed:
    prune_empty_days(root)
  return removed


def recalibrate_events(root: str = SENTRY_DIR) -> list[tuple[str, str]]:
  """Renomme les evenements dates par une horloge pas encore recalee.

  Le nom du dossier vient de l'heure murale, fausse au reveil. meta.json porte le temps
  monotone et l'identifiant de demarrage : tant qu'on est dans le meme demarrage, on
  retrouve l'heure reelle (voir sunnypilot/selfdrive/common/boot_time.py).
  """
  if not clock_is_set():
    return []

  renamed = []
  current_boot = boot_id()
  for path in event_dirs(root):
    meta = read_json(os.path.join(path, "meta.json"))
    mono, boot = meta.get("mono"), meta.get("boot_id")
    if mono is None or boot != current_boot:
      continue

    corrected = real_time(mono)
    if abs(corrected - meta.get("time", 0)) <= TIME_SLACK:
      continue

    target = event_path(root, corrected)
    if os.path.exists(target):
      continue
    try:
      os.makedirs(os.path.dirname(target), exist_ok=True)
      os.rename(path, target)
      os.utime(target, (corrected, corrected))  # l'ordre de purge suit la date des dossiers
    except OSError:
      continue
    meta["time"] = corrected
    try:
      with open(os.path.join(target, "meta.json"), "w") as f:
        json.dump(meta, f)
    except OSError:
      pass
    renamed.append((path, target))
  if renamed:
    prune_empty_days(root)  # le jour d'origine peut s'etre vide
  return renamed


def last_event_time(root: str = SENTRY_DIR) -> float | None:
  dirs = event_dirs(root)
  if not dirs:
    return None
  meta = read_json(os.path.join(dirs[-1], "meta.json"))
  return meta.get("time") or os.path.getmtime(dirs[-1])


class VoltageWatchdog:
  """S'arreter avant d'avoir vide la batterie : hors contact, elle ne se recharge pas."""

  def __init__(self, minimum_mv: int, duration: float = LOW_VOLTAGE_S):
    self.minimum_mv, self.duration = minimum_mv, duration
    self.since: float | None = None

  def update(self, voltage_mv: float, now: float) -> bool:
    """Vrai quand la tension est restee trop basse assez longtemps."""
    if not voltage_mv or voltage_mv >= self.minimum_mv:
      self.since = None
      return False
    if self.since is None:
      self.since = now
    return (now - self.since) >= self.duration


class Sentry:
  """Etat de la surveillance, sans dependance aux cameras ni au CAN : les images et les
  trames lui sont donnees par la boucle principale, ce qui permet de la tester seule."""

  def __init__(self, root: str = SENTRY_DIR):
    self.video = HevcWriter()
    self.recorder = EventRecorder(root, video=self.video)
    self.motion = {cam: MotionDetector(cam) for cam in MOTION_CAMERAS}
    self.can = CanWatch()
    self.shock = ShockDetector()
    self.audio = AudioWatch()
    self.watchdog = VoltageWatchdog(state.min_voltage_mv())
    self.root = root
    self.voltage_mv = 0.
    self.current_ma = 0.
    self.power_w = 0.
    self.som_w = 0.
    self.last_frame = 0.
    self.stop_reason: str | None = None
    self.disk_full = False

  def armed(self) -> bool:
    return state.is_armed()

  def check_stop(self, ignition: bool, voltage_mv: float, now: float) -> str | None:
    """Trois facons de s'arreter : le moteur demarre, la batterie faiblit, ou l'ecran desarme."""
    self.voltage_mv = voltage_mv
    if ignition:
      self.stop_reason = "ignition"
    elif self.watchdog.update(voltage_mv, now):
      self.stop_reason = "voltage"
    elif not self.armed():
      self.stop_reason = "disarmed"
    return self.stop_reason

  def on_boot(self, now: float, power_cut: bool) -> None:
    """Un demarrage alors que la sentinelle veillait merite d'etre filme.

    Debrancher le comma est la premiere chose a faire pour le faire taire : au
    rebranchement il repart en veille, et enregistre aussitot celui qui est devant.
    power_cut distingue la coupure franche du redemarrage voulu a l'armement.
    """
    self.recorder.trigger("boot", now, {"power_cut": power_cut})

  def on_can(self, now: float, frames, mono_ns: int) -> None:
    """Deux raisons d'enregistrer, et une seule ligne entre les deux.

    Un organe qui change d'etat -- porte, coffre, capot, poignee, telecommande -- veut dire
    que quelqu'un touche la voiture, et on sait dire lequel. Le reseau qui se reveille apres
    un silence veut dire quelque chose aussi, une fois. Mais un reseau deja eveille qui
    bavarde ne veut rien dire du tout : c'est ce qui avait enregistre une nuit de recharge
    entiere.
    """
    labels = self.can.changes(frames, mono_ns)
    reveil = self.can.woke_up(now)
    if labels:
      self.recorder.trigger("can", now, {"can_signals": labels})
    elif reveil:
      self.recorder.trigger("can", now, {"can_buses": sorted({f.src for f in frames}), "can_wake": True})

  def on_audio(self, now: float) -> None:
    """Le micro est le seul temoin d'une vitre qui cede : elle ne bouge pas la voiture et
    ne dit rien au bus."""
    self.audio.check(now)
    blocs = self.audio.drain()
    niveau = self.audio.loud(blocs)
    if niveau:
      self.recorder.trigger("noise", now, {"noise_rms": niveau,
                                          "noise_background": self.audio.background})
    self.recorder.offer_audio(blocs)

  def on_accel(self, now: float, vectors) -> None:
    """Secousse ressentie par l'appareil : choc, remorquage, quelqu'un qui s'appuie."""
    peak = self.shock.update(math.sqrt(x * x + y * y + z * z) for x, y, z in vectors)
    if peak:
      self.recorder.trigger("shock", now, {"shock_ms2": round(peak, 2)})

  def on_frames(self, frames: dict, now: float) -> None:
    """frames : prefixe de camera -> (plan Y, fonction rendant le JPEG)."""
    for cam, (y, _) in frames.items():
      if cam in self.motion and self.motion[cam].update(y):
        self.recorder.trigger("motion", now, {"motion_cameras": [cam]})

    if self.disk_full:
      return
    for cam, (_, jpeg) in frames.items():
      self.recorder.offer(cam, jpeg())
    self.recorder.tick(now)
    self.last_frame = now

  def trace_row(self) -> dict:
    """Une ligne de releve : ce que la voiture fournit, ce que l'appareil consomme."""
    return {"time": time.time(), "mono": time.monotonic(), "boot": boot_id()[:8],
            "voltage_mv": self.voltage_mv, "power_w": self.power_w, "som_w": self.som_w,
            "recording": int(self.recorder.recording), "events": len(event_dirs(self.root))}

  def status(self) -> dict:
    return {"armed": self.armed(), "recording": self.recorder.recording,
            "power_w": self.power_w, "som_w": self.som_w,
            "triggers": list(self.recorder.triggers),
            "motion_cameras": list(self.recorder.details.get("motion_cameras") or []), "voltage_mv": self.voltage_mv,
            "can_signals": list(self.recorder.details.get("can_signals") or []),
            "can_decoder": self.can.parser is not None, "can_errors": self.can.errors,
            "shock_ms2": self.recorder.details.get("shock_ms2"),
            "noise_rms": self.recorder.details.get("noise_rms"),
            "microphone": self.audio.proc is not None and self.audio.proc.poll() is None,
            "noise_level": self.audio.level, "noise_background": self.audio.background,
            "audio_restarts": self.audio.restarts,
            "min_voltage_mv": self.watchdog.minimum_mv, "bytes": dir_size(self.root),
            "events": len(event_dirs(self.root)), "last_event": last_event_time(self.root),
            "disk_full": self.disk_full, "stop_reason": self.stop_reason,
            "time": time.time(), "mono": time.monotonic(), "boot_id": boot_id()}


def finish(sentry) -> bool:
  """Fermeture propre. Retourne True s'il faut eteindre l'appareil.

  Le marqueur est retire ici : un arret ordonne, redemarrage ou extinction, ne doit pas
  passer pour une coupure de courant au demarrage suivant. Seule une veille interrompue
  net laisse le marqueur derriere elle.
  """
  sentry.audio.stop()
  sentry.recorder.close()
  sentry.video.stop()
  state.clear_recording()
  state.clear_running()
  if sentry.stop_reason in ("ignition", "voltage"):
    state.disarm()
  write_status(sentry.status())
  return sentry.stop_reason == "voltage"


def main() -> None:
  import openpilot.cereal.messaging as messaging
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal.visionipc import VisionStreamType

  from openpilot.common.params import Params
  from openpilot.common.realtime import Ratekeeper
  from openpilot.common.hardware import HARDWARE
  from openpilot.system.loggerd.config import get_available_percent

  def screen_off() -> None:
    """A reaffirmer, pas a poser une fois : quand l'armement se fait sans redemarrage,
    l'interface est encore en train de s'arreter et rallume le retroeclairage apres nous."""
    try:
      HARDWARE.set_screen_brightness(0)
    except Exception:
      pass

  screen_off()

  def read_power(voltage_mv: float, current_ma: float) -> tuple[float, float]:
    """Puissance tiree de la voiture, et part du seul calculateur.

    Le capteur que lit openpilot (/sys/class/hwmon/hwmon1/power1_input) n'existe pas sur
    mici et rend 0 : on calcule donc la puissance cote voiture a partir de la tension et
    du courant rapportes par le panda, verifies a 2,56 W veille armee contre 2,05 W au
    repos. La difference avec la part du calculateur donne le cout des cameras.
    """
    try:
      som = HARDWARE.get_som_power_draw() or 0.
    except Exception:
      som = 0.
    try:
      total = HARDWARE.get_current_power_draw() or 0.
    except Exception:
      total = 0.
    if not total:
      total = voltage_mv * current_ma / 1e6
    return total, som

  sentry = Sentry()
  sentry.video.start()   # les fils de lecture des flux encodes, inutiles aux tests
  # marqueur laisse en place par la veille precedente = elle ne s'est pas arretee d'elle-meme
  power_cut = state.was_running()
  state.mark_running()
  # Un drapeau laisse par une veille coupee net garderait encoderd en marche pour rien.
  state.clear_recording()
  sentry.on_boot(time.monotonic(), power_cut)

  sm = messaging.SubMaster(["can", "pandaStates", "peripheralState"])
  # l'accelerometre publie a 105 Hz : une prise conflatee n'en garderait qu'un echantillon
  # sur cinquante, et un choc dure moins que cela
  accel_sock = messaging.sub_sock("accelerometer", conflate=False)
  clients = {cam: VisionIpcClient("camerad", getattr(VisionStreamType, stream), True)
             for cam, stream in CAMERAS.items()}

  stopping = False

  def on_signal(*_):
    """Le manager arrete le service par un signal : on sort de la boucle pour passer
    par la fermeture propre, au lieu de mourir en laissant le marqueur."""
    nonlocal stopping
    stopping = True

  signal.signal(signal.SIGINT, on_signal)
  signal.signal(signal.SIGTERM, on_signal)

  recalibrated = False
  last_status = last_prune = last_trace = 0.
  rk = Ratekeeper(2.0, print_delay_threshold=None)

  while not stopping:
    now = time.monotonic()
    sm.update(0)

    ignition = any(ps.ignitionLine or ps.ignitionCan for ps in sm["pandaStates"]) if sm.updated["pandaStates"] else False
    if sm.updated["peripheralState"]:
      voltage, sentry.current_ma = sm["peripheralState"].voltage, sm["peripheralState"].current
    else:
      voltage = sentry.voltage_mv
    if sentry.check_stop(ignition, voltage, now):
      break

    if sm.updated["can"] and len(sm["can"]):
      sentry.on_can(now, sm["can"], sm.logMonoTime["can"])

    sentry.on_audio(now)

    secousses = [m.accelerometer.acceleration.v for m in messaging.drain_sock(accel_sock)]
    if secousses:
      sentry.on_accel(now, [v for v in secousses if len(v) == 3])

    if now - sentry.last_frame >= FRAME_INTERVAL:
      sentry.disk_full = get_available_percent(100.) < MIN_FREE_PERCENT
      frames = {}
      for cam, client in clients.items():
        if not client.is_connected() and not client.connect(False):
          continue
        buf = client.recv(20)
        if buf is None or len(buf.data) == 0:   # buf.data est un memoryview sur l'appareil
          continue
        frames[cam] = (extract_y(buf), lambda b=buf: encode_jpeg(b))
      if frames:
        sentry.on_frames(frames, now)

    if now - last_prune > 60.:
      prune(sentry.root, keep=sentry.recorder.path)
      last_prune = now
      if not recalibrated:
        recalibrated = bool(recalibrate_events(sentry.root)) or clock_is_set()

    if now - last_trace > TRACE_INTERVAL:
      sentry.power_w, sentry.som_w = read_power(sentry.voltage_mv, sentry.current_ma)
      append_trace(sentry.trace_row())
      screen_off()
      last_trace = now

    if now - last_status > 5.:
      write_status(sentry.status())
      screen_off()
      last_status = now

    rk.keep_time()

  if finish(sentry):
    # hors contact la batterie ne se recharge pas : on rend la main avant de la vider
    Params().put_bool("DoShutdown", True)


if __name__ == "__main__":
  main()
