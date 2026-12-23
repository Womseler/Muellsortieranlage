import os
import sys
import subprocess
from pathlib import Path
import urllib.request
import time
from datetime import datetime
from collections import deque
import cv2
import numpy as np
import serial
from serial.tools import list_ports
from ultralytics import YOLO
from solarsort_wagen import Wagen, MATERIAL, antrieb_text
from solarsort_bandzyklus import Bandzyklus
from solarsort_dashboard import (treffer_seite, treffer_band, zeichne_bandbedienung,
                                 zeichne_navigation, zeichne_rc_dashboard)
from solarsort_gps_dashboard import GpsDashboard
from solarsort_kamera import Kamera

# =========================================================
# GRUNDEINSTELLUNGEN
# =========================================================
CAMERA_ID = 1          # Startindex. In der Sortieransicht mit F wechseln.
MEGA_PORT = "COM4"     # <--- HIER COM-Port deines Arduino Mega einstellen
BAUD_RATE = 115200
MEGA_FW_TAG = "V6.0-RC"  # Beide Seiten muessen dieselbe Protokoll-Version verwenden.
START_MODELL = "CLF"   # "CLF" (Classification) oder "DET" (Object Detection)

PROJEKT = Path(__file__).resolve().parent
os.chdir(PROJEKT)
TRAIN_SCRIPT = PROJEKT / "train_model.py"
TRAINIERT = PROJEKT / "modelle" / "muell_classification_trainiert.pt"
TRAIN_LOG = PROJEKT / "training_ergebnisse" / "training.log"
train_prozess = None

# =========================================================
# 1. ORDNERSTRUKTUR & MODELLE AUTOMATISCH VORBEREITEN
# =========================================================
klassen_liste = ["paper", "plastic", "metal", "glass", "cardboard"]
for split in ["train", "val"]:
    for cls in klassen_liste:
        os.makedirs(f"mein_datensatz/{split}/{cls}", exist_ok=True)

model_files = {
    "CLF": ("muell_classification.pt", "https://huggingface.co/SoyoKaze83/trashnet-clf/resolve/main/weights/yolov8.pt"),
    "DET": ("muell_detection.pt", "https://raw.githubusercontent.com/gianlucasposito/YOLO-Waste-Detection/main/best_model.pt")
}

loaded_models = {}


def hole_modell(typ):
    if typ not in loaded_models:
        datei, url = model_files[typ]
        if not os.path.exists(datei):
            print(f"Lade {datei} herunter...")
            urllib.request.urlretrieve(url, datei)
        loaded_models[typ] = YOLO(datei)
    return loaded_models[typ]

# Bereits trainiertes Modell beim Start wiederverwenden
if TRAINIERT.is_file():
    try:
        kandidat = YOLO(str(TRAINIERT))
        if kandidat.task != "classify":
            raise ValueError("Kein Klassifikationsmodell")
        loaded_models["CLF"] = kandidat
        print("Trainiertes Modell geladen:", TRAINIERT)
    except Exception as fehler:
        print("Trainiertes Modell nicht geladen, Original bleibt aktiv:", fehler)

aktueller_modus = START_MODELL

box_mapping = {
    "paper": 1, "cardboard": 1,
    "plastic": 2,
    "metal": 3,
    "glass": 4, "trash": 4, "waste": 4
}

box_namen = {1: "BOX 1: PAPIER", 2: "BOX 2: PLASTIK", 3: "BOX 3: METALL", 4: "BOX 4: RESTMUELL"}
wagen = Wagen(PROJEKT / "wagen_config.json")
gps_seite = GpsDashboard(wagen, PROJEKT / "gps_route.json")
FENSTER = "Muell-Sortierer Control Center"
seite_aktiv = 0
mega_stop_seit = 0.0
box_farben = {
    1: (235, 170, 50),   # Hellblau
    2: (0, 210, 255),    # Gelb
    3: (200, 200, 200),  # Silber
    4: (90, 90, 235)     # Rot
}

# Tasten 1-5 für den schnellen Datensatz-Sammler
sammel_tasten = {
    ord('1'): "paper",
    ord('2'): "plastic",
    ord('3'): "metal",
    ord('4'): "glass",
    ord('5'): "cardboard"
}

# =========================================================
# 2. DASHBOARD- & STEUERUNGS-VARIABLEN
# =========================================================
roi_scale = 0.50       # Größe der Scan-Zone (steuerbar mit + / -)
roi_offset_x = 0.0     # Verschiebung Links/Rechts (steuerbar mit A / D)
roi_offset_y = 0.0     # Verschiebung Oben/Unten (steuerbar mit W / S)
min_conf = 0.45        # Mindest-Sicherheit für Sortierung (steuerbar mit O / P)

mega = None
mega_online = False
mega_ready = False
mega_firmware_alt = False  # Schutz gegen alte Arduino-Sketches mit Zeitsteuerung.
mega_buffer = ""
mega_letzte_antwort = "Nicht verbunden"
mega_verbunden_seit = 0.0
mega_letzte_status_anfrage = 0.0
AUTO_FOTO_ORDNER = PROJEKT / "automatische_scans"
AUTO_FOTO_ORDNER.mkdir(exist_ok=True)

# Automatische Aufnahmen werden im Scanarchiv gespeichert.
band_phase = "OFFLINE"
auto_fotos_anzahl = 0
letztes_auto_foto = "Noch kein automatisches Foto"

# Integrierte serielle Konsole; verwendet DIESELBE COM4-Verbindung wie die App.
# Im Konsolenmodus werden Tastatureingaben NICHT als Dashboard-Hotkeys gewertet.
konsole_offen = False
konsole_eingabe = ""
konsole_log = deque(maxlen=100)


def konsole_schreibe(richtung, nachricht):
    """Zeilen fuer die Ausgabe im Dashboard sammeln."""
    zeit = datetime.now().strftime("%H:%M:%S")
    text = str(nachricht).replace("\r", " ").replace("\n", " ")
    # OpenCV Hershey-Schrift unterstuetzt kein UTF-8. Lesbare Umschreibung.
    for a, b in (("ä", "ae"), ("ö", "oe"), ("ü", "ue"),
                 ("Ä", "Ae"), ("Ö", "Oe"), ("Ü", "Ue"), ("ß", "ss")):
        text = text.replace(a, b)
    text = text.encode("ascii", errors="replace").decode("ascii")
    vorlauf = f"{zeit} {richtung}: "
    if not text:
        konsole_log.append(vorlauf)
    else:
        for i in range(0, len(text), 105):
            konsole_log.append(vorlauf + text[i:i + 105])


def konsolen_taste_bearbeiten(taste):
    """Konsoleneingabe: ESC schliessen, ENTER senden, BACKSPACE loeschen."""
    global konsole_offen, konsole_eingabe, status_meldung
    if taste == 27:  # ESC
        konsole_offen = False
        konsole_eingabe = ""
    elif taste in (10, 13):  # ENTER
        befehl = konsole_eingabe.strip().upper()
        konsole_eingabe = ""
        if not befehl:
            return
        if not mega_online or mega is None:
            konsole_schreibe("INFO", "Mega ist offline. Mit ESC zurueck, dann E verbinden.")
            status_meldung = "COM4 nicht verbunden - mit [E] verbinden."
        elif befehl.startswith("RC_"):
            status_meldung = "RC-Zyklusbefehle werden von der App vergeben."
        elif zyklus.aktiv and befehl in {"STOP", "BAND_STOP", "AUS"}:
            zyklus.stoppe("Bandautomatik und Wagen gestoppt.")
            if befehl == "AUS":
                sende_an_mega("AUS")
            status_meldung = zyklus.meldung
        elif (zyklus.aktiv or wagen.blockiert_band()) and befehl not in {"STOP", "STATUS", "SENSOR", "HILFE"}:
            status_meldung = "Wagenauftrag aktiv oder unklar: Mega-Bewegung gesperrt."
        elif not sende_an_mega(befehl):
            konsole_schreibe("FEHLER", f"Befehl {befehl} nicht gesendet")
            status_meldung = "Senden an Mega fehlgeschlagen."
        else:
            status_meldung = f"Seriell gesendet: {befehl}"
    elif taste in (8, 127):  # BACKSPACE
        konsole_eingabe = konsole_eingabe[:-1]
    elif 32 <= taste <= 126 and len(konsole_eingabe) < 72:
        konsole_eingabe += chr(taste)


def zeichne_serielle_konsole(bild):
    """Einblendung NUR bei [C], kein zusaetzliches Fenster."""
    x1, y1, x2, y2 = 90, 92, 1190, 664
    cv2.rectangle(bild, (x1, y1), (x2, y2), (24, 27, 31), -1)
    cv2.rectangle(bild, (x1, y1), (x2, y2), (80, 170, 125), 2)
    cv2.putText(bild, "SERIELLE KONSOLE  |  ARDUINO MEGA  |  COM4 / 115200",
                (x1 + 20, y1 + 38), cv2.FONT_HERSHEY_SIMPLEX, 0.68,
                (240, 240, 240), 2)
    zustand = "ONLINE" if mega_online and mega_ready else ("VERBINDUNG OFFEN" if mega_online else "OFFLINE")
    cv2.putText(bild, f"Status: {zustand}   |   [ENTER] Senden   [ESC] Schliessen",
                (x1 + 20, y1 + 68), cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                (110, 230, 145), 1)
    cv2.line(bild, (x1 + 18, y1 + 84), (x2 - 18, y1 + 84), (65, 75, 75), 1)

    sichtbare_zeilen = list(konsole_log)[-13:]
    for i, zeile in enumerate(sichtbare_zeilen):
        farbe = (200, 222, 215)
        if " TX: " in zeile:
            farbe = (110, 218, 175)
        elif " FEHLER: " in zeile:
            farbe = (105, 120, 245)
        cv2.putText(bild, zeile[:116], (x1 + 22, y1 + 113 + i * 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, farbe, 1)

    cv2.rectangle(bild, (x1 + 18, y2 - 76), (x2 - 18, y2 - 36), (12, 15, 19), -1)
    cv2.rectangle(bild, (x1 + 18, y2 - 76), (x2 - 18, y2 - 36), (70, 80, 90), 1)
    cv2.putText(bild, "> " + konsole_eingabe + "_", (x1 + 30, y2 - 49),
                cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 255), 1)
    cv2.putText(bild, "Beispiele: STATUS | SENSOR | MANUELL | ACHSE 1 | PLUS | KISTEN",
                (x1 + 20, y2 - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.43,
                (170, 180, 180), 1)



def verbinde_mega():
    """COM-Port bewusst oeffnen; Erfolg erst nach Arduino-Antwort bestaetigen."""
    global mega, mega_online, mega_ready, mega_firmware_alt, mega_buffer, band_phase
    global status_meldung
    global mega_verbunden_seit, mega_letzte_status_anfrage, mega_stop_seit
    mega_stop_seit = 0.0
    if mega is not None:
        try:
            mega.close()
        except Exception:
            pass
        mega = None
    try:
        mega = serial.Serial(MEGA_PORT, BAUD_RATE, timeout=0, write_timeout=0.4)
        mega_online = True
        mega_ready = False
        mega_firmware_alt = False
        mega_buffer = ""
        mega_verbunden_seit = time.monotonic()
        mega_letzte_status_anfrage = 0.0
        band_phase = "START"
        status_meldung = f"COM-Port {MEGA_PORT} geoeffnet. Warte auf Antwort vom Mega..."
        print("MEGA:", status_meldung)
        konsole_schreibe("INFO", status_meldung)
        return True
    except (serial.SerialException, OSError) as fehler:
        mega = None
        mega_online = False
        mega_ready = False
        mega_firmware_alt = False
        band_phase = "OFFLINE"
        ports = ", ".join(port.device for port in list_ports.comports()) or "keine"
        status_meldung = f"Port {MEGA_PORT} nicht verfuegbar: {fehler}"
        print("MEGA-VERBINDUNGSFEHLER:", status_meldung)
        konsole_schreibe("FEHLER", status_meldung)
        print("Erkannte COM-Ports:", ports)
        return False


def sende_an_mega(befehl):
    """Zeilenorientiertes Protokoll, 115200 Baud."""
    global mega_online, mega_stop_seit
    if befehl not in {"STATUS", "SENSOR", "HILFE"}:
        mega_stop_seit = 0.0
    if not mega_online or mega is None:
        return False
    try:
        mega.write((befehl + "\n").encode("ascii"))
        if not befehl.startswith("RC_KEEP "):
            konsole_schreibe("TX", befehl)
        return True
    except (serial.SerialException, OSError) as fehler:
        print("Serieller Fehler:", fehler)
        mega_online = False
        return False


def lese_mega_zeilen():
    """Nicht blockieren; empfangene Zeilen einzeln zurueckgeben."""
    global mega_buffer, mega_online
    if not mega_online or mega is None:
        return []
    try:
        anzahl = mega.in_waiting
        if anzahl:
            mega_buffer += mega.read(min(anzahl, 2048)).decode("utf-8", errors="replace")
            # Bei defektem/rauschendem Anschluss keinen unbegrenzten Puffer bilden.
            mega_buffer = mega_buffer[-4096:]
        zeilen = []
        while "\n" in mega_buffer:
            zeile, mega_buffer = mega_buffer.split("\n", 1)
            zeilen.append(zeile.strip())
        return zeilen
    except (serial.SerialException, OSError) as fehler:
        print("Serielle Verbindung verloren:", fehler)
        mega_online = False
        return []


zyklus = Bandzyklus(wagen, sende_an_mega)

historie = deque(maxlen=4)
box_counter = {1: 0, 2: 0, 3: 0, 4: 0}
top3_probs = [("Warte...", 0.0), ("---", 0.0), ("---", 0.0)]

letztes_scan_bild = np.full((210, 210, 3), (25, 25, 25), dtype=np.uint8)
cv2.putText(letztes_scan_bild, "KEIN SCAN", (45, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (90, 90, 90), 2)

letzte_box_nr = 0
letzte_inferenz_ms = 0.0
flash_timer = 0
status_meldung = "Bereit. Nutze [W/A/S/D] & [+/-] zum Ausrichten der Scan-Zone."


def zaehle_datensatz():
    """Zählt live, wie viele Trainingsbilder pro Klasse bereits im Ordner liegen."""
    counts = {}
    for cls in klassen_liste:
        n_train = len(os.listdir(f"mein_datensatz/train/{cls}"))
        n_val = len(os.listdir(f"mein_datensatz/val/{cls}"))
        counts[cls] = n_train + n_val
    return counts


datensatz_counter = zaehle_datensatz()


def genug_bilder():
    endungen = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
    for klasse in klassen_liste:
        for split, minimum in (("train", 5), ("val", 1)):
            ordner = PROJEKT / "mein_datensatz" / split / klasse
            if not ordner.is_dir():
                return False
            bilder = sum(p.is_file() and p.suffix.lower() in endungen for p in ordner.iterdir())
            if bilder < minimum:
                return False
    return True

def zeichne_hud_rahmen(img, x1, y1, x2, y2, farbe, laenge=26, dicke=3):
    cv2.rectangle(img, (x1, y1), (x2, y2), (0, 140, 0), 1)
    cv2.line(img, (x1, y1), (x1 + laenge, y1), farbe, dicke)
    cv2.line(img, (x1, y1), (x1, y1 + laenge), farbe, dicke)
    cv2.line(img, (x2, y1), (x2 - laenge, y1), farbe, dicke)
    cv2.line(img, (x2, y1), (x2, y1 + laenge), farbe, dicke)
    cv2.line(img, (x1, y2), (x1 + laenge, y2), farbe, dicke)
    cv2.line(img, (x1, y2), (x1, y2 - laenge), farbe, dicke)
    cv2.line(img, (x2, y2), (x2 - laenge, y2), farbe, dicke)
    cv2.line(img, (x2, y2), (x2, y2 - laenge), farbe, dicke)
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    cv2.line(img, (cx - 8, cy), (cx + 8, cy), farbe, 1)
    cv2.line(img, (cx, cy - 8), (cx, cy + 8), farbe, 1)


# =========================================================
# 3. HAUPTSCHLEIFE
# =========================================================
# Die Verbindung wird automatisch versucht. Bei besetztem COM-Port
# den Arduino-IDE-Serial-Monitor schliessen und [E] zum Neuversuch druecken.
def wagen_bedienen(taste):
    global status_meldung, band_phase, aktueller_modus
    if zyklus.aktiv:
        if taste == ord('k'):
            zyklus.stoppe("Gesamt-STOPP. Bandautomatik und Wagen angehalten.")
            band_phase = "STOP_ANGEFORDERT"
            status_meldung = zyklus.meldung
        else:
            status_meldung = "Bandautomatik verwaltet die Wagenauftraege. K stoppt den Zyklus."
        return
    if taste == ord('k'):
        if mega_online:
            sende_an_mega("STOP")
            band_phase = "STOP_ANGEFORDERT"
        status_meldung = wagen.aktion("stop")
    elif taste == ord('j'):
        ziel = wagen.naechstes_ziel()
        status_meldung = f"Wagenziel: Box {ziel}." if ziel else "Kein Wagenziel ausgewaehlt."
    elif taste == ord('h'):
        status_meldung = wagen.aktion("home")
    elif taste == ord('b'):
        if not mega_online or not mega_ready or mega_firmware_alt:
            status_meldung = "Fuer die Automatik den Mega mit V6.0-RC verbinden."
        elif train_prozess is not None:
            status_meldung = "KI-Training laeuft. Automatik danach starten."
        elif kamera.stand()[0] is None:
            status_meldung = "Kein Kamerabild. In der Sortieransicht mit N neu verbinden oder mit F wechseln."
        else:
            status_meldung = zyklus.start()
            if zyklus.aktiv:
                aktueller_modus = "CLF"
    elif taste == ord('v'):
        status_meldung = wagen.aktion("direkt")
    elif taste == ord('g'):
        if train_prozess is not None:
            status_meldung = "Waerend des Trainings keine Wagenabfahrt."
        elif mega_online and (not mega_ready or mega_firmware_alt):
            status_meldung = "Wagenabfahrt gesperrt: Erst richtige Mega-Firmware bestaetigen."
        elif mega_online and (band_phase != "STOP" or time.monotonic()-mega_stop_seit > 20):
            sende_an_mega("STOP")
            band_phase = "STOP_ANGEFORDERT"
            status_meldung = "Mega-STOPP angefordert. Rueckmeldung abwarten, Arm/Bahn visuell pruefen, dann G erneut."
        else:
            status_meldung = wagen.aktion("start")
    elif taste == ord('u'):
        status_meldung = wagen.aktion("dump")


def zeige_seite(seite):
    global seite_aktiv
    if seite != seite_aktiv:
        seite_aktiv = seite
        wagen.energie_anzeigen(seite == 1)
        wagen.gps_anzeigen(seite == 2)


def navigations_klick(ereignis, x, y, flags, _param):
    if konsole_offen:
        return
    if ereignis == cv2.EVENT_LBUTTONUP:
        seite = treffer_seite(x, y)
        if seite is not None:
            zeige_seite(seite)
            return
        taste = treffer_band(seite_aktiv, x, y)
        if taste is not None:
            wagen_bedienen(taste)
            return
    if seite_aktiv == 2:
        gps_seite.maus(ereignis, x, y, flags, zyklus.aktiv or wagen.blockiert_band())


def zeichne_wagen(bild):
    daten, online, fehler = wagen.status()
    phase = daten.get("phase", "OFFLINE")
    col = (126, 223, 171) if online and phase != "FEHLER" else (110, 150, 247)
    cv2.rectangle(bild, (20, 751), (1260, 914), (36, 36, 40), -1)
    cv2.line(bild, (20, 751), (1260, 751), (0, 180, 100), 2)
    ziel = zyklus.box if zyklus.aktiv else wagen.ziel
    zieltext = f"Box {ziel}: {MATERIAL[ziel]}" if ziel in MATERIAL else "Kein Ziel"
    kopf = f"WAGEN  |  {'ONLINE' if online else 'OFFLINE'}  |  {phase}  |  {zieltext}"
    cv2.putText(bild, kopf, (35, 782), cv2.FONT_HERSHEY_SIMPLEX, .63, col, 1)
    roh = daten.get("line", [0,0,0])
    spur = f"{roh[0]}/{roh[1]}/{roh[2]}  Maske {format(daten.get('bits',0), '03b')}" if daten.get("sensor_fresh") else "--"
    mulde = ("unten" if daten.get("down") else "nicht unten") if online else "--"
    antrieb = antrieb_text(daten) if online else "--"
    zeile = f"Antrieb: {antrieb}   Modus: {daten.get('mode','--')}   Mulde: {mulde}   L/M/R: {spur}   GPS: {daten.get('gps','--')}"
    cv2.putText(bild, zeile, (35, 810), cv2.FONT_HERSHEY_SIMPLEX, .49, (215,215,215), 1)
    aktion = fehler or daten.get("info", "Mit dem WLAN SolarSort-Wagen verbinden.")
    cv2.putText(bild, str(aktion)[:132], (35, 837), cv2.FONT_HERSHEY_SIMPLEX, .49, col, 1)
    hinweis = "[H] Startpunkt  [J] Ziel  [G] Beladen/Bahn frei: los  [U] Kippe frei  [K] Gesamt-STOPP"
    if daten.get("profil") in ("DIREKT", "BOX"):
        hinweis = "Vollautomatik: Wagen an die Basis, STOPP -> [H] -> LINIE -> [B]   |   [J/G] Einzelauftrag  [V] Direktfahrt"
    elif daten.get("api") == 3:
        hinweis = "[TAB] RC-Car-Dashboard   [K] Gesamt-STOPP"
    cv2.putText(bild, hinweis, (35, 865), cv2.FONT_HERSHEY_SIMPLEX, .47, (220,220,220), 1)
    if not mega_online:
        cv2.putText(bild, "Mega offline: Vor Wagenabfahrt Band und Arm separat sichern.",
                    (35, 892), cv2.FONT_HERSHEY_SIMPLEX, .46, (180,192,232), 1)
    elif wagen.blockiert_band():
        cv2.putText(bild, "Wagenauftrag aktiv/unklar. Bandstart und Mega-Bewegung gesperrt.",
                    (35, 892), cv2.FONT_HERSHEY_SIMPLEX, .46, (180,192,232), 1)
    zeichne_bandbedienung(bild, 0, zyklus.aktiv)


kamera = Kamera(CAMERA_ID)
try:
    cv2.namedWindow(FENSTER, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(FENSTER, navigations_klick)
    verbinde_mega()
    while True:
        wagen.tick()
        frame, kamera_meldung, fps = kamera.stand()
        kamera_ok = frame is not None
        if not kamera_ok:
            # App/STOPP auch ohne Kamera benutzbar. Niemals das Ersatzbild klassifizieren.
            if zyklus.aktiv:
                zyklus.stoppe("Kamerabild verloren. Bandautomatik angehalten.")
                status_meldung = zyklus.meldung
                band_phase = "STOP_ANGEFORDERT"
            frame = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(frame, "KEIN KAMERABILD", (165, 224), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (185,185,185), 1)
            cv2.putText(frame, kamera_meldung, (95, 254), cv2.FONT_HERSHEY_SIMPLEX,
                        .55, (185,185,185), 1)

        # Scan-Zone (ROI) mit Größe und W/A/S/D-Verschiebung berechnen
        h, w, _ = frame.shape
        box_w, box_h = int(w * roi_scale), int(h * roi_scale)
        cx = int(w * (0.5 + roi_offset_x))
        cy = int(h * (0.5 + roi_offset_y))

        x1 = max(0, min(w - box_w, cx - box_w // 2))
        y1 = max(0, min(h - box_h, cy - box_h // 2))
        x2, y2 = x1 + box_w, y1 + box_h

        aktueller_crop = frame[y1:y2, x1:x2].copy()

        live_anzeige = frame.copy()
        hud_farbe = (255, 255, 255) if flash_timer > 0 else (0, 255, 100)
        if flash_timer > 0:
            flash_timer -= 1

        if kamera_ok:
            zeichne_hud_rahmen(live_anzeige, x1, y1, x2, y2, hud_farbe)
            cv2.putText(live_anzeige, f"SCAN-ZONE ({int(roi_scale*100)}%) | [WASD] Position | [+/-] Groesse",
                        (x1, max(y1 - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.48, hud_farbe, 2)

        # Tastatur und serielle Signale vom Arduino Mega
        taste = cv2.waitKey(15) & 0xFF
        scan_ausloesen = False
        scan_quelle = "HAND"
        scan_teil = None

        # C oeffnet die serielle Konsole; beim Tippen darin keine Dashboard-Hotkeys!
        # So wird etwa das "T" in STATUS nicht als Trainingsstart interpretiert.
        if taste == 27 and not konsole_offen:
            wagen_bedienen(ord('k'))
            taste = -1
        if konsole_offen:
            if taste != 255:
                konsolen_taste_bearbeiten(taste)
            taste = -1
        elif taste == 9:
            zeige_seite((seite_aktiv + 1) % 3)
            taste = -1
        elif seite_aktiv == 2 and taste not in (ord('k'), ord('q')):
            gps_seite.taste(taste)
            taste = -1
        elif seite_aktiv == 1 and taste not in (ord('k'), ord('q'), ord('h'), ord('j'), ord('g'), ord('v'), ord('b')):
            taste = -1
        elif taste in (ord('c'), ord('C')):
            konsole_offen = True
            konsole_eingabe = ""
            if not mega_online:
                konsole_schreibe("INFO", "Port offline: ESC druecken und danach E zum Verbinden.")
            taste = -1

        if zyklus.aktiv and taste in (ord('e'), ord('t'), ord('m'), ord('f'), ord('n'), ord(' ')):
            status_meldung = "Bandautomatik laeuft. K stoppt den Zyklus."
            taste = -1

        if taste == ord('q'):
            if train_prozess is not None:
                status_meldung = "Training laeuft. Nach Abschluss mit [Q] schliessen."
            else:
                break
        elif taste == ord('t'):
            if mega_online:
                status_meldung = "Training nur bei getrenntem Mega starten (erst Band stoppen)."
            elif train_prozess is not None:
                status_meldung = "Training laeuft bereits."
            elif not TRAIN_SCRIPT.is_file():
                status_meldung = "train_model.py fehlt!"
            elif not genug_bilder():
                status_meldung = "Zu wenige Bilder: pro Klasse mind. 5 train und 1 val noetig."
            else:
                try:
                    TRAIN_LOG.parent.mkdir(parents=True, exist_ok=True)
                    with TRAIN_LOG.open("w", encoding="utf-8") as logfile:
                        train_prozess = subprocess.Popen(
                            [sys.executable, "-u", str(TRAIN_SCRIPT)],
                            cwd=str(PROJEKT), stdout=logfile, stderr=subprocess.STDOUT,
                            creationflags=(subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0),
                        )
                    status_meldung = "Training gestartet! Fortschritt: training_ergebnisse/training.log"
                except Exception as fehler:
                    train_prozess = None
                    status_meldung = f"Start fehlgeschlagen: {fehler}"
                    print(status_meldung)
        elif taste == ord('m'):
            aktueller_modus = "CLF" if aktueller_modus == "DET" else "DET"
            status_meldung = f"Modell gewechselt auf: {aktueller_modus}"
        elif taste in (ord('f'), ord('n')):
            status_meldung = kamera.neu_verbinden(naechste=taste == ord('f'))
            kamera_ok = False
        elif taste in [ord('+'), ord('=')]:
            roi_scale = min(0.90, roi_scale + 0.05)
        elif taste == ord('-'):
            roi_scale = max(0.20, roi_scale - 0.05)
        elif taste == ord('w'):
            roi_offset_y = max(-0.40, roi_offset_y - 0.04)
        elif taste == ord('s'):
            roi_offset_y = min(0.40, roi_offset_y + 0.04)
        elif taste == ord('a'):
            roi_offset_x = max(-0.40, roi_offset_x - 0.04)
        elif taste == ord('d'):
            roi_offset_x = min(0.40, roi_offset_x + 0.04)
        elif taste == ord('o'):
            min_conf = max(0.10, round(min_conf - 0.05, 2))
            status_meldung = f"Mindest-Sicherheit gesenkt auf {min_conf:.0%}"
        elif taste == ord('p'):
            min_conf = min(0.95, round(min_conf + 0.05, 2))
            status_meldung = f"Mindest-Sicherheit erhoeht auf {min_conf:.0%}"
        elif taste == ord('r'):
            box_counter = {1: 0, 2: 0, 3: 0, 4: 0}
            historie.clear()
            letzte_box_nr = 0
            status_meldung = "Tages-Statistik auf 0 gesetzt."
        elif taste in (ord('e'), ord('E')):
            # E = verbinden / trennen. Bei OFFLINE Verbindung erneut versuchen.
            if not mega_online:
                if train_prozess is not None:
                    status_meldung = "Waerend KI-Training keine Mega-Verbindung herstellen."
                else:
                    verbinde_mega()
            else:
                sende_an_mega("STOP")
                try:
                    mega.close()
                except Exception:
                    pass
                mega = None
                mega_online = False
                mega_ready = False
                mega_firmware_alt = False
                band_phase = "OFFLINE"
                status_meldung = "Mega getrennt. Zum Fortfahren mit [E] neu verbinden."
        elif taste in (ord('k'), ord('h'), ord('b'), ord('j'), ord('g'), ord('v'), ord('u')):
            wagen_bedienen(taste)
        elif taste in sammel_tasten and kamera_ok:
            # Automatischer 80/20 Trainingsdaten-Sammler (Tasten 1 bis 5)
            ziel_klasse = sammel_tasten[taste]
            anz = datensatz_counter[ziel_klasse]
            ziel_split = "val" if (anz + 1) % 5 == 0 else "train"
            pfad = f"mein_datensatz/{ziel_split}/{ziel_klasse}/{ziel_klasse}_{anz+1:03d}_{datetime.now().strftime('%H%M%S')}.jpg"
            cv2.imwrite(pfad, aktueller_crop)
            datensatz_counter = zaehle_datensatz()
            flash_timer = 2
            status_meldung = f"Gespeichert in [{ziel_split.upper()}]: {ziel_klasse.upper()} (Gesamt: {datensatz_counter[ziel_klasse]} Bilder)"
        elif taste == ord(' '):
            scan_ausloesen = True

        # Wenn die Einschaltmeldung READY verpasst wurde, aktiv STATUS anfragen.
        # Die Anfrage ist nur lesend und startet keine Motoren.
        if mega_online and not mega_ready and not mega_firmware_alt and (time.monotonic() - mega_verbunden_seit >= 2.5):
            if time.monotonic() - mega_letzte_status_anfrage >= 2.0:
                sende_an_mega("STATUS")
                mega_letzte_status_anfrage = time.monotonic()
                status_meldung = "COM-Port offen; warte auf READY/STATUS vom Arduino."

        # Arduino-Nachrichten lesen (mehrere Meldungen koennen gleichzeitig eintreffen).
        for meldung in lese_mega_zeilen():
            if not meldung:
                continue
            if meldung.startswith("RC_"):
                if not meldung.startswith("RC_OK "):
                    konsole_schreibe("RX", meldung)
                vorher = zyklus.meldung
                teil = zyklus.mega(meldung)
                if zyklus.meldung != vorher:
                    status_meldung = zyklus.meldung
                if teil is not None:
                    scan_ausloesen = True
                    scan_quelle = "RC"
                    scan_teil = teil
                continue
            print("MEGA:", meldung)
            konsole_schreibe("RX", meldung)
            mega_letzte_antwort = meldung
            if meldung.startswith("READY MEGA2560") or meldung.startswith("STATUS steuerung="):
                if zyklus.aktiv and meldung.startswith("READY MEGA2560"):
                    zyklus.stoppe("Mega wurde neu gestartet. Automatik beendet.")
                    status_meldung = zyklus.meldung
                if MEGA_FW_TAG in meldung:
                    mega_firmware_alt = False
                    if not mega_ready:
                        mega_ready = True
                        band_phase = "START"
                        status_meldung = "Arduino V6.0-RC erkannt. [B] Bandautomatik, [K] Gesamt-STOPP."
                        print("MEGA: Protokoll V6.0-RC erfolgreich bestaetigt.")
                else:
                    mega_ready = False
                    mega_firmware_alt = True
                    band_phase = "VERSION_FEHLER"
                    status_meldung = "FALSCHE FIRMWARE: Bitte Arduino V6.0-RC hochladen (Versionen muessen uebereinstimmen)."
                    print("MEGA-VERSIONSFEHLER:", meldung)
                    konsole_schreibe("FEHLER", status_meldung)
            elif meldung == "BAND_GESTOPPT_WARTE_FOTO":
                band_phase = "SCAN"
                status_meldung = "Lichtschranke ausgeloest: Band steht, Foto folgt in ca. 0,4s."
            elif meldung == "SCAN":
                # Nur mit passender Firmware scannen; nie Bewegungsbefehle an alte Firmware senden.
                if not mega_ready or mega_firmware_alt:
                    sende_an_mega("STOP")
                    status_meldung = "SCAN von falscher Firmware verworfen. Bitte Arduino V6.0-RC aufspielen."
                    band_phase = "VERSION_FEHLER"
                elif train_prozess is not None:
                    sende_an_mega("SCAN_FAIL")
                    status_meldung = "Training aktiv - Scan abgebrochen, Band bleibt stehen."
                else:
                    scan_ausloesen = True
                    scan_quelle = "MEGA"
                    band_phase = "SCAN"
                    status_meldung = "Lichtschranke: Band gestoppt, fotografiere automatisch..."
            elif meldung == "TESTSCAN_FERTIG_WARTE_FREI":
                band_phase = "WARTE_FREI"
                status_meldung = "Testscan fertig. Gegenstand entfernen; bei freier Lichtschranke startet das Band wieder."
            elif meldung == "TESTSCAN_FERTIG_BAND_GESTOPPT":
                # Kompatibilitaet zur alten Arduino-Firmware V5.4.
                band_phase = "TEST_OK"
                status_meldung = "Testscan fertig. Mit alter Arduino-Version [B] erneut starten."
            elif meldung == "TESTSCAN_BAND_WIEDER_AN":
                band_phase = "BAND_LAEUFT"
                status_meldung = "Lichtschranke wieder frei: Band laeuft. Naechster Gegenstand wird automatisch gescannt."
            elif meldung == "FOTO_GESPEICHERT_OK":
                # Bestaetigung des Arduino nach PHOTO_OK.
                status_meldung = "Mega hat Foto-Bestaetigung erhalten."
            elif meldung == "PARK_SOLL_ERREICHT":
                band_phase = "PARK"
                status_meldung = "Park-SOLL erreicht (keine echte Positionsrueckmeldung)."
            elif meldung.startswith("ZYKLUS_FERTIG_BAND_NEUSTART"):
                band_phase = "BAND_LAEUFT"
                status_meldung = "Band wurde vom Mega gestartet."
            elif meldung.startswith("SCAN_FEHLER") or meldung.startswith("FEHLER"):
                band_phase = "FEHLER"
                status_meldung = "Arduino: " + meldung[:96]
                zyklus.stoppe(status_meldung)
            elif meldung.startswith("KI_ERGEBNIS"):
                status_meldung = "KI-Ergebnis empfangen: Arm noch gesperrt (Testbetrieb)."
            elif meldung == "BAND_START_OK":
                band_phase = "BAND_LAEUFT"
                status_meldung = "Foerderband laeuft: jeder neue Gegenstand loest automatisch ein Foto und KI-Test aus."
            elif meldung.startswith("STOP_OK"):
                if zyklus.aktiv:
                    zyklus.stoppe("Mega hat gestoppt. Wagenauftrag abgebrochen.")
                    status_meldung = zyklus.meldung
                band_phase = "STOP"
                mega_stop_seit = time.monotonic()
    
        vorher = zyklus.meldung
        zyklus.tick(mega_ready and mega_online)
        if zyklus.meldung != vorher:
            status_meldung = zyklus.meldung
        if zyklus.aktiv:
            band_phase = zyklus.phase

        # Training parallel zum Dashboard ueberwachen
        if train_prozess is not None:
            rueckgabe = train_prozess.poll()
            if rueckgabe is not None:
                train_prozess = None
                if rueckgabe == 0 and TRAINIERT.is_file():
                    try:
                        kandidat = YOLO(str(TRAINIERT))
                        if kandidat.task != "classify":
                            raise ValueError("Kein Klassifikationsmodell")
                        loaded_models["CLF"] = kandidat
                        aktueller_modus = "CLF"
                        status_meldung = "Training erfolgreich! Neues KI-Modell geladen (CLF)."
                    except Exception as fehler:
                        status_meldung = "Training fertig, Modell nicht geladen. Siehe Terminal."
                        print("Modell-Ladefehler:", fehler)
                else:
                    status_meldung = "Training fehlgeschlagen! training_ergebnisse/training.log lesen."
                    print(status_meldung)

        # Keine Scans, waehrend das Training die GPU beansprucht
        if scan_ausloesen and train_prozess is not None:
            scan_ausloesen = False
            status_meldung = "Training laeuft: KI-Scans pausiert."

        # --- Foto IMMER VOR dem Arduino-Sortierbefehl speichern ---
        if scan_ausloesen and (scan_quelle != "RC" or zyklus.aktiv):
            flash_timer = 4
            try:
                if not kamera_ok:
                    raise RuntimeError("Kein Kamerabild")
                # Nach Arduino-SCAN ist das Band bereits angehalten.
                if scan_quelle in ("MEGA", "RC"):
                    bild_neu = kamera.frisches_scanbild()
                    if bild_neu is None:
                        raise RuntimeError("Kamera liefert kein neues Bild")
                    if bild_neu.shape[:2] != (h, w):
                        bild_neu = cv2.resize(bild_neu, (w, h))
                    aktueller_crop = bild_neu[y1:y2, x1:x2].copy()
                if aktueller_crop.size == 0:
                    raise RuntimeError("Scanbereich leer")

                # Automatisch fotografierte Aufnahmen sind erstmal UNBESCHRIFTETE
                # Scan-Archive - NICHT automatisch neue Trainingsbilder.
                gespeicherter_pfad = None
                if scan_quelle in ("MEGA", "RC"):
                    tagesordner = AUTO_FOTO_ORDNER / datetime.now().strftime("%Y-%m-%d")
                    tagesordner.mkdir(parents=True, exist_ok=True)
                    bildname = "scan_" + datetime.now().strftime("%H%M%S_%f") + ".jpg"
                    gespeicherter_pfad = tagesordner / bildname
                    if not cv2.imwrite(str(gespeicherter_pfad), aktueller_crop):
                        raise IOError("Kamerafoto konnte nicht gespeichert werden")
                    # Erst nachdem das Foto erfolgreich auf der Festplatte ist:
                    auto_fotos_anzahl += 1
                    letztes_auto_foto = gespeicherter_pfad.name
                    band_phase = "FOTO_OK"
                    if scan_quelle == "MEGA" and not sende_an_mega("PHOTO_OK"):
                        raise RuntimeError("PHOTO_OK nicht an Mega uebertragbar")
                    print("AUTO-FOTO GESPEICHERT:", gespeicherter_pfad)

                t_start = time.perf_counter()
                model = hole_modell(aktueller_modus)
                if aktueller_modus == "CLF":
                    results = model.predict(source=aktueller_crop, verbose=False)
                else:
                    results = model.predict(source=aktueller_crop, conf=0.15, verbose=False)
                letzte_inferenz_ms = (time.perf_counter() - t_start) * 1000
                if not results:
                    raise RuntimeError("KI hat kein Ergebnis geliefert")
                r = results[0]

                if aktueller_modus == "CLF":
                    if r.probs is None:
                        raise RuntimeError("Klassifikationsmodell ohne Wahrscheinlichkeiten")
                    top5_ids = r.probs.top5
                    top5_confs = r.probs.top5conf
                    top3_probs = [
                        (model.names[int(top5_ids[i])].upper(), float(top5_confs[i]))
                        for i in range(min(3, len(top5_ids)))
                    ]
                    cls_id = int(r.probs.top1)
                    conf = float(r.probs.top1conf)
                    name = model.names[cls_id].lower()
                    letztes_scan_bild = cv2.resize(aktueller_crop, (210, 210))
                else:
                    if r.boxes is None or len(r.boxes) == 0:
                        # Testfoto trotzdem gueltig: nichts erkannt ist kein
                        # Grund, den kompletten Foerderband-Testbetrieb zu sperren.
                        name, conf = "kein objekt", 0.0
                        top3_probs = [("KEIN OBJEKT", 0.0), ("---", 0.0), ("---", 0.0)]
                        letztes_scan_bild = cv2.resize(aktueller_crop, (210, 210))
                    else:
                        # Sicherstes gefundenes Objekt verwenden.
                        confidences = r.boxes.conf.cpu().numpy()
                        bester_index = int(np.argmax(confidences))
                        best = r.boxes[bester_index]
                        cls_id = int(best.cls[0])
                        conf = float(best.conf[0])
                        name = model.names[cls_id].lower()
                        top3_probs = [(name.upper(), conf), ("---", 0.0), ("---", 0.0)]
                        letztes_scan_bild = cv2.resize(r.plot(), (210, 210))

                box = box_mapping.get(name)
                sicher_erkannt = conf >= min_conf and box is not None
                if scan_quelle != "RC":
                    wagen.schlage_vor(box if sicher_erkannt else None)
                if sicher_erkannt:
                    box_counter[box] += 1
                    letzte_box_nr = box
                    uhrzeit = datetime.now().strftime("%H:%M:%S")
                    historie.appendleft((uhrzeit, aktueller_modus, name.upper(), f"{conf:.0%}", box))
                    status_meldung = f"Scan: {name.upper()} {conf:.0%} -> BOX {box}"
                else:
                    letzte_box_nr = 0
                    status_meldung = (f"Testfoto gespeichert, KI unsicher: {name} {conf:.0%} "
                                      f"(Grenze {min_conf:.0%})")

                if scan_quelle == "RC":
                    zyklus.klassifiziert(scan_teil, box if sicher_erkannt else None)
                    status_meldung = zyklus.meldung
                elif scan_quelle == "MEGA":
                    if not sende_an_mega("TESTSCAN_OK"):
                        raise RuntimeError("TESTSCAN_OK nicht an Mega uebertragbar")
                    band_phase = "TEST_OK"
                    status_meldung += " | Warte auf freie Lichtschranke fuer naechsten Gegenstand."
                else:
                    status_meldung += " | Manueller Test (ohne Roboterfahrt)."
            except Exception as fehler:
                status_meldung = f"SCAN ABGEBROCHEN: {fehler}"
                print(status_meldung)
                if scan_quelle == "RC":
                    zyklus.stoppe(status_meldung)
                elif scan_quelle == "MEGA":
                    band_phase = "FEHLER"
                    sende_an_mega("SCAN_FAIL")  # Arduino bleibt angehalten.

        if seite_aktiv == 2:
            cv2.imshow(FENSTER, gps_seite.zeichnen(zyklus.aktiv or wagen.blockiert_band()))
            if cv2.getWindowProperty(FENSTER, cv2.WND_PROP_VISIBLE) < 1:
                break
            continue

        if seite_aktiv == 1:
            zustand, online, befehl_fehler = wagen.status()
            messwerte, meldung, verlauf = wagen.energie_stand()
            cv2.imshow(FENSTER, zeichne_rc_dashboard(zustand, online, messwerte, meldung, verlauf,
                                                    zyklus.box if zyklus.aktiv else wagen.ziel,
                                                    befehl_fehler or status_meldung, zyklus.aktiv))
            if cv2.getWindowProperty(FENSTER, cv2.WND_PROP_VISIBLE) < 1:
                break
            continue

        # =========================================================
        # 4. DASHBOARD RENDERN (1280 x 930 Pixel)
        # =========================================================
        dashboard = np.full((930, 1280, 3), (24, 24, 26), dtype=np.uint8)

        # A) Top-Bar
        cv2.rectangle(dashboard, (0, 0), (1280, 55), (15, 15, 17), -1)
        cv2.line(dashboard, (0, 55), (1280, 55), (0, 180, 100), 2)
        cv2.putText(dashboard, "AI WASTE SORTING", (20, 36),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.78, (255, 255, 255), 2)

        zeichne_navigation(dashboard, False)

        # Status des Arduino Mega
        esp_col = (0, 200, 80) if mega_online and mega_ready else ((50, 65, 210) if mega_firmware_alt else (80, 80, 90))
        esp_txt = (f"MEGA: {MEGA_PORT} ONLINE" if mega_online and mega_ready
                   else ("MEGA: FW ALT!" if mega_firmware_alt
                         else ("MEGA: STARTET" if mega_online else "MEGA: OFFLINE [E]")))
        cv2.rectangle(dashboard, (723, 13), (943, 43), esp_col, -1)
        cv2.putText(dashboard, esp_txt, (735, 33), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (15, 15, 15) if mega_online else (230, 230, 230), 2)

        info_rechts = f"Modell [M]: {aktueller_modus}"
        if kamera_ok:
            info_rechts += f"  |  Kamera: {fps} FPS"
        cv2.putText(dashboard, info_rechts, (960, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.49, (0, 230, 130), 1)

        # B) Links: Live-Kamera (640 x 480)
        dashboard[75:555, 20:660] = cv2.resize(live_anzeige, (640, 480))
        cv2.rectangle(dashboard, (20, 75), (660, 555), (60, 60, 65), 1)
        kamera_hinweis = kamera_meldung if kamera_ok else "Kamera offline"
        cv2.putText(dashboard, f"{kamera_hinweis}  |  [F] Kamera wechseln  [N] Neu verbinden",
                    (20, 568), cv2.FONT_HERSHEY_SIMPLEX, .43, (185,185,185), 1)

        # C) Unten links: 4 Boxen-Karten mit Prozent-Füllbalken
        gesamt_scans = max(sum(box_counter.values()), 1)
        for i in range(1, 5):
            bx1 = 20 + (i - 1) * 162
            bx2 = bx1 + 152
            farbe = box_farben[i]
            anzahl = box_counter[i]
            anteil = anzahl / gesamt_scans if sum(box_counter.values()) > 0 else 0.0

            bg_col = (55, 55, 60) if letzte_box_nr == i else (36, 36, 40)
            cv2.rectangle(dashboard, (bx1, 572), (bx2, 675), bg_col, -1)
            cv2.rectangle(dashboard, (bx1, 572), (bx2, 675), farbe, 2 if letzte_box_nr == i else 1)

            cv2.putText(dashboard, box_namen[i], (bx1 + 10, 595), cv2.FONT_HERSHEY_SIMPLEX, 0.44, farbe, 1)
            cv2.putText(dashboard, f"{anzahl} Stk.", (bx1 + 10, 632), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
            cv2.putText(dashboard, f"{anteil:.0%}", (bx2 - 42, 632), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 180, 180), 1)

            cv2.rectangle(dashboard, (bx1 + 10, 648), (bx2 - 10, 660), (20, 20, 20), -1)
            balken_breite = int((bx2 - bx1 - 20) * anteil)
            if balken_breite > 0:
                cv2.rectangle(dashboard, (bx1 + 10, 648), (bx1 + 10 + balken_breite, 660), farbe, -1)

        # D) Rechts oben: Scan-Analyse & Top-3 KI-Balken
        cv2.rectangle(dashboard, (680, 75), (1260, 355), (36, 36, 40), -1)
        cv2.rectangle(dashboard, (680, 75), (1260, 355), (60, 60, 65), 1)
        cv2.putText(dashboard, "LETZTE KI-ANALYSE (INFERENZ & TOP-3 KLASSEN)", (700, 102),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (210, 210, 210), 2)

        dashboard[120:330, 700:910] = letztes_scan_bild
        cv2.rectangle(dashboard, (700, 120), (910, 330), (80, 80, 80), 1)

        banner_farbe = box_farben.get(letzte_box_nr, (80, 80, 80))
        cv2.rectangle(dashboard, (930, 120), (1240, 168), banner_farbe, -1)
        ziel_str = f"ZIEL: BOX {letzte_box_nr}" if letzte_box_nr > 0 else "BEREIT"
        cv2.putText(dashboard, ziel_str, (950, 153), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (15, 15, 15), 2)

        cv2.putText(dashboard, f"GPU-Zeit: {letzte_inferenz_ms:.1f} ms  |  Min-Sicherheit [O/P]: {min_conf:.0%}",
                    (930, 192), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 180, 180), 1)

        for idx, (k_name, k_val) in enumerate(top3_probs):
            by = 222 + idx * 36
            cv2.putText(dashboard, f"{k_name[:12]}", (930, by), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (230, 230, 230), 1)
            cv2.putText(dashboard, f"{k_val:.0%}", (1200, by), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (230, 230, 230), 1)
            cv2.rectangle(dashboard, (930, by + 6), (1240, by + 16), (20, 20, 22), -1)
            fill_w = int(310 * min(max(k_val, 0.0), 1.0))
            bar_col = (0, 220, 120) if k_val >= min_conf and idx == 0 else (180, 140, 40)
            if fill_w > 0:
                cv2.rectangle(dashboard, (930, by + 6), (930 + fill_w, by + 16), bar_col, -1)

        # E) Rechts Mitte: Smart Dataset Collector (Tasten 1 bis 5)
        cv2.rectangle(dashboard, (680, 370), (1260, 485), (36, 36, 40), -1)
        cv2.rectangle(dashboard, (680, 370), (1260, 485), (60, 60, 65), 1)
        cv2.putText(dashboard, "TRAININGSDATEN: [1]-[5] FOTO SPEICHERN | [T] KI TRAINIEREN",
                    (700, 395), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (0, 220, 130), 1)

        labels_kurz = [("1:Paper", "paper"), ("2:Plastic", "plastic"), ("3:Metal", "metal"), ("4:Glass", "glass"), ("5:Cardb.", "cardboard")]
        for idx, (btn_txt, cls_key) in enumerate(labels_kurz):
            cx1 = 700 + idx * 110
            cx2 = cx1 + 100
            cv2.rectangle(dashboard, (cx1, 410), (cx2, 470), (26, 26, 30), -1)
            cv2.rectangle(dashboard, (cx1, 410), (cx2, 470), (80, 80, 85), 1)
            cv2.putText(dashboard, f"[{btn_txt}]", (cx1 + 8, 432), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 200, 200), 1)
            cv2.putText(dashboard, f"{datensatz_counter[cls_key]} Fotos", (cx1 + 10, 458), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)

        # F) Rechts unten: Historie (Letzte 4 Scans)
        cv2.rectangle(dashboard, (680, 500), (1260, 675), (36, 36, 40), -1)
        cv2.rectangle(dashboard, (680, 500), (1260, 675), (60, 60, 65), 1)
        cv2.putText(dashboard, "SCAN-PROTOKOLL (LETZTE OBJEKTE)", (700, 526), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (210, 210, 210), 2)
        cv2.line(dashboard, (700, 536), (1240, 536), (70, 70, 75), 1)

        if len(historie) == 0:
            cv2.putText(dashboard, "Lichtschranke: automatischer Testscan | [SPACE] manueller Scan | [1-5] Trainingsfotos",
                        (700, 575), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (130, 130, 130), 1)
        else:
            for idx, (zeit, mod, mat, proz, b_nr) in enumerate(historie):
                y_pos = 562 + idx * 28
                cv2.circle(dashboard, (710, y_pos - 5), 6, box_farben[b_nr], -1)
                zeile = f"{zeit}  |  {mod}  |  {mat:<10} ({proz:>4})  --->  {box_namen[b_nr]}"
                cv2.putText(dashboard, zeile, (728, y_pos), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (235, 235, 235), 1)

        # G) Untere Steuerungs- & Statusleiste
        cv2.rectangle(dashboard, (0, 692), (1280, 740), (15, 15, 17), -1)
        hotkeys = "[TAB] RC-Car | [C] Konsole | [E] Mega | [B] Bandautomatik | [K] STOP | [SPACE] Scan | [1-5] Foto | [T] Training | [M] Modell | [Q] Ende"
        cv2.putText(dashboard, hotkeys, (20, 713), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (190, 190, 190), 1)
        # Text kuerzen, damit er nicht aus dem 1280px-Dashboard hinauslaeuft.
        cv2.putText(dashboard, f"STATUS: {status_meldung[:135]}", (20, 732), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 220, 130), 1)

        zeichne_wagen(dashboard)

        # Serielle Konsole als Einblendung im selben Dashboard (kein eigener COM-Port).
        if konsole_offen:
            zeichne_serielle_konsole(dashboard)

        cv2.imshow(FENSTER, dashboard)
        if cv2.getWindowProperty(FENSTER, cv2.WND_PROP_VISIBLE) < 1:
            break

finally:
    try:
        if mega:
            sende_an_mega("STOP")
            mega.close()
    finally:
        wagen.schliessen()
        kamera.schliessen()
        cv2.destroyAllWindows()
