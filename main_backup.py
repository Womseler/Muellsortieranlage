import os
import urllib.request
import time
from datetime import datetime
from collections import deque
import cv2
import numpy as np
import serial
from ultralytics import YOLO

# =========================================================
# GRUNDEINSTELLUNGEN
# =========================================================
CAMERA_ID = 1          # 0 = Laptop-Webcam, 1 = USB-Kamera an der Hochschule
ESP32_PORT = "COM3"    # COM-Port des ESP32 (mit Taste [E] live zuschaltbar)
BAUD_RATE = 115200
START_MODELL = "CLF"   # "CLF" (Classification) oder "DET" (Object Detection)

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
for typ, (datei, url) in model_files.items():
    if not os.path.exists(datei):
        print(f"Lade {datei} herunter...")
        urllib.request.urlretrieve(url, datei)
    loaded_models[typ] = YOLO(datei)

aktueller_modus = START_MODELL

box_mapping = {
    "paper": 1, "cardboard": 1,
    "plastic": 2,
    "metal": 3,
    "glass": 4, "trash": 4, "waste": 4
}

box_namen = {1: "BOX 1: PAPIER", 2: "BOX 2: PLASTIK", 3: "BOX 3: METALL", 4: "BOX 4: RESTMUELL"}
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

esp = None
esp_online = False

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

cap = cv2.VideoCapture(CAMERA_ID, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
prev_frame_time = time.time()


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
while True:
    ret, frame = cap.read()
    if not ret:
        continue

    new_frame_time = time.time()
    fps = int(1 / max(new_frame_time - prev_frame_time, 0.001))
    prev_frame_time = new_frame_time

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

    zeichne_hud_rahmen(live_anzeige, x1, y1, x2, y2, hud_farbe)
    cv2.putText(live_anzeige, f"SCAN-ZONE ({int(roi_scale*100)}%) | [WASD] Position | [+/-] Groesse",
                (x1, max(y1 - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.48, hud_farbe, 2)

    # Tastatur-Eingaben & ESP32-Signal prüfen
    taste = cv2.waitKey(1) & 0xFF
    scan_ausloesen = False

    if taste == ord('q'):
        break
    elif taste == ord('m'):
        aktueller_modus = "CLF" if aktueller_modus == "DET" else "DET"
        status_meldung = f"Modell gewechselt auf: {aktueller_modus}"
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
    elif taste == ord('e'):
        # Live ESP32 Umschaltung
        if not esp_online:
            try:
                esp = serial.Serial(ESP32_PORT, BAUD_RATE, timeout=0.1)
                esp_online = True
                status_meldung = f"ESP32 erfolgreich auf {ESP32_PORT} verbunden!"
            except Exception as ex:
                status_meldung = f"ESP32 nicht auf {ESP32_PORT} gefunden -> Bleibe im Simulations-Modus."
        else:
            if esp:
                esp.close()
            esp_online = False
            status_meldung = "ESP32 getrennt -> Simulations-Modus (Leertaste) aktiv."
    elif taste in sammel_tasten:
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

    # Prüfen, ob der echte ESP32 "SCAN" über USB geschickt hat
    if esp_online and esp and esp.in_waiting > 0:
        if esp.readline().decode('utf-8', errors='ignore').strip() == "SCAN":
            scan_ausloesen = True

    # --- KI-SCAN AUSFÜHREN ---
    if scan_ausloesen:
        flash_timer = 4
        if esp_online:
            for _ in range(4):
                ret, frame = cap.read()
            aktueller_crop = frame[y1:y2, x1:x2].copy()

        t_start = time.perf_counter()
        model = loaded_models[aktueller_modus]

        if aktueller_modus == "CLF":
            results = model.predict(source=aktueller_crop, verbose=False)
            letzte_inferenz_ms = (time.perf_counter() - t_start) * 1000
            for r in results:
                top5_ids = r.probs.top5
                top5_confs = r.probs.top5conf
                top3_probs = [
                    (model.names[int(top5_ids[idx])].upper(), float(top5_confs[idx]))
                    for idx in range(min(3, len(top5_ids)))
                ]
                cls_id = int(r.probs.top1)
                conf = float(r.probs.top1conf)
                name = model.names[cls_id].lower()
                box = box_mapping.get(name, 4) if conf >= min_conf else 4
                letztes_scan_bild = cv2.resize(aktueller_crop, (210, 210))

        else:  # "DET" Modus
            results = model.predict(source=aktueller_crop, conf=0.15, verbose=False)
            letzte_inferenz_ms = (time.perf_counter() - t_start) * 1000
            for r in results:
                if len(r.boxes) > 0:
                    best = r.boxes[0]
                    cls_id = int(best.cls[0])
                    conf = float(best.conf[0])
                    name = model.names[cls_id].lower()
                    box = box_mapping.get(name, 4) if conf >= min_conf else 4
                    top3_probs = [(name.upper(), conf), ("---", 0.0), ("---", 0.0)]
                else:
                    name, conf, box = "unbekannt", 0.0, 4
                    top3_probs = [("NICHTS ERKANNT", 0.0), ("---", 0.0), ("---", 0.0)]
                letztes_scan_bild = cv2.resize(r.plot(), (210, 210))

        box_counter[box] += 1
        letzte_box_nr = box
        uhrzeit = datetime.now().strftime("%H:%M:%S")
        historie.appendleft((uhrzeit, aktueller_modus, name.upper(), f"{conf:.0%}", box))
        status_meldung = f"Scan: {name.upper()} ({conf:.0%}) -> Sende Roboter zu BOX {box}"

        if esp_online and esp:
            esp.write(f"{box}\n".encode('utf-8'))

    # =========================================================
    # 4. DASHBOARD RENDERN (1280 x 740 Pixel)
    # =========================================================
    dashboard = np.full((740, 1280, 3), (24, 24, 26), dtype=np.uint8)

    # A) Top-Bar
    cv2.rectangle(dashboard, (0, 0), (1280, 55), (15, 15, 17), -1)
    cv2.line(dashboard, (0, 55), (1280, 55), (0, 180, 100), 2)
    cv2.putText(dashboard, "AI WASTE SORTING | VISION CONTROL CENTER", (20, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.78, (255, 255, 255), 2)

    # ESP32 Status-Badge oben rechts
    esp_col = (0, 200, 80) if esp_online else (80, 80, 90)
    esp_txt = f"ESP32: ONLINE ({ESP32_PORT})" if esp_online else "ESP32: SIMULATION [E]"
    cv2.rectangle(dashboard, (600, 13), (835, 43), esp_col, -1)
    cv2.putText(dashboard, esp_txt, (612, 33), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (15, 15, 15) if esp_online else (230, 230, 230), 2)

    info_rechts = f"Modell [M]: {aktueller_modus}  |  Kamera: {fps} FPS  |  RTX 4050"
    cv2.putText(dashboard, info_rechts, (855, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 230, 130), 1)

    # B) Links: Live-Kamera (640 x 480)
    dashboard[75:555, 20:660] = cv2.resize(live_anzeige, (640, 480))
    cv2.rectangle(dashboard, (20, 75), (660, 555), (60, 60, 65), 1)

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
    cv2.putText(dashboard, "TRAININGSDATEN-SAMMLER (TASTEN [1]-[5] SPEICHERN IN MEIN_DATENSATZ)",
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
        cv2.putText(dashboard, "Druecke [LEERTASTE] fuer Test-Scan oder [1]-[5] zum Fotos sammeln...",
                    (700, 575), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (130, 130, 130), 1)
    else:
        for idx, (zeit, mod, mat, proz, b_nr) in enumerate(historie):
            y_pos = 562 + idx * 28
            cv2.circle(dashboard, (710, y_pos - 5), 6, box_farben[b_nr], -1)
            zeile = f"{zeit}  |  {mod}  |  {mat:<10} ({proz:>4})  --->  {box_namen[b_nr]}"
            cv2.putText(dashboard, zeile, (728, y_pos), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (235, 235, 235), 1)

    # G) Untere Steuerungs- & Statusleiste
    cv2.rectangle(dashboard, (0, 692), (1280, 740), (15, 15, 17), -1)
    hotkeys = "[SPACE] Scan | [1-5] Trainingsfoto speichern | [WASD] Zone schieben | [+/-] Groesse | [M] Modell | [E] ESP32 | [O/P] Strenge | [Q] Ende"
    cv2.putText(dashboard, hotkeys, (20, 713), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (190, 190, 190), 1)
    cv2.putText(dashboard, f"STATUS: {status_meldung}", (20, 732), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 220, 130), 1)

    cv2.imshow("Muell-Sortierer Control Center", dashboard)

cap.release()
cv2.destroyAllWindows()
if esp:
    esp.close()