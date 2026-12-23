"""Zweite Seite der SolarSort-App. Rendert nur bereits abgefragte Werte."""
import math
import time

import cv2
import numpy as np
from solarsort_wagen import antrieb_text

NAV_SORTIERUNG = (335, 11, 455, 44)
NAV_WAGEN = (466, 11, 587, 44)
NAV_GPS = (598, 11, 702, 44)
BAND_TASTEN = (
    ("h", "[H] Basis bestaetigen", 174),
    ("b", "[B] Automatik starten", 191),
    ("k", "[K] Gesamt-STOPP", 165),
)
BAND_POSITION = {0: (686, 874), 1: (444, 75)}
FONT = cv2.FONT_HERSHEY_SIMPLEX
HELL = (232, 241, 238)
GRAU = (153, 169, 166)
LINIE = (65, 75, 73)
GRUEN = (133, 214, 142)
BLAU = (235, 183, 109)
WARNUNG = (116, 196, 245)
ZEITFENSTER = 120


def treffer_seite(x, y):
    for index, (links, oben, rechts, unten) in enumerate((NAV_SORTIERUNG, NAV_WAGEN, NAV_GPS)):
        if links <= x <= rechts and oben <= y <= unten:
            return index
    return None


def _text(bild, text, x, y, groesse=.55, farbe=HELL, dicke=1):
    for original, ersatz in (("ä", "ae"), ("ö", "oe"), ("ü", "ue"), ("ß", "ss"),
                            ("Ä", "Ae"), ("Ö", "Oe"), ("Ü", "Ue")):
        text = text.replace(original, ersatz)
    text = text.encode("ascii", errors="replace").decode("ascii")
    cv2.putText(bild, text, (x, y), FONT, groesse, farbe, dicke, cv2.LINE_AA)


def zeichne_navigation(bild, seite):
    for index, (rect, text) in enumerate(((NAV_SORTIERUNG, "Sortierung"), (NAV_WAGEN, "RC-Car"), (NAV_GPS, "GPS"))):
        aktiv = index == seite
        x1, y1, x2, y2 = rect
        cv2.rectangle(bild, (x1, y1), (x2, y2), (44, 58, 48) if aktiv else (30, 34, 33), -1)
        cv2.rectangle(bild, (x1, y1), (x2, y2), GRUEN if aktiv else LINIE, 1)
        _text(bild, text, x1 + 11, y2 - 11, .56, HELL if aktiv else GRAU)


def _band_flaechen(seite):
    if seite in BAND_POSITION:
        x, y = BAND_POSITION[seite]
        for taste, text, breite in BAND_TASTEN:
            yield taste, text, (x, y, x + breite, y + 34)
            x += breite + 10


def treffer_band(seite, x, y):
    for taste, _, (links, oben, rechts, unten) in _band_flaechen(seite):
        if links <= x <= rechts and oben <= y <= unten:
            return ord(taste)
    return None


def zeichne_bandbedienung(bild, seite, bandaktiv):
    for taste, text, (x1, y1, x2, y2) in _band_flaechen(seite):
        farbe = (41, 47, 45)
        rand = LINIE
        if taste == "b":
            farbe, rand = (44, 75, 53), GRUEN
            if bandaktiv:
                text = "Automatik laeuft"
        elif taste == "k":
            farbe, rand = (50, 42, 70), (132, 141, 244)
        cv2.rectangle(bild, (x1, y1), (x2, y2), farbe, -1)
        cv2.rectangle(bild, (x1, y1), (x2, y2), rand, 1)
        breite = cv2.getTextSize(text, FONT, .49, 1)[0][0]
        _text(bild, text, (x1 + x2 - breite) // 2, y1 + 22, .49)


def _wert(zahl, stellen, einheit):
    if zahl is None:
        return "--"
    text = f"{zahl:.{stellen}f}" if abs(zahl) < 100000 else f"{zahl:.3g}"
    return text.replace(".", ",") + " " + einheit


def _karte(bild, x, akzent, titel, ort, daten):
    cv2.rectangle(bild, (x, 151), (x + 596, 387), (34, 41, 39), -1)
    cv2.rectangle(bild, (x, 151), (x + 596, 387), LINIE, 1)
    cv2.line(bild, (x, 152), (x + 596, 152), akzent, 3)
    _text(bild, titel, x + 23, 189, .78, HELL, 2)
    _text(bild, ort, x + 23, 215, .53, GRAU)
    _text(bild, _wert(daten.w if daten else None, 2, "W"), x + 23, 278, 1.65, akzent, 3)
    status = {"OK": "Messung aktiv", "WARTET": "Warte auf erste Messung",
              "I2C_AUS": "I2C-Bus aus", "I2C_FEHLER": "INA antwortet nicht",
              "KEIN_INA226": "INA226 nicht erkannt", "MESSBEREICH": "Messbereich erreicht",
              "DATENFEHLER": "Messwert ungueltig"}
    if daten:
        _text(bild, status[daten.status], x + 321, 267, .52, GRAU if daten.status == "OK" else WARNUNG)
    cv2.line(bild, (x + 23, 304), (x + 573, 304), LINIE, 1)
    for spalte, (label, feld, stellen, einheit) in enumerate((
            ("Spannung", "v", 2, "V"), ("Strom", "a", 3, "A"), ("Seit ESP32-Start", "wh", 4, "Wh"))):
        px = x + 23 + spalte * 187
        _text(bild, label, px, 331, .49, GRAU)
        _text(bild, _wert(getattr(daten, feld) if daten else None, stellen, einheit), px, 365, .69)


def _linienwerte(status, online):
    roh, bits = status.get("line"), status.get("bits")
    frisch = status.get("sensor_fresh") is True
    sichtbar = online and (frisch or status.get("sensor_seen") is True)
    if (sichtbar and isinstance(roh, list) and len(roh) == 3
            and all(type(wert) is int and 0 <= wert <= 1023 for wert in roh)
            and type(bits) is int and 0 <= bits <= 7):
        return roh, bits, frisch
    return (None, None, None), 0, False


def _liniensensoren(bild, status, online):
    roh, bits, frisch = _linienwerte(status, online)
    if frisch:
        hinweis = f"Live  |  Muster {bits:03b}"
    elif roh[0] is not None:
        hinweis = f"Letzter Messwert  |  Muster {bits:03b}"
    elif not online:
        hinweis = "ESP32 offline"
    else:
        hinweis = "Warte auf Werte vom UNO"

    cv2.rectangle(bild, (32, 405), (1248, 540), (34, 41, 39), -1)
    cv2.rectangle(bild, (32, 405), (1248, 540), LINIE, 1)
    _text(bild, "Liniensensoren", 54, 436, .72, HELL, 2)
    _text(bild, "Rohwerte 0-1023", 278, 435, .51, GRAU)
    _text(bild, hinweis, 876, 435, .54, GRUEN if frisch else GRAU)
    for i, (name, pin, maske) in enumerate((("Links", "A2", 4), ("Mitte", "A1", 2), ("Rechts", "A0", 1))):
        x = 54 + i * 403
        wert = roh[i]
        erkannt = bool(bits & maske)
        farbe = GRUEN if frisch and erkannt else GRAU
        _text(bild, f"{name} ({pin})", x, 466, .54, HELL)
        _text(bild, str(wert) if wert is not None else "--", x, 500, .85, farbe, 2)
        _text(bild, ("Linie" if erkannt else "Untergrund") if wert is not None else "--",
              x + 120, 497, .55, farbe)
        cv2.rectangle(bild, (x, 512), (x + 347, 519), LINIE, -1)
        if wert:
            cv2.rectangle(bild, (x, 512), (x + round(wert / 1023 * 347), 519), farbe, -1)


def _verlauf(bild, verlauf):
    cv2.rectangle(bild, (32, 555), (1248, 777), (34, 41, 39), -1)
    cv2.rectangle(bild, (32, 555), (1248, 777), LINIE, 1)
    _text(bild, "Leistung in den letzten zwei Minuten (W)", 54, 588, .70, HELL, 2)
    _text(bild, "Solar", 1004, 588, .56, GRUEN, 2)
    _text(bild, "ESP32", 1111, 588, .56, BLAU, 2)
    jetzt = time.monotonic()
    punkte = [(zeit, solar, esp) for zeit, solar, esp in verlauf if jetzt - zeit <= ZEITFENSTER]
    leistungen = [wert for _, *zweige in punkte for wert in zweige if wert is not None]
    if not leistungen:
        _text(bild, "Sobald Messwerte eingehen, erscheint hier der Verlauf.", 100, 679, .66, GRAU)
        return

    links, rechts, oben, unten = 108, 1218, 609, 739
    niedrig = min(0.0, *leistungen)
    hoch = max(0.1, *leistungen)
    groesse = 10 ** math.floor(math.log10((hoch - niedrig) / 4))
    raster = next(groesse * faktor for faktor in (1, 2, 5, 10) if groesse * faktor >= (hoch - niedrig) / 4)
    erster, letzter = math.floor(niedrig / raster), math.ceil(hoch / raster)

    def y(watt):
        return round(unten - (watt / raster - erster) / (letzter - erster) * (unten - oben))

    for stufe in range(erster, letzter + 1):
        py = y(stufe * raster)
        cv2.line(bild, (links, py), (rechts, py), LINIE, 1)
        _text(bild, f"{stufe * raster:.3g}", 48, py + 4, .44, GRAU)
    for sekunden in (120, 90, 60, 30, 0):
        px = round(rechts - sekunden / ZEITFENSTER * (rechts - links))
        cv2.line(bild, (px, oben), (px, unten), LINIE, 1)
        _text(bild, f"-{sekunden}s" if sekunden else "jetzt", px - 17, 760, .44, GRAU)

    for index, farbe in enumerate((GRUEN, BLAU), start=1):
        vorheriger = None
        for messung in punkte:
            zeit, leistung = messung[0], messung[index]
            if leistung is None:
                vorheriger = None
                continue
            px = round(rechts - (jetzt - zeit) / ZEITFENSTER * (rechts - links))
            punkt = (px, y(leistung))
            if vorheriger and zeit - vorheriger[0] <= 2.5:
                cv2.line(bild, vorheriger[1], punkt, farbe, 2, cv2.LINE_AA)
            else:
                cv2.circle(bild, punkt, 2, farbe, -1, cv2.LINE_AA)
            vorheriger = (zeit, punkt)


def zeichne_rc_dashboard(status, online, werte, fehler, verlauf, ziel=None, bedienmeldung="", bandaktiv=False):
    bild = np.full((930, 1280, 3), (24, 28, 27), dtype=np.uint8)
    cv2.rectangle(bild, (0, 0), (1279, 55), (15, 20, 18), -1)
    cv2.line(bild, (0, 55), (1279, 55), GRUEN, 1)
    _text(bild, "AI WASTE SORTING", 20, 36, .78, HELL, 2)
    zeichne_navigation(bild, True)
    _text(bild, "[TAB] Seite wechseln    [K] Gesamt-STOPP    [Q] Ende", 771, 34, .48, GRAU)

    _text(bild, "RC-Car Dashboard", 32, 106, 1.19, HELL, 2)
    zeichne_bandbedienung(bild, 1, bandaktiv)
    _text(bild, "ESP32 verbunden" if online else "ESP32 offline", 1030, 101, .66, GRUEN if online else WARNUNG, 2)
    solar, esp = werte if werte else (None, None)
    _text(bild, fehler[:125] if fehler else ("Warte auf Energiedaten ..." if not werte else "Live per Wagen-WLAN"),
          33, 134, .53, WARNUNG if fehler else GRAU)
    _karte(bild, 32, GRUEN, "Solarleistung", "INA 1 | Eingang am Waveshare", solar)
    _karte(bild, 652, BLAU, "ESP32-Verbrauch", "INA 2 | USB-Zweig mit Sensoren", esp)
    _liniensensoren(bild, status, online)
    _verlauf(bild, verlauf)

    cv2.line(bild, (32, 792), (1248, 792), LINIE, 1)
    profil = status.get("profil") if online else None
    phase = status.get("phase")
    felder = [("Wagenphase", "phase"), ("Antrieb", "drive_active"), ("GPS", "gps"), ("Kippschalter", "mode")]
    for i, (titel, key) in enumerate(felder):
        x = 33 + i * 307
        if key == "phase" and profil:
            titel = "Boxautomatik" if profil == "BOX" else "Direktfahrt"
            if profil == "BOX" and (status.get("box") if phase not in ("BEREIT", "FERTIG") else ziel):
                box = status.get("box") if phase not in ("BEREIT", "FERTIG") else ziel
                titel += f"  |  Box {box}"
        if key == "mode" and status.get("test_mode") is True:
            titel = "Profil"
        _text(bild, titel, x, 817, .53, GRAU)
        wert = status.get(key, "--") if online else "--"
        if key == "drive_active" and online:
            wert = antrieb_text(status)
        if key == "mode" and online and status.get("test_mode") is True:
            wert = "PRUEFMODUS"
        _text(bild, str(wert)[:26], x, 844, .67)
    if profil or (online and status.get("line_direct") is True):
        _text(bild, str(status.get("info", ""))[:120], 33, 868, .54, WARNUNG if phase == "FEHLER" else GRAU)
    _text(bild, "Bandautomatik laeuft   [K] Gesamt-STOPP" if bandaktiv else
          "Vollautomatik: Basis, STOPP -> [H] -> LINIE -> [B]    |    [J/G] Einzelauftrag   [V] Direktfahrt",
          33, 891, .53)
    _text(bild, bedienmeldung[:135], 33, 914, .50, BLAU)
    _text(bild, "Akku manuell per Ladekabel laden", 900, 891, .53, GRAU)
    return bild
