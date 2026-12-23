"""OpenCV-Seite fuer GPS-Monitoring und Wegpunkte im lokalen Wagen-WLAN."""

import math
from pathlib import Path

import cv2
import numpy as np

from solarsort_dashboard import BLAU, GRAU, GRUEN, HELL, LINIE, WARNUNG, FONT, _text, zeichne_navigation
from solarsort_gps import (GPS_AKTIV, GPS_MAX_PUNKTE, GPS_MAX_START_M, Wegpunkt, abstand, aus_metern,
                           gps_position, koordinaten_lesen, ost_nord, route_laden, route_speichern,
                           routendraht, routenfehler, routenlaenge)
from solarsort_kompass_assistent import KompassAssistent

FELD = (31, 39, 38)
KARTE = (24, 34, 33)
RASTER = (42, 57, 55)
KARTE_RECT = (45, 305, 805, 698)
LISTE = (850, 318, 1235, 538)
ZEILEN = 5
EINGABEN = ((852, 614, 1234, 650), (852, 678, 969, 712),
            (981, 678, 1098, 712), (1110, 678, 1234, 712))
KNOPF = {
    "kompass": ((699, 94, 884, 124), "Kompass kalibrieren"),
    "fit": ((554, 264, 646, 294), "Einpassen"),
    "minus": ((654, 264, 690, 294), "-"),
    "plus": ((697, 264, 733, 294), "+"),
    "spur": ((740, 264, 805, 294), "Spur x"),
    "fix": ((852, 727, 991, 761), "Fix als Punkt"),
    "neu": ((999, 727, 1114, 761), "+ Hinzufuegen"),
    "aendern": ((1122, 727, 1234, 761), "Uebernehmen"),
    "hoch": ((852, 773, 948, 805), "Nach oben"),
    "runter": ((956, 773, 1062, 805), "Nach unten"),
    "loeschen": ((1070, 773, 1234, 805), "Punkt loeschen"),
    "liste_hoch": ((1152, 276, 1189, 304), "^"),
    "liste_runter": ((1197, 276, 1234, 304), "v"),
    "save": ((49, 767, 155, 805), "Speichern"),
    "load": ((163, 767, 255, 805), "Laden"),
    "senden": ((273, 767, 439, 805), "An ESP32 senden"),
    "start": ((447, 767, 616, 805), "Vorschau starten"),
    "stop": ((624, 767, 802, 805), "Vorschau stoppen"),
}
PHASEN = {
    "BEREIT": "Bereit", "VORSCHAU": "Live-Vorschau", "FERTIG": "Route abgeschlossen",
    "STOPP": "Angehalten", "UNO_BOOT": "UNO startet", "UNO_FREIGABE": "Warte auf UNO",
    "MOTORPROBE": "Motorprobe", "FAHRT": "GPS-Fahrt", "ZIELBEREICH": "Im Zielbereich",
}
GRUENDE = {
    "GPS_FIX_UNGUELTIG": "GPS-Fix verloren.", "GPS_POSITIONSSPRUNG": "Positionssprung erkannt.",
    "FIX_ODER_STARTBEREICH": "Fix oder Startabstand pruefen.",
    "BEREICH_VERLASSEN": "Vorschau-Bereich verlassen.", "ZEITLIMIT": "Vorschau-Zeitlimit erreicht.",
    "MODUS_ODER_MULDE": "GPS-Stellung oder Mulde unten pruefen.",
    "APP_TIMEOUT": "Vorschau-Verbindung unterbrochen.", "START_GESPERRT": "Wagenzustand pruefen.",
    "BETRIEB_AKTIV": "Wagenbetrieb zuerst beenden.", "STOPP_VON_APP": "In der App angehalten.",
    "ETAPPE_AUSSERHALB": "Etappenabstand ausserhalb des GPS-Profils.",
}


def _in(rechteck, x, y):
    x1, y1, x2, y2 = rechteck
    return x1 <= x < x2 and y1 <= y < y2


def _box(bild, rect, innen=FELD, rand=LINIE):
    x1, y1, x2, y2 = rect
    cv2.rectangle(bild, (x1, y1), (x2, y2), innen, -1)
    cv2.rectangle(bild, (x1, y1), (x2, y2), rand, 1)


def _knopf(bild, name, aktiv=True, betont=False):
    rect, label = KNOPF[name]
    x1, _, x2, y2 = rect
    farbe = (53, 73, 62) if aktiv and betont else FELD
    _box(bild, rect, farbe, GRUEN if aktiv and betont else LINIE)
    w = cv2.getTextSize(label, FONT, .43, 1)[0][0]
    _text(bild, label, (x1+x2-w)//2, y2-11, .43, HELL if aktiv else GRAU)


def _zahl(wert, formatierung, ersatz="--"):
    if type(wert) in (float, int) and math.isfinite(wert):
        return format(wert, formatierung)
    return ersatz


def _karte(bild, x, w, titel, wert, detail, akzent):
    _box(bild, (x, 137, x+w, 230))
    cv2.line(bild, (x, 138), (x+w, 138), akzent, 2)
    _text(bild, titel, x+14, 161, .46, GRAU)
    _text(bild, wert, x+14, 194, .68, HELL, 2)
    _text(bild, detail, x+14, 216, .43, akzent)


class GpsDashboard:
    def __init__(self, wagen, pfad):
        self.wagen = wagen
        self.kompass = KompassAssistent(wagen)
        self.pfad = Path(pfad)
        self.punkte = []
        self.auswahl = None
        self.zeile = 0
        self.felder = ["", "6", "0", "80"]
        self.fokus = None
        self.ersetzen = False
        self.ursprung = None
        self.mitte = (0., 0.)
        self.breite = 104.
        self.hinweis = ""
        self.warnung = False
        self._netztext = ""

    def _meldung(self, text, warnung=False):
        self.hinweis = text
        self.warnung = warnung

    def _daten(self):
        stand = self.wagen.gps_stand()
        status = stand.status if stand.online else {}
        pos = gps_position(status.get("position"))
        return stand, status, pos

    def _waehlen(self, index):
        self.auswahl = index
        self.fokus = None
        if index is None:
            self.zeile = min(self.zeile, max(0, len(self.punkte)-ZEILEN))
            self.felder[0] = ""
            return
        punkt = self.punkte[index]
        self.felder = [f"{punkt.breite:.7f}, {punkt.laenge:.7f}", str(punkt.radius), str(punkt.halt), str(punkt.pwm)]
        if index < self.zeile:
            self.zeile = index
        elif index >= self.zeile + ZEILEN:
            self.zeile = index - ZEILEN + 1

    def _punkt(self, position=None):
        pos = koordinaten_lesen(self.felder[0]) if position is None else position
        return Wegpunkt(*pos, *(int(text) for text in self.felder[1:]))

    def _fit(self, position):
        punkte = [p.position for p in self.punkte]
        if position is not None and abs(position[0]) <= 85 and (
                not punkte or abstand(punkte[0], position) <= 200):
            punkte.append(position)
        if not punkte:
            self.ursprung = None
            self.mitte = (0., 0.)
            self.breite = 104.
            return
        self.ursprung = punkte[0]
        ost, nord = zip(*(ost_nord(p, self.ursprung) for p in punkte))
        self.mitte = (max(ost)+min(ost))/2, (max(nord)+min(nord))/2
        map_w = KARTE_RECT[2]-KARTE_RECT[0]
        map_h = KARTE_RECT[3]-KARTE_RECT[1]
        radius = max((p.radius for p in self.punkte), default=10)
        rahmen = max(15, radius+4) * 2
        self.breite = max(65, (max(ost)-min(ost)+rahmen) * 1.08,
                          (max(nord)-min(nord)+rahmen) * map_w/map_h * 1.08)

    def _eintrag(self, punkt, position):
        if len(self.punkte) >= GPS_MAX_PUNKTE:
            raise ValueError("Der ESP32 nimmt hoechstens 20 Wegpunkte an.")
        self.punkte.append(punkt)
        self._waehlen(len(self.punkte)-1)
        if len(self.punkte) == 1 or not _in(KARTE_RECT, *self._bildpunkt(punkt.position)):
            self._fit(position)
        self._meldung(f"Wegpunkt {len(self.punkte)} hinzugefuegt.")

    def _pixel(self, ost, nord):
        x1, y1, x2, y2 = KARTE_RECT
        skala = (x2-x1)/self.breite
        x = (ost-self.mitte[0])*skala+(x1+x2)/2
        y = (y1+y2)/2-(nord-self.mitte[1])*skala
        return round(max(-10000000, min(10000000, x))), round(max(-10000000, min(10000000, y)))

    def _bildpunkt(self, position):
        return self._pixel(*ost_nord(position, self.ursprung))

    def _koordinate(self, x, y):
        x1, y1, x2, y2 = KARTE_RECT
        faktor = self.breite/(x2-x1)
        return aus_metern(self.mitte[0]+(x-(x1+x2)/2)*faktor, self.mitte[1]+((y1+y2)/2-y)*faktor, self.ursprung)

    def _rollen(self, richtung):
        self.zeile = max(0, min(self.zeile+richtung, len(self.punkte)-ZEILEN))

    def maus(self, ereignis, x, y, flags, lauf_gesperrt=False):
        if self.kompass.offen:
            if ereignis == cv2.EVENT_LBUTTONUP:
                self.kompass.klick(x,y,lauf_gesperrt)
            return
        if ereignis == cv2.EVENT_MOUSEWHEEL:
            richtung = 1 if flags > 0 else -1
            if _in(LISTE, x, y):
                self._rollen(-richtung)
            elif _in(KARTE_RECT, x, y):
                self._zoom(richtung)
            return
        if ereignis != cv2.EVENT_LBUTTONUP:
            return

        self.fokus = None
        stand, status, pos = self._daten()
        if self.ursprung is None:
            self._fit(pos)
        for i, rechteck in enumerate(EINGABEN):
            if _in(rechteck, x, y):
                self.fokus = i
                self.ersetzen = True
                return
        if _in(LISTE, x, y):
            index = self.zeile + (y-LISTE[1])//44
            if index < len(self.punkte):
                self._waehlen(index)
            return

        try:
            if _in(KARTE_RECT, x, y):
                if self.ursprung is None:
                    raise ValueError("Als Kartenanker Koordinaten eingeben oder den ersten GPS-Fix abwarten.")
                index = next((i for i, p in enumerate(self.punkte)
                              if math.dist((x, y), self._bildpunkt(p.position)) < 13), None)
                if index is not None:
                    self._waehlen(index)
                else:
                    self._eintrag(self._punkt(self._koordinate(x, y)), pos)
                return
            for name, (rechteck, _) in KNOPF.items():
                if _in(rechteck, x, y):
                    self._ausfuehren(name, pos, lauf_gesperrt)
                    return
        except (ValueError, OSError) as exc:
            self._meldung(str(exc), True)

    def _zoom(self, richtung):
        if self.ursprung is not None:
            self.breite = min(90_000_000, max(20, self.breite * (0.76 if richtung > 0 else 1.32)))

    def _ausfuehren(self, name, pos, lauf_gesperrt):
        index = self.auswahl
        if name == "kompass":
            self.kompass.oeffnen()
        elif name == "fit":
            self._fit(pos)
        elif name in ("plus", "minus"):
            self._zoom(1 if name == "plus" else -1)
        elif name == "spur":
            self.wagen.gps_spur_leeren()
            self._meldung("GPS-Spur geleert.")
        elif name.startswith("liste_"):
            self._rollen(-1 if name == "liste_hoch" else 1)
        elif name in ("neu", "fix"):
            if name == "fix" and pos is None:
                raise ValueError("Warte auf eine aktuelle GPS-Position.")
            self._eintrag(self._punkt(pos if name == "fix" else None), pos)
        elif name == "aendern" and index is not None:
            self.punkte[index] = self._punkt()
            self._waehlen(index)
            self._fit(pos)
            self._meldung(f"Wegpunkt {index+1} aktualisiert.")
        elif name in ("hoch", "runter") and index is not None:
            ziel = index + (-1 if name == "hoch" else 1)
            if 0 <= ziel < len(self.punkte):
                self.punkte[index], self.punkte[ziel] = self.punkte[ziel], self.punkte[index]
                self._waehlen(ziel)
        elif name == "loeschen" and index is not None:
            self.punkte.pop(index)
            self._waehlen(min(index, len(self.punkte)-1) if self.punkte else None)
            self._meldung("Wegpunkt entfernt.")
        elif name == "save":
            route_speichern(self.pfad, self.punkte)
            self._meldung(f"Route gespeichert: {self.pfad.name}")
        elif name == "load":
            self.punkte = route_laden(self.pfad)
            self._waehlen(0)
            self._fit(pos)
            self._meldung(f"Route geladen: {self.pfad.name}")
        elif name in ("senden", "start", "stop"):
            if name != "stop":
                if lauf_gesperrt:
                    raise ValueError("Bandautomatik oder Wagenauftrag laeuft.")
                fehler = routenfehler(self.punkte)
                if fehler:
                    raise ValueError(fehler)
                if name == "start" and pos and abstand(pos, self.punkte[0].position) > GPS_MAX_START_M:
                    raise ValueError("Erster Wegpunkt ist mehr als 35 m vom aktuellen Fix entfernt.")
            meldung = self.wagen.gps_aktion("route" if name == "senden" else name, routendraht(self.punkte))
            self._meldung(meldung)

    def taste(self, taste):
        if self.kompass.offen or self.fokus is None:
            return
        i = self.fokus
        if taste in (10, 13):
            self.fokus = None
            self.ersetzen = False
        elif taste in (8, 127):
            self.felder[i] = "" if self.ersetzen else self.felder[i][:-1]
            self.ersetzen = False
        elif taste == 22:
            try:
                from tkinter import Tk
                fenster = Tk()
                fenster.withdraw()
                try:
                    text = fenster.clipboard_get()
                finally:
                    fenster.destroy()
                self._eingeben(i, text.strip())
            except Exception:
                self._meldung("Zwischenablage konnte nicht gelesen werden.", True)
        elif 32 <= taste < 127:
            self._eingeben(i, chr(taste))

    def _eingeben(self, i, text):
        erlaubt = "0123456789 +-.,;°" if i == 0 else "0123456789"
        if all(c in erlaubt for c in text):
            anfang = "" if self.ersetzen else self.felder[i]
            self.felder[i] = (anfang+text)[:44 if i == 0 else 3]
            self.ersetzen = False

    def _kartenraster(self, bild):
        x1, y1, x2, y2 = KARTE_RECT
        skala = (x2-x1)/self.breite
        raster = 10 ** math.floor(math.log10(self.breite/7))
        raster = next(raster*f for f in (1, 2, 5, 10) if raster*f >= self.breite/7)
        for achse in (0, 1):
            halbe = ((x2-x1) if achse == 0 else (y2-y1))/(2*skala)
            mitte = self.mitte[achse]
            for i in range(math.ceil((mitte-halbe)/raster), math.floor((mitte+halbe)/raster)+1):
                e, n = self._pixel(i*raster if achse == 0 else 0, i*raster if achse == 1 else 0)
                if achse == 0:
                    cv2.line(bild, (e, y1), (e, y2), RASTER, 1)
                else:
                    cv2.line(bild, (x1, n), (x2, n), RASTER, 1)
        balken = round(raster*skala)
        cv2.line(bild, (x1+17, y2-24), (x1+17+balken, y2-24), GRAU, 2)
        _text(bild, f"{raster:g} m", x1+17, y2-32, .42, GRAU)
        cv2.arrowedLine(bild, (x2-27, y1+68), (x2-27, y1+37), HELL, 1, cv2.LINE_AA, tipLength=.35)
        _text(bild, "N", x2-33, y1+27, .48, HELL)

    def _kartenlinie(self, bild, a, b, farbe, dicke):
        x1, y1, x2, y2 = KARTE_RECT
        ok, a, b = cv2.clipLine((x1, y1, x2-x1, y2-y1), a, b)
        if ok:
            cv2.line(bild, a, b, farbe, dicke, cv2.LINE_AA)

    def _karte_zeichnen(self, bild, stand, status, pos, passend):
        _box(bild, (32, 247, 818, 735))
        _text(bild, "Routenkarte", 51, 283, .72, HELL, 2)
        for name in ("fit", "minus", "plus", "spur"):
            _knopf(bild, name)
        _box(bild, KARTE_RECT, KARTE, RASTER)
        if self.ursprung is None:
            _text(bild, "Kartenanker setzen", 267, 469, .85, HELL, 2)
            _text(bild, "GPS-Fix abwarten oder rechts Koordinaten eingeben.", 226, 505, .54, GRAU)
        else:
            self._kartenraster(bild)
            vorher = None
            for position in stand.spur:
                if position is not None and vorher is not None:
                    self._kartenlinie(bild, self._bildpunkt(vorher), self._bildpunkt(position), BLAU, 2)
                vorher = position
            pixel = [self._bildpunkt(p.position) for p in self.punkte]
            for a, b in zip(pixel, pixel[1:]):
                self._kartenlinie(bild, a, b, GRUEN, 2)
            for i, ((px, py), wegpunkt) in enumerate(zip(pixel, self.punkte)):
                if not _in(KARTE_RECT, px, py):
                    continue
                x1, y1, x2, y2 = KARTE_RECT
                radius = round(wegpunkt.radius*(x2-x1)/self.breite)
                ziel = passend and status.get("state") in GPS_AKTIV and i == status.get("index")
                farbe = WARNUNG if ziel or i == self.auswahl else GRUEN
                roi = bild[y1:y2, x1:x2]
                cv2.circle(roi, (px-x1, py-y1), radius, farbe, 1, cv2.LINE_AA)
                cv2.circle(roi, (px-x1, py-y1), 11, farbe, -1, cv2.LINE_AA)
                text = str(i+1)
                _text(roi, text, px-x1-(7 if len(text)>1 else 4), py-y1+4, .38, (21, 28, 27), 1)
            if pos is not None:
                x, y = self._bildpunkt(pos)
                if _in(KARTE_RECT, x, y):
                    farbe = BLAU if status.get("fix_ok") is True else WARNUNG
                    cv2.circle(bild, (x, y), 14, farbe, 1, cv2.LINE_AA)
                    cv2.circle(bild, (x, y), 4, farbe, -1, cv2.LINE_AA)
                else:
                    _text(bild, "GPS-Fix ausserhalb des Ausschnitts", 274, 326, .47, WARNUNG)
        _text(bild, "Klick setzt Wegpunkt   |   Gruen: Route   Blau: GPS-Spur   Kreis: Zielradius",
              51, 723, .45, GRAU)

    def _editor_zeichnen(self, bild):
        _box(bild, (834, 247, 1248, 901))
        _text(bild, "Wegpunkte", 852, 283, .72, HELL, 2)
        _text(bild, f"{len(self.punkte)} / 20   |   {routenlaenge(self.punkte):.1f} m", 852, 306, .46, GRUEN)
        for name in ("liste_hoch", "liste_runter"):
            _knopf(bild, name, len(self.punkte) > ZEILEN)
        for i in range(ZEILEN):
            index = self.zeile+i
            y = LISTE[1]+44*i
            farbe = (49, 69, 58) if index == self.auswahl else (28, 36, 34)
            _box(bild, (852, y, 1234, y+41), farbe)
            if index < len(self.punkte):
                p = self.punkte[index]
                _text(bild, str(index+1).zfill(2), 862, y+22, .47, GRUEN, 2)
                _text(bild, f"{p.breite:.6f}, {p.laenge:.6f}", 894, y+17, .50, HELL)
                distanz = f"  |  {abstand(self.punkte[index-1].position, p.position):.1f} m Etappe" if index else ""
                _text(bild, f"R {p.radius} m   Halt {p.halt} s   PWM {p.pwm}{distanz}", 894, y+34, .41, GRAU)
            elif not self.punkte and i == 0:
                _text(bild, "Karte anklicken, Fix verwenden oder Koordinaten eingeben.", 862, y+25, .39, GRAU)
        cv2.line(bild, (852, 557), (1234, 557), LINIE, 1)
        _text(bild, "Punkt bearbeiten" if self.auswahl is not None else "Wegpunkt eingeben", 852, 583, .60, HELL, 2)
        titel = ("Breite, Laenge", "Radius in m", "Halt in s", "Motor-PWM")
        for i, rect in enumerate(EINGABEN):
            x1, y1, _, y2 = rect
            farbe = GRUEN if self.fokus == i else LINIE
            _text(bild, titel[i], x1, y1-8, .45, GRAU)
            _box(bild, rect, (23, 31, 30), farbe)
            leer = "52.000000, 13.000000" if i == 0 else "--"
            _text(bild, (self.felder[i] or leer)[-38:], x1+9, y2-11, .48, HELL if self.felder[i] else GRAU)
        for name in ("fix", "neu", "aendern", "hoch", "runter", "loeschen"):
            _knopf(bild, name, name in ("fix", "neu") or self.auswahl is not None, name == "neu")
        _text(bild, "Start: max. 35 m vom Fix. Etappe: max. 45 m.", 852, 847, .43, GRAU)
        _text(bild, "Zielkreise brauchen 2 m Abstand. Route: max. 160 m.", 852, 867, .43, GRAU)
        _text(bild, "Koordinatenfeld: Strg+V fuegt ein Wertepaar ein.", 852, 887, .43, GRAU)

    def zeichnen(self, lauf_gesperrt=False):
        stand, status, pos = self._daten()
        wagenstatus, wagenonline, _ = self.wagen.status()
        if self.ursprung is None:
            self._fit(pos)
        if stand.meldung != self._netztext:
            self._netztext = stand.meldung
            if self._netztext:
                self._meldung(self._netztext, "abgelehnt" in self._netztext)
        bild = np.full((930, 1280, 3), (24, 28, 27), dtype=np.uint8)
        cv2.rectangle(bild, (0, 0), (1279, 55), (15, 20, 18), -1)
        cv2.line(bild, (0, 55), (1279, 55), GRUEN, 1)
        _text(bild, "AI WASTE SORTING", 20, 36, .78, HELL, 2)
        zeichne_navigation(bild, 2)
        _text(bild, "[TAB] Seite wechseln    [K] Gesamt-STOPP    [Q] Ende", 771, 34, .48, GRAU)
        _text(bild, "GPS & Routenplanung", 32, 107, 1.16, HELL, 2)
        _knopf(bild, "kompass", True, True)
        if not stand.online:
            signal = "Warte auf GPS-Status"
        elif not pos:
            signal = "Kein GPS-Signal" if wagenonline and wagenstatus.get("gps") == "KEIN_SIGNAL" else "Suche GPS-Fix"
        else:
            signal = "GPS-Fix bereit" if status.get("fix_ok") is True else "GPS-Fix eingeschraenkt"
        fix_farbe = GRUEN if status.get("fix_ok") is True else WARNUNG
        _text(bild, signal, 916, 91, .61, fix_farbe, 2)
        hebel = status.get("mode", "--")
        alter = _zahl(stand.alter if stand.online else None, ".1f")
        _text(bild, f"Kippschalter {hebel}    |    Statusalter {alter} s", 916, 115, .45, GRAU)
        _karte(bild, 32, 349, "Position (Breite / Laenge)", f"{pos[0]:.6f} / {pos[1]:.6f}" if pos else "--",
               "WGS84  |  Dezimalgrad", fix_farbe)
        hat_signal = stand.online and (bool(pos) or wagenstatus.get("gps") != "KEIN_SIGNAL")
        fix = status.get("fix_quality") if hat_signal else None
        hdop = status.get("hdop") if hat_signal else None
        sats = status.get("satellites") if hat_signal else None
        _karte(bild, 394, 242, "Satelliten & Fix-Qualitaet", f"{_zahl(sats, 'd')}  |  Fix {_zahl(fix, 'd')}",
               f"HDOP {_zahl(hdop if hdop else None, '.2f')}", fix_farbe)
        kurs = status.get("heading_deg")
        mag = status.get("mag_xyz")
        hat_rohdaten = isinstance(mag, list) and len(mag) == 3
        if hat_rohdaten:
            kompass_detail = "X/Y/Z " + "/".join(map(str, mag))
        elif not stand.online:
            kompass_detail = "Warte auf GPS-Status"
        elif status.get("compass_detected"):
            kompass_detail = "Warte auf XYZ-Rohwerte"
        elif status.get("compass_enabled") is True:
            kompass_detail = "Sensor am I2C-Bus pruefen"
        elif status.get("compass_enabled") is False:
            kompass_detail = "Kompass im Sketch aus"
        else:
            kompass_detail = "Kompass ohne Daten"

        titel = "Kompasskurs"
        wert = "--"
        if kurs is not None:
            wert = _zahl(kurs, ".1f") + " Grad"
        elif hat_rohdaten:
            titel = "Kompass (unkalibriert)" if status.get("compass_calibrated") is not True else "Kompass"
            wert = "Rohwerte aktiv"
        elif status.get("compass_enabled") is True and not status.get("compass_detected"):
            wert = "Nicht erkannt"
        _karte(bild, 649, 235, titel, wert, kompass_detail[:31], BLAU)
        ziel = status.get("target")
        ziel = ziel if isinstance(ziel, dict) else {}
        index = status.get("index", 0)
        count = status.get("count", 0)
        distanz = _zahl(ziel.get("distance_m"), ".1f")
        zieltext = f"Punkt {index+1} / {count}  |  {distanz} m" if ziel and type(index) is int else (
            f"{count} / {count} erreicht" if status.get("state") == "FERTIG" else "--")
        status_phase = PHASEN.get(status.get("state"), "Warte auf ESP32")
        peilung = _zahl(ziel.get("bearing_deg"), ".0f")
        _karte(bild, 897, 351, "Wegpunkt auf dem ESP32", zieltext,
               f"{status_phase}  |  Peilung {peilung} Grad" if ziel else status_phase, GRUEN)

        passend = stand.online and stand.geladen == (status.get("route_id"), routendraht(self.punkte))
        self._karte_zeichnen(bild, stand, status, pos, passend)
        self._editor_zeichnen(bild)
        _box(bild, (32, 749, 818, 901))
        fehler = routenfehler(self.punkte)
        frei = stand.online and not stand.ausstehend and not lauf_gesperrt and not fehler and status.get("state") not in GPS_AKTIV
        for name in ("save", "load", "senden", "start", "stop"):
            aktiv = (bool(self.punkte) if name == "save" else True if name == "load" else
                     frei if name == "senden" else
                     frei and passend and hebel == "GPS" and status.get("fix_ok") is True
                     if name == "start" else stand.ausstehend or status.get("state") in GPS_AKTIV)
            _knopf(bild, name, aktiv, name in ("senden", "start"))
        geladen = "Route auf dem ESP32 aktiv." if status.get("state") in GPS_AKTIV else "Route auf dem ESP32 bereit."
        _text(bild, geladen if passend else (fehler or "Route ist bereit zum Senden."),
              52, 834, .52, GRUEN if passend or not fehler else WARNUNG)
        netz = stand.fehler or ("Wagenbetrieb aktiv." if lauf_gesperrt else "")
        grund = GRUENDE.get(status.get("reason"), "")
        hinweis = (netz or self.hinweis or grund or
                   "Plane offline. Verbinde das Wagen-WLAN fuer Fix und Vorschau.")
        _text(bild, hinweis[:112], 52, 862, .48, WARNUNG if netz or self.warnung else GRAU)
        motor = "GPS-Motorprofil im Sketch aktiv" if status.get("motor_profile") else "GPS-Motorprofil aus"
        motor += "   |   Antrieb freigegeben" if status.get("motor_active") else "   |   Vorschau folgt der Live-Position"
        _text(bild, motor if stand.online else "Lokales Meternetz  |  Datei: gps_route.json", 52, 886, .43, GRAU)
        if self.kompass.offen:
            bild[57:] = cv2.convertScaleAbs(bild[57:], alpha=.48)
            self.kompass.zeichnen(bild, stand, wagenstatus, lauf_gesperrt)
        return bild
