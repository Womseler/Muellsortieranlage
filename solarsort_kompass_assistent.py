"""Kompass am montierten Wagen einmessen und an den ESP32 uebertragen."""
from collections import deque
from dataclasses import dataclass
import math
from secrets import randbelow
from statistics import median
from textwrap import wrap
import time

import cv2

from solarsort_dashboard import BLAU, GRAU, GRUEN, HELL, LINIE, WARNUNG, _text
from solarsort_wagen import KOMPASS_SPEICHERT, antrieb_aus


def winkel_diff(winkel, bezug):
    return (winkel-bezug+180) % 360-180


@dataclass(frozen=True)
class Achsenkalibrierung:
    x0: float
    y0: float
    sx: float
    sy: float

    def winkel(self, punkt):
        x, y = punkt
        return math.degrees(math.atan2((y-self.y0)*self.sy, (x-self.x0)*self.sx))

    def formular(self, nord, ost):
        nordwinkel = self.winkel(nord)
        vierteldrehung = winkel_diff(self.winkel(ost), nordwinkel)
        if not 65 <= abs(vierteldrehung) <= 115:
            raise ValueError("Nord und Ost liegen im Messbild nicht etwa 90 Grad auseinander. Ost neu ausrichten.")
        sinn = 1 if vierteldrehung > 0 else -1
        return dict(x0=self.x0, y0=self.y0, sx=round(self.sx,6), sy=round(self.sy,6),
                    north=round(winkel_diff(-sinn*nordwinkel,0),6), dir=sinn)


def drehung_berechnen(punkte):
    if len(punkte) < 12:
        raise ValueError("Zu wenige Messpunkte. Drehe den Wagen langsam weiter.")
    xs, ys = zip(*punkte)
    rx, ry = (max(xs)-min(xs))/2, (max(ys)-min(ys))/2
    if min(rx,ry) <= 30 or max(rx,ry)/min(rx,ry) > 4:
        raise ValueError("X- und Y-Werte decken die Drehung nicht ab. Waagerecht weiterdrehen.")
    mittel = (rx+ry)/2
    achsen = Achsenkalibrierung((max(xs)+min(xs))/2, (max(ys)+min(ys))/2, mittel/rx, mittel/ry)
    winkel = sorted(achsen.winkel(p) for p in punkte)
    luecken = [b-a for a,b in zip(winkel,winkel[1:])] + [winkel[0]+360-winkel[-1]]
    if max(luecken) > 80:
        raise ValueError("Im Messkreis fehlt ein Sektor. Drehe den Wagen weiter.")
    return achsen


class KompassAssistent:
    FENSTER = (180, 122, 1100, 796)
    KNOPF_WEITER = (761, 679, 1059, 733)
    KNOPF_ZURUECK = (221, 679, 387, 733)
    KNOPF_SCHLIESSEN = (1010, 146, 1060, 180)

    def __init__(self, wagen):
        self.wagen = wagen
        self.offen = False
        self._reset()

    def _reset(self):
        self.schritt = "bereit"
        self.punkte = deque(maxlen=400)
        self.referenz = deque(maxlen=3)
        self.letzte_seq = None
        self.achsen = None
        self.nord = None
        self.formular = None
        self.id = None
        self.hinweis = ""

    def oeffnen(self):
        self._reset()
        self.offen = True

    @staticmethod
    def _in(rect, x, y):
        return rect[0] <= x < rect[2] and rect[1] <= y < rect[3]

    @staticmethod
    def _freigabe(stand, wagenstatus, gesperrt):
        status = stand.status
        if not stand.online:
            return "Mit dem Wagen-WLAN verbinden und den GPS-Status abwarten."
        if "compass_nvs" not in status:
            return "ESP32-Sketch mit Kalibrierassistent hochladen."
        if not status["compass_nvs"]:
            return "Kalibrierspeicher am ESP32 nicht verfuegbar."
        if gesperrt or status.get("mode") != "STOPP" or not antrieb_aus(wagenstatus) or wagenstatus.get("auto"):
            return "Auf STOPP stellen und die UNO-Stoppbestaetigung abwarten."
        if not status.get("compass_detected"):
            return "QMC5883P am ESP32 nicht erkannt."
        roh = status.get("mag_xyz")
        if not (isinstance(roh,list) and len(roh)==3 and all(type(v) is int and abs(v)<32767 for v in roh)
                and type(status.get("compass_seq")) is int):
            return "Warte auf gueltige Kompass-Rohwerte."
        return ""

    def _erfassen(self, stand, wagenstatus, gesperrt):
        status = stand.status
        gespeichert = (self.id is not None and status.get("compass_cal_id") == self.id
                        and status.get("compass_calibrated") is True and stand.online)
        if self.schritt in ("pruefen", "speichern") and gespeichert:
            self.schritt = "fertig"
            self.hinweis = ""
            return
        if self.schritt == "speichern":
            if not stand.ausstehend:
                self.schritt = "pruefen"
                fehler = stand.meldung or stand.fehler or "Speicherbestaetigung fehlt."
                self.hinweis = fehler.replace("KALIBRIERUNG_NUR_IM_STOPP", "Wagen auf STOPP stellen.").replace(
                    "KOMPASS_SPEICHER_FEHLER", "Speichern am ESP32 fehlgeschlagen.")
            return
        if self._freigabe(stand, wagenstatus, gesperrt):
            self.referenz.clear()
            return
        seq = status["compass_seq"]
        if seq == self.letzte_seq:
            return
        if self.letzte_seq is not None and seq < self.letzte_seq and self.schritt not in ("bereit", "fertig"):
            self.oeffnen()
            self.hinweis = "ESP32 wurde neu gestartet. Messung bitte wiederholen."
            return
        self.letzte_seq = seq
        xy = tuple(status["mag_xyz"][:2])
        if self.schritt == "drehen":
            self.punkte.append(xy)
        elif self.schritt in ("nord", "ost"):
            self.referenz.append((time.monotonic(),xy))

    def _stabile_position(self):
        jetzt = time.monotonic()
        punkte = [p for t,p in self.referenz if jetzt-t <= 2.6]
        if len(punkte)<3 or self.referenz[-1][0]-self.referenz[0][0]<.7:
            raise ValueError("Wagen in der Richtung etwa zwei Sekunden ruhig halten.")
        kandidat = tuple(median(a) for a in zip(*punkte))
        if any(abs(winkel_diff(self.achsen.winkel(p),self.achsen.winkel(kandidat)))>8 for p in punkte):
            raise ValueError("Der Kurs schwankt noch. Wagen ruhig halten und erneut bestaetigen.")
        return kandidat

    def klick(self,x,y,gesperrt):
        if (self._in(self.KNOPF_SCHLIESSEN,x,y) or
                (self.schritt=="fertig" and self._in(self.KNOPF_WEITER,x,y))):
            if self.schritt!="speichern":
                self.offen=False
            return
        if self._in(self.KNOPF_ZURUECK,x,y) and self.schritt!="speichern":
            self.oeffnen()
            return
        if not self._in(self.KNOPF_WEITER,x,y) or self.schritt=="speichern":
            return

        stand = self.wagen.gps_stand()
        wagenstatus = self.wagen.status()[0]
        self.hinweis = self._freigabe(stand,wagenstatus,gesperrt)
        if self.hinweis:
            return
        try:
            if self.schritt=="bereit":
                self.punkte.clear()
                self.schritt="drehen"
            elif self.schritt=="drehen":
                self.achsen=drehung_berechnen(self.punkte)
                self.referenz.clear()
                self.schritt="nord"
            elif self.schritt=="nord":
                self.nord=self._stabile_position()
                self.referenz.clear()
                self.schritt="ost"
            elif self.schritt=="ost":
                self.formular=self.achsen.formular(self.nord,self._stabile_position())
                self.schritt="pruefen"
            elif self.schritt=="pruefen":
                self.id=randbelow(2**32-1)+1
                meldung=self.wagen.gps_aktion("compass/calibrate",kalibrierung={**self.formular,"id":self.id})
                if meldung == KOMPASS_SPEICHERT:
                    self.schritt="speichern"
                else:
                    self.hinweis=meldung
        except ValueError as exc:
            self.hinweis=str(exc)

    def zeichnen(self,bild,stand,wagenstatus,gesperrt):
        self._erfassen(stand,wagenstatus,gesperrt)
        _rahmen(bild,self.FENSTER,(30,39,37),GRUEN)
        _text(bild,"Kompass kalibrieren",221,181,1.05,HELL,2)
        _schaltflaeche(bild,self.KNOPF_SCHLIESSEN,"X",False)
        _text(bild,"Wagen waagerecht drehen und Nord sowie Ost bestaetigen.",223,222,.53,GRAU)
        cv2.line(bild,(221,247),(1059,247),LINIE,1)
        schritte=("Drehung","Nord","Ost","Speichern")
        aktiv={"bereit":0,"drehen":0,"nord":1,"ost":2,"pruefen":3,"speichern":3,"fertig":4}[self.schritt]
        for i,titel in enumerate(schritte):
            x=224+i*209
            farbe=GRUEN if i<=aktiv else GRAU
            cv2.circle(bild,(x+13,283),12,farbe,1,cv2.LINE_AA)
            _text(bild,"+" if i<aktiv else str(i+1),x+9,288,.42,farbe)
            _text(bild,titel,x+37,289,.56,farbe,2 if i==aktiv else 1)

        self._messbild(bild,stand)
        kopf,zeilen,knopf={
            "bereit":("Messung vorbereiten",("Kippschalter auf STOPP.","Kompass am Wagen befestigen.","Wagen eben auf freie Flaeche stellen."),"Drehung starten"),
            "drehen":("Wagen langsam drehen",("Dreh den Wagen waagerecht mindestens","einmal vollstaendig um seine Hochachse.","Die Messpunkte sollten den Kreis fuellen."),"Drehung fertig"),
            "nord":("Nord ausrichten",("Wagenfront nach geografisch Nord drehen.","Etwa zwei Sekunden ruhig halten","und die Richtung dann bestaetigen."),"Nord bestaetigen"),
            "ost":("Ost ausrichten",("Wagenfront nach geografisch Ost drehen.","Etwa zwei Sekunden ruhig halten","und die Richtung dann bestaetigen."),"Ost bestaetigen"),
            "pruefen":("Kalibrierwerte bereit",("Speichern uebertraegt die Korrekturwerte","in den dauerhaften ESP32-Speicher.",""),"Auf ESP32 speichern"),
            "speichern":("Kalibrierwerte speichern",("Warte auf die Bestaetigung vom ESP32.","",""),"Speichert ..."),
            "fertig":("Kalibrierung gespeichert",("Der GPS-Reiter zeigt den korrigierten Kurs.","Die Korrekturwerte werden beim Einschalten","des ESP32 aus dem Speicher geladen."),"Fertig"),
        }[self.schritt]
        _text(bild,kopf,649,352,.74,HELL,2)
        for i,zeile in enumerate(zeilen):
            _text(bild,zeile,649,389+26*i,.49,GRAU)
        if self.schritt in ("pruefen","speichern","fertig") and self.formular:
            f=self.formular
            _text(bild,f"Offset X {f['x0']:.1f}  |  Y {f['y0']:.1f}",649,496,.53,HELL)
            _text(bild,f"Skala X {f['sx']:.3f}  |  Y {f['sy']:.3f}",649,523,.53,HELL)
            _text(bild,f"Nordkorrektur {f['north']:.1f} Grad  |  Drehsinn {f['dir']:+d}",649,550,.48,HELL)
        blockiert=self._freigabe(stand,wagenstatus,gesperrt)
        if self.schritt not in ("speichern","fertig"):
            hinweis=blockiert or self.hinweis
            if hinweis:
                for i,zeile in enumerate(wrap(hinweis,width=62)[:3]):
                    _text(bild,zeile,649,584+21*i,.44,WARNUNG)
        cv2.line(bild,(221,655),(1059,655),LINIE,1)
        if self.schritt not in ("bereit","speichern","fertig"):
            _schaltflaeche(bild,self.KNOPF_ZURUECK,"Neu messen",False)
        frei=self.schritt=="fertig" or (not blockiert and self.schritt!="speichern" and not stand.ausstehend)
        _schaltflaeche(bild,self.KNOPF_WEITER,knopf,frei)
        _text(bild,"[K] Gesamt-STOPP",223,767,.45,GRAU)

    def _messbild(self,bild,stand):
        rect=(222,322,617,596)
        _rahmen(bild,rect,(23,32,31),LINIE)
        mitt=(420,454)
        cv2.line(bild,(248,mitt[1]),(591,mitt[1]),LINIE,1)
        cv2.line(bild,(mitt[0],344),(mitt[0],562),LINIE,1)
        _text(bild,"X",585,443,.46,GRAU)
        _text(bild,"Y",433,351,.46,GRAU)
        if self.punkte:
            xs,ys=zip(*self.punkte)
            mx,my=(min(xs)+max(xs))/2,(min(ys)+max(ys))/2
            skala=196/max(max(xs)-min(xs),max(ys)-min(ys),1)
            for x,y in self.punkte:
                cv2.circle(bild,(round(mitt[0]+(x-mx)*skala),round(mitt[1]-(y-my)*skala)),3,BLAU,-1,cv2.LINE_AA)
        _text(bild,f"{len(self.punkte)} Messpunkte",242,583,.45,GRAU)
        roh=stand.status.get("mag_xyz") if stand.online else None
        live="/".join(map(str,roh)) if isinstance(roh,list) and len(roh)==3 else "--"
        _text(bild,f"Live X/Y/Z  {live}",222,621,.49,HELL)


def _rahmen(bild,rect,farbe,rand):
    x,y,r,u=rect
    cv2.rectangle(bild,(x,y),(r,u),farbe,-1)
    cv2.rectangle(bild,(x,y),(r,u),rand,1)


def _schaltflaeche(bild,rect,text,betont):
    _rahmen(bild,rect,(51,74,60) if betont else (35,46,43),GRUEN if betont else LINIE)
    x,y,r,u=rect
    w=cv2.getTextSize(text,cv2.FONT_HERSHEY_SIMPLEX,.57,1)[0][0]
    _text(bild,text,(x+r-w)//2,(y+u)//2+6,.57,HELL)
