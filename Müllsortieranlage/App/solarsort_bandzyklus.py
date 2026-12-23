"""Koordiniert einen Förderbanddurchlauf zu genau einem Wagenauftrag."""

import time
from secrets import randbelow

from solarsort_wagen import MATERIAL, V3_SPERR_PHASEN, band_basiskennung


class Bandzyklus:
    def __init__(self, wagen, sende, uhr=time.monotonic):
        self.wagen = wagen
        self.sende = sende
        self.uhr = uhr
        self.phase = "AUS"
        self.meldung = ""
        self.sitzung = 0

    @property
    def aktiv(self):
        return self.phase != "AUS"

    def start(self):
        if self.aktiv:
            return "Bandautomatik laeuft bereits."
        status, frisch, _, beschaeftigt = self.wagen.band_status()
        basis = band_basiskennung(status)
        if not frisch:
            return "Wagenstatus fehlt. Wagen-WLAN verbinden und Stoppbestaetigung abwarten."
        if beschaeftigt:
            return "Warte auf die Antwort des Wagens."
        if basis is None:
            return "Wagen an die Basis stellen, bei STOPP die Basis bestaetigen, dann Hebel auf LINIE."
        jetzt = self.uhr()
        self.sitzung = randbelow(2**31 - 1) + 1
        self.basis = basis
        self.teil = 0
        self.box = None
        self.job = None
        self.letzter_puls = jetzt
        self.mega_antwort = jetzt
        self.frist = jetzt + 2.5
        self.phase = "START"
        self.meldung = "Starte Bandautomatik."
        if not self.sende(f"RC_START {self.sitzung}"):
            self.stoppe("Mega-Startbefehl fehlgeschlagen.")
        return self.meldung

    def stoppe(self, grund):
        if not self.aktiv:
            return
        self.phase = "AUS"
        self.meldung = grund
        self.sende("STOP")
        self.wagen.aktion("stop")

    def _puls(self, jetzt):
        if not self.sende(f"RC_KEEP {self.sitzung}"):
            self.stoppe("USB-Verbindung zum Mega verloren.")
            return False
        self.letzter_puls = jetzt
        return True

    def _basis_bereit(self):
        status, frisch, _, beschaeftigt = self.wagen.band_status()
        return frisch and not beschaeftigt and band_basiskennung(status) == self.basis

    def klassifiziert(self, teil, box):
        if not self.aktiv or self.phase != "SCAN" or teil != self.teil:
            return
        if box not in MATERIAL:
            self.stoppe("KI-Klasse unsicher. Gegenstand pruefen und Zyklus neu starten.")
            return
        if not self._basis_bereit():
            self.stoppe("Wagenfreigabe waehrend des Scans verloren.")
            return
        jetzt = self.uhr()
        if not self._puls(jetzt):
            return
        self.box = box
        self.phase = "UEBERGABE"
        self.frist = None  # Der Mega meldet, falls die Lichtschranke blockiert bleibt.
        self.meldung = f"Box {box} erkannt. Band laeuft und wartet auf den naechsten Gegenstand."
        if not self.sende(f"RC_TRANSFER {self.sitzung} {teil}"):
            self.stoppe("Vorschubbefehl fehlgeschlagen.")

    def mega(self, meldung):
        """Gibt nur bei einem neuen, gültigen Aufnahmeauftrag die Teilnummer zurück."""
        if not self.aktiv:
            return None
        felder = meldung.split()
        if len(felder) < 2 or felder[1] != str(self.sitzung):
            return None
        art = felder[0]
        if art == "RC_FEHLER":
            self.stoppe("Mega: " + " ".join(felder[2:]).replace("_", " "))
            return None
        jetzt = self.uhr()
        if art in ("RC_AN", "RC_OK"):
            self.mega_antwort = jetzt
            if art == "RC_AN" and self.phase == "START":
                self.phase = "WARTET_SCAN"
                self.frist = None
                self.meldung = "Band sucht den ersten Gegenstand."
            return None
        if (art == "RC_SCAN" and self.phase in ("WARTET_SCAN", "NAECHSTER_SCAN") and
                felder[2:] == [str(self.teil + 1)]):
            if not self._basis_bereit():
                self.stoppe("Wagen nicht an der bestaetigten Basis.")
                return None
            self.teil += 1
            self.phase = "SCAN"
            self.frist = jetzt + 60
            self.meldung = f"Gegenstand {self.teil} steht. Kameraaufnahme laeuft."
            return self.teil
        if art == "RC_BELADEN" and self.phase == "UEBERGABE" and felder[2:] == [str(self.teil)]:
            if not self._basis_bereit() or not self.wagen.band_auftrag(self.box, self.basis):
                self.stoppe("Uebergabe erkannt, aber Wagenauftrag abgelehnt. Mulde pruefen.")
                return None
            self.phase = "AUFTRAG"
            self.frist = jetzt + 3
            self.meldung = f"Band steht am naechsten Gegenstand. Sende Ziel Box {self.box}."
        return None

    def tick(self, mega_bereit):
        if not self.aktiv:
            return
        jetzt = self.uhr()
        if not mega_bereit or jetzt - self.mega_antwort >= 2.5:
            self.stoppe("Mega antwortet nicht. Bandzyklus beendet.")
            return
        status, frisch, eigener_job, beschaeftigt = self.wagen.band_status()
        if (not frisch or status.get("profil") != "BOX" or status.get("mode") != "LINIE" or
                status.get("auto") is not True):
            self.stoppe("Wagen nicht mehr in der verbundenen Boxautomatik.")
            return
        if self.phase not in ("AUFTRAG", "UNTERWEGS") and band_basiskennung(status) != self.basis:
            self.stoppe("Wagen hat die Ladeposition verlassen.")
            return
        if self.frist is not None and jetzt >= self.frist:
            self.stoppe("Zeitlimit im Bandzyklus: " + self.phase)
            return
        if jetzt - self.letzter_puls >= .35 and not self._puls(jetzt):
            return

        erwartete_ladung = self.basis[1] + 1
        if self.phase == "AUFTRAG" and not beschaeftigt:
            if (not eigener_job or status.get("job") != eigener_job or status.get("box") != self.box or
                    status.get("load_id") != erwartete_ladung or status.get("phase") not in V3_SPERR_PHASEN):
                self.stoppe("ESP32 hat die Abfahrt nicht bestaetigt. Band bleibt aus.")
                return
            self.job = eigener_job
            self.phase = "UNTERWEGS"
            self.frist = jetzt + 100
            self.meldung = f"Wagen bringt Gegenstand {self.teil} zu Box {self.box}. Band wartet."

        if self.phase == "UNTERWEGS":
            if (status.get("job") != self.job or status.get("load_id") != erwartete_ladung or
                    status.get("box") != self.box):
                self.stoppe("Wagenauftrag stimmt nicht mehr ueberein.")
                return
            if status.get("phase") == "FERTIG" and band_basiskennung(status) == (self.job, erwartete_ladung):
                if not self.sende(f"RC_NEXT {self.sitzung} {self.teil}"):
                    self.stoppe("Signal fuer naechsten Scan fehlgeschlagen.")
                    return
                self.basis = self.job, erwartete_ladung
                self.box = None
                self.phase = "NAECHSTER_SCAN"
                self.frist = jetzt + 3
                self.meldung = "Wagen wieder an der Basis. Scanne den wartenden Gegenstand."
            elif status.get("phase") not in V3_SPERR_PHASEN:
                self.stoppe("Wagen hat den Auftrag vor der bestaetigten Rueckkehr beendet.")
