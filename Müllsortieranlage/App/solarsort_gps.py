"""Routenformat und lokale Meterprojektion fuer die vorhandene SolarSort-GPS-API."""

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import tempfile

ERDE_M = 6_371_000
GPS_MAX_PUNKTE = 20
GPS_MAX_ETAPPE_M = 45
GPS_MAX_GESAMT_M = 160
GPS_MAX_START_M = 35
GPS_AKTIV = {"VORSCHAU", "UNO_BOOT", "UNO_FREIGABE", "MOTORPROBE", "FAHRT", "ZIELBEREICH"}


def _lon_delta(lon, referenz):
    return (lon - referenz + 180) % 360 - 180


def abstand(a, b):
    lat1, lat2 = math.radians(a[0]), math.radians(b[0])
    dlon = math.radians(_lon_delta(b[1], a[1]))
    h = math.sin((lat2 - lat1) / 2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2)**2
    return 2 * ERDE_M * math.asin(math.sqrt(max(0, min(1, h))))


def ost_nord(punkt, ursprung):
    ost = ERDE_M * math.radians(_lon_delta(punkt[1], ursprung[1])) * math.cos(math.radians(ursprung[0]))
    nord = ERDE_M * math.radians(punkt[0] - ursprung[0])
    return ost, nord


def aus_metern(ost, nord, ursprung):
    breite = ursprung[0] + math.degrees(nord / ERDE_M)
    laenge = ursprung[1] + math.degrees(ost / (ERDE_M * math.cos(math.radians(ursprung[0]))))
    return breite, (laenge + 180) % 360 - 180


def gps_position(objekt):
    if isinstance(objekt, dict):
        lat, lon = objekt.get("lat_e7"), objekt.get("lon_e7")
        if type(lat) is int and type(lon) is int and abs(lat) <= 900000000 and abs(lon) <= 1800000000:
            return lat / 1e7, lon / 1e7
    return None


@dataclass(frozen=True)
class Wegpunkt:
    breite: float
    laenge: float
    radius: int = 6
    halt: int = 0
    pwm: int = 80

    def __post_init__(self):
        if (type(self.breite) not in (int, float) or type(self.laenge) not in (int, float)
                or not -85 <= self.breite <= 85 or not -180 <= self.laenge <= 180):
            raise ValueError("Koordinaten ausserhalb des GPS-Planbereichs (Breite +/-85, Laenge +/-180).")
        for name, wert, unter, ober in (("Radius", self.radius, 6, 15), ("Halt", self.halt, 0, 15),
                                        ("PWM", self.pwm, 65, 100)):
            if type(wert) is not int or not unter <= wert <= ober:
                raise ValueError(f"{name} muss als ganze Zahl zwischen {unter} und {ober} liegen.")

    @property
    def position(self):
        # Dieselben gerundeten Koordinaten fuer Karte, Validierung und Uebertragung.
        return round(self.breite * 1e7) / 1e7, round(self.laenge * 1e7) / 1e7

    def wire(self):
        return f"{round(self.breite * 1e7)},{round(self.laenge * 1e7)},{self.radius},{self.halt},{self.pwm}"


def routendraht(punkte):
    return ";".join(p.wire() for p in punkte)


def routenlaenge(punkte):
    return sum(abstand(a.position, b.position) for a, b in zip(punkte, punkte[1:]))


def routenfehler(punkte):
    if not 1 <= len(punkte) <= GPS_MAX_PUNKTE:
        return "Setze 1 bis 20 Wegpunkte."
    for nummer, (a, b) in enumerate(zip(punkte, punkte[1:]), 1):
        distanz = abstand(a.position, b.position)
        minimum = a.radius + b.radius + 2
        if not minimum <= distanz <= GPS_MAX_ETAPPE_M:
            return f"Etappe {nummer} zu {nummer + 1} misst {distanz:.1f} m. Erlaubt: {minimum} bis 45 m."
    laenge = routenlaenge(punkte)
    if laenge > GPS_MAX_GESAMT_M:
        return f"Route misst {laenge:.1f} m. Erlaubt: hoechstens 160 m."
    return ""


def koordinaten_lesen(text):
    text = text.strip().replace("°", "")
    if ";" in text:
        teile = [t.strip().replace(",", ".") for t in text.split(";")]
    elif text.count(",") == 1:
        teile = [t.strip() for t in text.split(",")]
    else:
        teile = [t.replace(",", ".") for t in text.split()]
    try:
        if len(teile) != 2:
            raise ValueError
        return float(teile[0]), float(teile[1])
    except ValueError as exc:
        raise ValueError("Koordinaten als Breite, Laenge eingeben, z. B. 52.00000, 13.00000.") from exc


def route_speichern(pfad, punkte):
    if not 1 <= len(punkte) <= GPS_MAX_PUNKTE:
        raise ValueError("Setze mindestens einen Wegpunkt zum Speichern.")
    pfad = Path(pfad)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=pfad.parent,
                                         prefix=".gps_route-", delete=False) as datei:
            temp = Path(datei.name)
            json.dump({"version": 1, "waypoints": [asdict(p) for p in punkte]}, datei, indent=2)
            datei.write("\n")
        temp.replace(pfad)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def route_laden(pfad):
    with Path(pfad).open(encoding="utf-8-sig") as datei:
        daten = json.loads(datei.read(32769))
    if (not isinstance(daten, dict) or daten.get("version") != 1
            or not isinstance(daten.get("waypoints"), list)
            or not 1 <= len(daten["waypoints"]) <= GPS_MAX_PUNKTE):
        raise ValueError("Datei hat kein gueltiges SolarSort-Routenformat.")
    try:
        return [Wegpunkt(**punkt) for punkt in daten["waypoints"]]
    except TypeError as exc:
        raise ValueError("Ein Wegpunkt hat ungueltige Felder.") from exc
