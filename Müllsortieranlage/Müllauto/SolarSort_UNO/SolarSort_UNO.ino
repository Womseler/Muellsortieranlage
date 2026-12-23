#include <Arduino.h>
#include <SoftwareSerial.h>
#include <string.h>
#include <stdio.h>

// ELEGOO SmartCar Shield V1.1. Beim Einschalten keine Fahrfreigabe.
SoftwareSerial linkESP(10, 11); // RX, TX
const uint8_t PWM_L=6, PWM_R=5, DIR_L=8, DIR_R=7, STBY=3;
const uint8_t PIN_L=A2, PIN_M=A1, PIN_R=A0;
// Alle Zeit- und PWM-Werte sind Startwerte fuer die Inbetriebnahme.
const int PWM_STRECKE=85, PWM_KORREKTUR=72, PWM_STARK=95,
          PWM_LANGSAM=74, PWM_DREHEN=85, PWM_HALBWENDE=95;
const int PWM_LANGSAM_INNEN=65, PWM_LANGSAM_AUSSEN=80;
const int PWM_RUECKWAERTS=75, PWM_RUECKWAERTS_INNEN=65;
// Schwarzes Band: L/M/R 759/730/935. Untergrund: etwa 40 bis 60.
const int SCHWARZ_AN=420, SCHWARZ_AUS=370;
const unsigned long UART_TIMEOUT=450, FAHRT_MAX=40000, STRECKE_MAX=14000;
const unsigned long QUERMARKE_MAX=850;
const unsigned long KNOTEN_VORLAUF=195, ABBIEG_MIN=210, ABBIEG_MAX=1900, FREI_MAX=1500;
const unsigned long MARKER_MS=45, MITTE_MS=65, VERLUST_MS=125;
const unsigned long DOPPEL_STRICH_MAX=850, DOPPEL_LUECKE_MAX=1250, DOPPEL_MITTE_MS=50;
const unsigned long WENDE_PAUSE_MS=350, WENDE_OHNE_SPUR_MS=65, WENDE_MIN_MS=600, WENDE_MAX_MS=2600;
const unsigned long BOX_WARTE_MAX=20000, START_FENSTER_MS=750;
const unsigned long BASIS_ABFAHRT_MAX_MS=1800, BASIS_RUECKSTART_MAX_MS=6000;
const unsigned long BELADEMARKE_MAX_MS=4800, BASIS_HALT_MS=150;
const bool WENDE_RECHTS_BOX=true, WENDE_RECHTS_BASIS=true;
const char* const PROTOKOLL="AUTO7";

// K1 bis K3 liegen auf dem Knoten, nicht auf separaten Vorwarnstrichen.
// Ab Basis: Box 1 an K1 links, Box 2 an K2 rechts, Box 3/4 an K3 rechts/links.
// Auf dem Rueckweg gelten die Richtungen aus Sicht des Wagens.
const char* const HIN[]={ "", "L", "GR", "GGR", "GGL" };
const char* const ZURUECK[]={ "", "R", "LG", "LGG", "RGG" };
enum Fahrt {
  AUS, SPUR_DIREKT, SPUR, K_VORLAUF, K_LENKEN, MARKER_FREI, DOPPEL_ERSTER, DOPPEL_ZWEITER,
  BOX_PRUEFEN, BOX_WARTET, HALBWENDE_PAUSE, HALBWENDE_DREHEN, BELADEMARKE_VERLASSEN,
  BELADEHALT_PRUEFEN
};
enum Abschnitt {
  ABFAHRT_RUECK_DOPPEL, HIN_KNOTEN, HIN_DOPPEL, HIN_BOX, RUECK_DOPPEL, RUECK_KNOTEN,
  RUECK_BASIS, RUECK_BELADEMARKE
};
Fahrt fahrt=AUS;
Abschnitt abschnitt=HIN_KNOTEN;

uint32_t auftrag=0, startFreigabeId=0, gpsSession=0;
unsigned long gpsZuletzt=0, gpsBeginn=0;
const unsigned long GPS_WATCHDOG_MS=330, GPS_LIMIT_MS=120000;
const uint8_t GPS_PWM_MAX=100;
bool neuStartErlaubt=false;
unsigned long startFenster=0, seitStart=0, seitLebenszeichen=0;
unsigned long seitZustand=0, seitAbschnitt=0, seitMuster=0, zuletztGelesen=0;
unsigned long zuletztDiagnose=0;
uint8_t knoten=0, zielBox=0, muster=0, musterVorher=255;
int roh[3]={0,0,0};
bool optisch[3]={false,false,false};
uint8_t mitteZyklen=0, markerFreiZyklen=0;
char richtung='G', eingang[48];
uint8_t pos=0;
bool verwerfen=false, drehungSpurVerlassen=false, wendeSpurVerlassen=false;
bool wendeFang=false;
unsigned long seitFang=0, seitLuecke=0;
unsigned long seitBasisDoppel=0;

void ausgaengeAus() {
  digitalWrite(STBY,LOW);
  analogWrite(PWM_L,0);
  analogWrite(PWM_R,0);
}

void motor(int l,int r) {
  if (!l && !r) { ausgaengeAus(); return; }
  digitalWrite(DIR_L,l>=0 ? HIGH : LOW);
  digitalWrite(DIR_R,r>=0 ? HIGH : LOW);
  analogWrite(PWM_L,abs(l));
  analogWrite(PWM_R,abs(r));
  digitalWrite(STBY,HIGH);
}

void stopp() {
  ausgaengeAus();
  fahrt=AUS; gpsSession=0;
  neuStartErlaubt=false;
  startFreigabeId=0;
}

void antwort(const char* typ,uint32_t id,const char* grund) {
  linkESP.print(typ);
  linkESP.print(' ');
  linkESP.print((unsigned long)id);
  if (grund) { linkESP.print(' '); linkESP.print(grund); }
  linkESP.println();
}

void haltFehler(const char* grund) {
  uint32_t id=auftrag;
  stopp();
  Serial.print(F("HALT: ")); Serial.println(grund);
  antwort("ERR",id,grund);
}

void sensorLesen(unsigned long jetzt) {
  if (jetzt-zuletztGelesen<10) return;
  zuletztGelesen=jetzt;
  roh[0]=analogRead(PIN_L); roh[1]=analogRead(PIN_M); roh[2]=analogRead(PIN_R);
  for (uint8_t i=0;i<3;i++) {
    optisch[i]=(roh[i] >= (optisch[i] ? SCHWARZ_AUS : SCHWARZ_AN));
  }
  muster=(optisch[0]?4:0)|(optisch[1]?2:0)|(optisch[2]?1:0);
  if (muster!=musterVorher) { musterVorher=muster; seitMuster=jetzt; }
  mitteZyklen=(muster==2) ? min(10,mitteZyklen+1) : 0;
  markerFreiZyklen=(muster && muster!=7 && muster!=5) ? min(10,markerFreiZyklen+1) : 0;
}

void sensorAntwort() {
  char zeile[42];
  if (fahrt!=AUS) {
    snprintf(zeile,sizeof(zeile),"LINE %lu %d %d %d %u",(unsigned long)auftrag,
             roh[0],roh[1],roh[2],(unsigned)muster);
  } else {
    snprintf(zeile,sizeof(zeile),"SENS %d %d %d %u",roh[0],roh[1],roh[2],(unsigned)muster);
    Serial.println(zeile);
  }
  linkESP.println(zeile);
}

void leseBefehl(const char* s) {
  unsigned long id=0, freigabe=0;
  unsigned int box=0;
  char rest;
  int links=0,rechts=0;
  unsigned long jetzt=millis();
  if (gpsSession && (jetzt-gpsZuletzt>=GPS_WATCHDOG_MS || jetzt-gpsBeginn>=GPS_LIMIT_MS)) stopp();
  if (sscanf(s,"GHELLO %lu %c",&id,&rest)==1 && id) {
    if (fahrt!=AUS || gpsSession) return;
    stopp(); gpsSession=id; gpsZuletzt=gpsBeginn=jetzt;
    antwort("GREADY",gpsSession,nullptr);
    return;
  }
  if (sscanf(s,"GSTP %lu %c",&id,&rest)==1 && id && id==gpsSession) { stopp(); return; }
  if (sscanf(s,"GDR %lu %d %d %c",&id,&links,&rechts,&rest)==3 && id && id==gpsSession && fahrt==AUS) {
    // An dieser Schnittstelle keine ueberlangen Zahlen belassen: AVR-int ist 16 Bit.
    char erwartet[44];
    snprintf(erwartet,sizeof(erwartet),"GDR %lu %d %d",id,links,rechts);
    if (strcmp(s,erwartet)!=0 || links < -GPS_PWM_MAX || links > GPS_PWM_MAX ||
        rechts < -GPS_PWM_MAX || rechts > GPS_PWM_MAX) { stopp(); return; }
    gpsZuletzt=jetzt; motor(links,rechts);
    antwort("GACK",gpsSession,nullptr);
    return;
  }
  // HALT entwertet auch einen ggf. an der Box wartenden Auftrag.
  if (strcmp(s,"HALT")==0) { stopp(); return; }
  if (sscanf(s,"STOP %lu %c",&id,&rest)==1 && id) {
    // STOP ist eine frische Stoppquittung; nur an der Box bleibt der Job
    // im Stillstand fuer den spaeteren RETURN vorgemerkt.
    if (fahrt==BOX_WARTET) ausgaengeAus(); else stopp();
    neuStartErlaubt=true; startFenster=jetzt; startFreigabeId=id;
    antwort("STOPPED",id,PROTOKOLL);
  } else if (sscanf(s,"LINEGO %lu %lu %c",&id,&freigabe,&rest)==2 && id) {
    if (fahrt!=AUS || gpsSession || !neuStartErlaubt || freigabe!=startFreigabeId ||
        jetzt-startFenster>=START_FENSTER_MS) {
      antwort("ERR",id,"KEINE_STARTFREIGABE"); return;
    }
    neuStartErlaubt=false;
    if (muster==0 || muster==5 || muster==7) {
      sensorAntwort();
      antwort("ERR",id,"KEINE_LINIE_AM_START");
      return;
    }
    auftrag=id;
    seitLebenszeichen=jetzt;
    fahrt=SPUR_DIREKT;
    sensorAntwort();
  } else if (sscanf(s,"GO %lu %u %lu %c",&id,&box,&freigabe,&rest)==3 && id) {
    if (fahrt!=AUS || gpsSession || !neuStartErlaubt || freigabe!=startFreigabeId ||
        jetzt-startFenster>=START_FENSTER_MS) {
      antwort("ERR",id,"KEINE_STARTFREIGABE"); return;
    }
    neuStartErlaubt=false;
    // Zur Beladung steht die Mulde vorne am Band, der Frontsensor auf 101.
    if (box<1 || box>4 || muster!=5 || jetzt-seitMuster<MARKER_MS) {
      antwort("ERR",id,"NICHT_MITTIG_AM_START"); return;
    }
    auftrag=id; zielBox=box; knoten=0;
    abschnitt=ABFAHRT_RUECK_DOPPEL;
    seitStart=seitAbschnitt=seitLebenszeichen=seitZustand=jetzt;
    fahrt=BELADEMARKE_VERLASSEN;
    antwort("STARTED",auftrag,PROTOKOLL);
  } else if (sscanf(s,"RETURN %lu %u %lu %c",&id,&box,&freigabe,&rest)==3 && id) {
    if (fahrt!=BOX_WARTET || id!=auftrag || box!=zielBox || muster!=5 ||
        jetzt-seitZustand>=BOX_WARTE_MAX || !neuStartErlaubt || freigabe!=startFreigabeId ||
        jetzt-startFenster>=START_FENSTER_MS) {
      if (fahrt==BOX_WARTET) stopp();
      antwort("ERR",id,"KEINE_RUECKFAHRTFREIGABE"); return;
    }
    neuStartErlaubt=false;
    seitStart=seitAbschnitt=seitLebenszeichen=seitZustand=jetzt;
    fahrt=HALBWENDE_PAUSE;
    antwort("RETURNING",auftrag,PROTOKOLL);
  } else if (sscanf(s,"LIVE %lu %c",&id,&rest)==1 && id==auftrag && fahrt!=AUS) {
    seitLebenszeichen=jetzt;
    sensorAntwort();
  }
}

void uartLesen() {
  // Begrenzte Menge pro Durchlauf: Fahrt-Timeout bleibt unabhaengig vom Parser.
  uint8_t limit=64;
  while (linkESP.available() && limit--) {
    char c=linkESP.read();
    if (c=='\r') continue;
    if (c=='\n') {
      eingang[pos]=0;
      if (!verwerfen && pos) leseBefehl(eingang);
      pos=0; verwerfen=false;
    } else if (pos<sizeof(eingang)-1) {
      if (!verwerfen) eingang[pos++]=c;
    } else verwerfen=true;
  }
}

void weiterSpur(unsigned long jetzt) {
  fahrt=SPUR; seitAbschnitt=jetzt;
}
void folgeMuster(int gerade,int korrektur,int stark,unsigned long jetzt) {
  switch (muster) {
    case 2: motor(gerade,gerade); break;
    case 6: motor(korrektur,stark); break;
    case 4: motor(0,stark); break;
    case 3: motor(stark,korrektur); break;
    case 1: motor(stark,0); break;
    default:
      ausgaengeAus();
      if (jetzt-seitMuster>=VERLUST_MS) haltFehler("SPUR_VERLOREN");
      break;
  }
}

void markeGeradeUeberfahren() {
  int leistung=abschnitt==ABFAHRT_RUECK_DOPPEL ? -PWM_RUECKWAERTS : PWM_LANGSAM;
  motor(leistung,leistung);
}

void folgeLangsam(unsigned long jetzt) {
  if (abschnitt!=ABFAHRT_RUECK_DOPPEL) {
    folgeMuster(PWM_LANGSAM,PWM_LANGSAM_INNEN,PWM_LANGSAM_AUSSEN,jetzt);
    return;
  }
  // Bei Rueckwaertsfahrt nur kleine Korrekturen anhand der vorderen Sensoren.
  switch (muster) {
    case 2: motor(-PWM_RUECKWAERTS,-PWM_RUECKWAERTS); break;
    case 6: motor(-PWM_RUECKWAERTS,-PWM_RUECKWAERTS_INNEN); break;
    case 3: motor(-PWM_RUECKWAERTS_INNEN,-PWM_RUECKWAERTS); break;
    default:
      ausgaengeAus();
      if (jetzt-seitMuster>=VERLUST_MS) haltFehler("ABFAHRT_SPUR_VERLOREN");
      break;
  }
}

void doppelAblauf(unsigned long jetzt) {
  unsigned long dauer=jetzt-seitZustand;
  if (fahrt==DOPPEL_ERSTER) {
    if (dauer>=DOPPEL_STRICH_MAX) { haltFehler("DOPPEL_KEINE_LUECKE_TIMEOUT"); return; }
    if (muster==7) { markeGeradeUeberfahren(); return; }
    if (muster==2) {
      markeGeradeUeberfahren();
      // Den Zwischenraum als echten mittigen Strich erkennen.
      if (jetzt-seitMuster>=DOPPEL_MITTE_MS) {
        fahrt=DOPPEL_ZWEITER; seitZustand=jetzt; seitLuecke=seitMuster;
      }
    } else {
      if (muster==0 || muster==5) { haltFehler("DOPPEL_UNGUELTIG"); return; }
      folgeLangsam(jetzt);
    }
    return;
  }
  if (jetzt-seitLuecke>=DOPPEL_LUECKE_MAX) { haltFehler("DOPPEL_ZWEITER_TIMEOUT"); return; }
  if (muster!=7) {
    if (muster==5 || muster==0) { haltFehler("DOPPEL_UNGUELTIG"); return; }
    folgeLangsam(jetzt);
    return;
  }
  markeGeradeUeberfahren();
  if (jetzt-seitMuster<MARKER_MS) return;
  switch (abschnitt) {
    case ABFAHRT_RUECK_DOPPEL: break;  // Vor der Wende den zweiten Strich ganz verlassen.
    case HIN_DOPPEL: abschnitt=HIN_BOX; break;
    case RUECK_DOPPEL: abschnitt=RUECK_KNOTEN; break;
    case RUECK_BASIS:  // Vorwaerts weiter bis zur Belademarke am Band.
      abschnitt=RUECK_BELADEMARKE;
      seitBasisDoppel=jetzt;
      break;
    default: haltFehler("DOPPEL_AM_FALSCHEN_ABSCHNITT"); return;
  }
  fahrt=MARKER_FREI; seitZustand=jetzt; markerFreiZyklen=0;
}

void halbwende(unsigned long jetzt) {
  const unsigned long dauer=jetzt-seitZustand;
  const bool abfahrt=abschnitt==ABFAHRT_RUECK_DOPPEL;
  if (fahrt==HALBWENDE_PAUSE) {
    ausgaengeAus();
    if (muster!=(abfahrt ? 2 : 5)) { haltFehler("WENDEMARKE_VERRUTSCHT"); return; }
    if (dauer>=WENDE_PAUSE_MS) {
      fahrt=HALBWENDE_DREHEN; seitZustand=jetzt;
      wendeSpurVerlassen=false; wendeFang=false; mitteZyklen=0;
    }
    return;
  }
  if (dauer>=WENDE_MAX_MS) { haltFehler("HALBWENDE_TIMEOUT"); return; }
  if (muster==0 && jetzt-seitMuster>=WENDE_OHNE_SPUR_MS) wendeSpurVerlassen=true;
  if (wendeFang && muster!=2) { haltFehler("WENDE_AUSRICHTUNG_VERLOREN"); return; }
  if (wendeSpurVerlassen && muster==2 && dauer>=WENDE_MIN_MS) {
    if (!wendeFang) { wendeFang=true; seitFang=jetzt; }
    ausgaengeAus();
    if (jetzt-seitFang<MITTE_MS) return;
    if (abfahrt) {
      abschnitt=HIN_KNOTEN;
    } else {
      abschnitt=RUECK_DOPPEL; knoten=0;
      antwort("TURNED",auftrag,PROTOKOLL);
    }
    weiterSpur(jetzt);
    return;
  }
  if (wendeSpurVerlassen && muster==2 && jetzt-seitMuster>=MITTE_MS && dauer<WENDE_MIN_MS) {
    haltFehler("WENDE_ZU_FRUEH_SPUR"); return;
  }
  const bool rechts=abfahrt ? WENDE_RECHTS_BASIS : WENDE_RECHTS_BOX;
  const int l=rechts ? PWM_HALBWENDE : -PWM_HALBWENDE;
  motor(l,-l);
}

void folgeSpur(unsigned long jetzt) {
  if (fahrt==AUS) return;
  if (fahrt==BOX_WARTET) {
    ausgaengeAus();
    if (muster!=5) haltFehler("BOXMARKE_VERRUTSCHT");
    else if (jetzt-seitZustand>=BOX_WARTE_MAX) haltFehler("BOX_WARTE_TIMEOUT");
    return;
  }
  if (jetzt-seitLebenszeichen>=UART_TIMEOUT) { haltFehler("UART_TIMEOUT"); return; }
  if (fahrt==SPUR_DIREKT) {
    if (muster==5) haltFehler("ENDMARKE");
    else if (muster==7) {
      if (jetzt-seitMuster>=QUERMARKE_MAX) haltFehler("QUERMARKE_ZU_LANG");
      else motor(PWM_LANGSAM,PWM_LANGSAM);
    } else folgeMuster(PWM_STRECKE,PWM_KORREKTUR,PWM_STARK,jetzt);
    return;
  }
  if (jetzt-seitStart>=FAHRT_MAX || jetzt-seitAbschnitt>=STRECKE_MAX) {
    haltFehler("STRECKE_TIMEOUT"); return;
  }
  if (abschnitt==ABFAHRT_RUECK_DOPPEL && fahrt!=HALBWENDE_PAUSE && fahrt!=HALBWENDE_DREHEN &&
      jetzt-seitStart>=BASIS_RUECKSTART_MAX_MS) {
    haltFehler("BASIS_DOPPEL_TIMEOUT"); return;
  }
  if (abschnitt==RUECK_BELADEMARKE && fahrt!=BELADEHALT_PRUEFEN &&
      jetzt-seitBasisDoppel>=BELADEMARKE_MAX_MS) {
    haltFehler("BELADEMARKE_TIMEOUT"); return;
  }
  const unsigned long dauer=jetzt-seitZustand;
  if (fahrt==BELADEHALT_PRUEFEN) {
    ausgaengeAus();
    if (muster!=5) { haltFehler("BELADEMARKE_INSTABIL"); return; }
    if (dauer>=BASIS_HALT_MS) {
      stopp();
      antwort("HOME",auftrag,PROTOKOLL);
    }
    return;
  }
  if (fahrt==BELADEMARKE_VERLASSEN) {
    if (dauer>=BASIS_ABFAHRT_MAX_MS) { haltFehler("BASIS_ABFAHRT_TIMEOUT"); return; }
    if (muster==7) { haltFehler("MARKEN_ZU_DICHT"); return; }
    if (muster==5) markeGeradeUeberfahren();
    else {
      if (muster==2 && jetzt-seitMuster>=MITTE_MS) weiterSpur(jetzt);
      folgeLangsam(jetzt);
    }
    return;
  }
  if (fahrt==HALBWENDE_PAUSE || fahrt==HALBWENDE_DREHEN) { halbwende(jetzt); return; }
  if (fahrt==DOPPEL_ERSTER || fahrt==DOPPEL_ZWEITER) { doppelAblauf(jetzt); return; }
  if (fahrt==BOX_PRUEFEN) {
    ausgaengeAus();
    if (muster!=5) { haltFehler("BOXMARKE_INSTABIL"); return; }
    if (dauer>=MARKER_MS) {
      fahrt=BOX_WARTET; seitZustand=jetzt;
      char info[16]; snprintf(info,sizeof(info),"%u 101 %s",(unsigned)zielBox,PROTOKOLL);
      antwort("DOCKED",auftrag,info);
    }
    return;
  }
  if (fahrt==K_VORLAUF) {
    if (dauer<KNOTEN_VORLAUF) { motor(PWM_LANGSAM,PWM_LANGSAM); return; }
    fahrt=K_LENKEN; seitZustand=jetzt; mitteZyklen=0;
    drehungSpurVerlassen=false;
    return;
  }
  if (fahrt==K_LENKEN) {
    if (dauer>=ABBIEG_MAX) { haltFehler("KNOTEN_TIMEOUT"); return; }
    if (muster==5) { haltFehler("101_AM_KNOTEN"); return; }
    if (muster!=2 && jetzt-seitMuster>=25) drehungSpurVerlassen=true;
    if ((richtung=='G'||drehungSpurVerlassen) && dauer>=ABBIEG_MIN &&
        muster==2 && jetzt-seitMuster>=MITTE_MS && mitteZyklen>=5) {
      fahrt=MARKER_FREI; seitZustand=jetzt; markerFreiZyklen=0;
      const char* plan=(abschnitt==HIN_KNOTEN)?HIN[zielBox]:ZURUECK[zielBox];
      if (!plan[knoten]) abschnitt=(abschnitt==HIN_KNOTEN)?HIN_DOPPEL:RUECK_BASIS;
      return;
    }
    if (richtung=='L') motor(-PWM_DREHEN,PWM_DREHEN);
    else if (richtung=='R') motor(PWM_DREHEN,-PWM_DREHEN);
    else if (muster==7) motor(PWM_LANGSAM,PWM_LANGSAM);
    else folgeMuster(PWM_LANGSAM,PWM_LANGSAM_INNEN,PWM_LANGSAM_AUSSEN,jetzt);
    return;
  }
  if (fahrt==MARKER_FREI) {
    if (dauer>=FREI_MAX) { haltFehler("MARKE_NICHT_VERLASSEN_TIMEOUT"); return; }
    if (muster==5) { haltFehler("MARKEN_ZU_DICHT"); return; }
    if (muster==7) { markeGeradeUeberfahren(); return; }
    if (muster==2 && markerFreiZyklen>=7) {
      if (abschnitt==ABFAHRT_RUECK_DOPPEL) {
        if (jetzt-seitMuster>=MITTE_MS) {
          ausgaengeAus();
          fahrt=HALBWENDE_PAUSE; seitZustand=jetzt;
          return;
        }
      } else weiterSpur(jetzt);
    }
    folgeLangsam(jetzt);
    return;
  }
  if (muster==5) {
    ausgaengeAus();
    if (abschnitt==RUECK_BELADEMARKE) {
      fahrt=BELADEHALT_PRUEFEN; seitZustand=jetzt;
      return;
    }
    if (abschnitt!=HIN_BOX) { haltFehler("101_AM_FALSCHEN_ABSCHNITT"); return; }
    fahrt=BOX_PRUEFEN; seitZustand=jetzt;
    return;
  }
  if (muster==7) {
    if (abschnitt==HIN_BOX || abschnitt==RUECK_BELADEMARKE) {
      haltFehler(abschnitt==HIN_BOX ? "111_STATT_101_AN_BOX" : "111_STATT_101_AN_BASIS"); return;
    }
    if (jetzt-seitMuster<MARKER_MS) { markeGeradeUeberfahren(); return; }
    if (abschnitt==HIN_KNOTEN || abschnitt==RUECK_KNOTEN) {
      const char* plan=(abschnitt==HIN_KNOTEN)?HIN[zielBox]:ZURUECK[zielBox];
      richtung=plan[knoten];
      if (!richtung) { haltFehler("KNOTEN_UNERWARTET"); return; }
      ++knoten; fahrt=K_VORLAUF; seitZustand=jetzt;
    } else {
      fahrt=DOPPEL_ERSTER; seitZustand=jetzt;
    }
    return;
  }
  if (abschnitt==HIN_BOX || abschnitt==RUECK_BASIS || abschnitt==RUECK_BELADEMARKE ||
      abschnitt==ABFAHRT_RUECK_DOPPEL) folgeLangsam(jetzt);
  else folgeMuster(PWM_STRECKE,PWM_KORREKTUR,PWM_STARK,jetzt);
}

void setup() {
  digitalWrite(STBY,LOW); pinMode(STBY,OUTPUT);
  pinMode(PWM_L,OUTPUT); pinMode(PWM_R,OUTPUT);
  pinMode(DIR_L,OUTPUT); pinMode(DIR_R,OUTPUT);
  stopp();
  linkESP.begin(9600);
  Serial.begin(115200);
  Serial.println(F("SolarSort UNO: Direktfahrt und Boxautomatik. Antrieb aus."));
}
void loop() {
  unsigned long jetzt=millis();
  if (gpsSession && (jetzt-gpsZuletzt>=GPS_WATCHDOG_MS || jetzt-gpsBeginn>=GPS_LIMIT_MS)) stopp();
  // Erst Ablauf pruefen, dann FIFO lesen. Ein gepufferter LIVE-Befehl darf
  // einen bereits abgelaufenen Fahrt-Watchdog nicht wieder freigeben.
  if (fahrt!=AUS && fahrt!=BOX_WARTET && jetzt-seitLebenszeichen>=UART_TIMEOUT)
    haltFehler("UART_TIMEOUT");
  sensorLesen(jetzt);
  uartLesen();
  folgeSpur(millis());
  if (!gpsSession && fahrt==AUS && !(neuStartErlaubt && millis()-startFenster<START_FENSTER_MS) &&
      millis()-zuletztDiagnose>=300) {
    zuletztDiagnose=millis();
    sensorAntwort();
  }
}
