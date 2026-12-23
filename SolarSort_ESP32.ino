#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <esp_random.h>
#include <driver/gpio.h>
#include "Einstellungen.h"
#include "GpsRoute.h"
#include "Energie.h"

void gpsUart(const char* s);
bool gpsAntriebAktiv();

const uint8_t UNO_RX=16, UNO_TX=17, SERVO=18, ENDE=27, LINIE=25, GPS_MODE=26;
const uint8_t GPS_RX=32, GPS_TX=33;
constexpr int ENDE_UNTEN = ENDESCHALTER_NACH_3V3 ? HIGH : LOW;
const gpio_num_t LADEAUSGANG=GPIO_NUM_14;  // Vorhandener Ladeausgang, LOW-aktiv. Bleibt HIGH.
const unsigned long WEG_MAX_MS=42000, SCHALTER_MS=60, SENSOR_TIMEOUT=400;
const char* UNO_PROTOKOLL="AUTO7";
unsigned long seitSchalter=0, letzteDirektAntwort=0;
bool boxProfil=false, boxWartetAufLinie=false, direktBereit=false, schalterBekannt=false;
uint8_t schalterVorher=0;
bool autoFreigabe=false;
bool gewendet=false, angedockt=false;
const int RUHE=1500, KIPP=900;
const unsigned long PC_TIMEOUT=1700, UART_PULS=90, ANTWORT_MAX=650, STOPP_WIEDERHOL_MS=130;
const unsigned long AUSROLL_MS=2000;
WebServer web(80);
const char* headerNamen[]={"X-SolarSort-Key"};
enum Phase {
  HOME_NOETIG, BEREIT, BELADE_WARTE, START_ACK, GO_ACK, FAHRT,
  KIPP_ACK, AUSROLLEN, KIPP_ACK_2, HEBEN, HALTEN, SENKEN, UNTEN_PRUEFEN,
  RUECK_STOPP, RETURN_ACK, RUECKFAHRT, HOME_STOPP, FERTIG, FEHLER
};
Phase phase=BEREIT;
const char* info="Fuer Direktfahrt zuerst auf STOPP stellen.";
uint32_t folge=0, job=0, warteId=0, ruheStopId=0, letztesBeladeId=0;
unsigned long seitPhase=0, letzteLease=0, letztesLive=0, letzteSensoren=0, letzterStop=0;
bool apBereit=false, pwmBereit=false, sensorInfo=false, antriebAusBestaetigt=false;
int rohL=0, rohM=0, rohR=0, bits=0, puls=RUHE;
gpsroute::Fix gFix;
int box=0;
char uartZeile[72], gpsZeile[100];
uint8_t uartPos=0, gpsPos=0;
bool uartVerwerfen=false, gpsVerwerfen=false;

EnergieMessung solarEnergie(Wire, INA_SOLAR_ADRESSE, INA_SOLAR_SHUNT_OHM);
EnergieMessung esp32Energie(Wire1, INA_ESP32_ADRESSE, INA_ESP32_SHUNT_OHM);
uint32_t energieZuletzt=0, energieAusgabeZuletzt=0;
bool solarAlsNaechstes=true, energieAusgabe=false;

void energieAusgabeUmschalten() {
  energieAusgabe=!energieAusgabe;
  Serial.println(energieAusgabe ? "Energieanzeige EIN (Solar und ESP32)." : "Energieanzeige AUS.");
}
void energieTick(uint32_t jetzt) {
  // Je Schleife hoechstens einen Sensor abfragen, mit begrenztem I2C-Timeout.
  if (jetzt-energieZuletzt>=125) {
    energieZuletzt=jetzt;
    (solarAlsNaechstes ? solarEnergie : esp32Energie).tick(jetzt);
    solarAlsNaechstes=!solarAlsNaechstes;
  }
  if (energieAusgabe && jetzt-energieAusgabeZuletzt>=1000) {
    energieAusgabeZuletzt=jetzt;
    const EnergieWert* werte[]={&solarEnergie.wert(), &esp32Energie.wert()};
    const char* namen[]={"SOLAR", "ESP32"};
    for (size_t i=0; i<2; ++i) {
      const EnergieWert& w=*werte[i];
      if (w.gueltig) {
        Serial.printf("%s | %.3f V | %.3f A | %.3f W | %.6f Wh\n",
                      namen[i],w.volt,w.ampere,w.watt,w.wattstunden);
      } else {
        Serial.printf("%s | %s | bisher %.6f Wh\n",namen[i],w.status,w.wattstunden);
      }
    }
  }
}

const char* phasenname() {
  switch(phase) {
    case HOME_NOETIG:return "HOME_NOETIG";
    case BEREIT:return "BEREIT";
    case BELADE_WARTE:return "BELADE_WARTE";
    case START_ACK:return "START_ACK";
    case GO_ACK:return "GO_ACK";
    case FAHRT:return "FAHRT";
    case KIPP_ACK:return "KIPP_ACK";
    case AUSROLLEN:return "AUSROLLEN";
    case KIPP_ACK_2:return "KIPP_ACK_2";
    case HEBEN:return "HEBEN";
    case HALTEN:return "HALTEN";
    case SENKEN:return "SENKEN";
    case UNTEN_PRUEFEN:return "UNTEN_PRUEFEN";
    case RUECK_STOPP:return "RUECK_STOPP";
    case RETURN_ACK:return "RETURN_ACK";
    case RUECKFAHRT:return "RUECKFAHRT";
    case HOME_STOPP:return "HOME_STOPP";
    case FERTIG:return "FERTIG";
    case FEHLER:return "FEHLER";
  }
  return "FEHLER";
}
void setzePhase(Phase p,const char* text) {
  phase=p; info=text; seitPhase=millis();
}
uint8_t schalterLesen() {
  return (digitalRead(LINIE)==LOW ? 1 : 0) | (digitalRead(GPS_MODE)==LOW ? 2 : 0);
}
bool linienmodus() { return schalterLesen()==1; }
bool stoppmodus() { return schalterLesen()==0; }
bool direktAktiv() { return !boxProfil && phase>=START_ACK && phase<=FAHRT; }
const char* modus() {
  bool l=digitalRead(LINIE)==LOW, g=digitalRead(GPS_MODE)==LOW;
  return l ? (g?"FEHLER":"LINIE") : (g?"GPS":"STOPP");
}
bool unten() { return digitalRead(ENDE)==ENDE_UNTEN; }
bool leaseNoetig() {
  return boxProfil && phase>=BELADE_WARTE && phase<=HOME_STOPP;
}
bool jobFreigegeben() {
  return autoFreigabe && linienmodus() && millis()-letzteLease<PC_TIMEOUT;
}
uint32_t neueId() { if (++folge==0) ++folge; return folge; }
void stopZeile(uint32_t id) {
  Serial2.printf("STOP %lu\n",(unsigned long)id);
  letzterStop=millis();
}
uint32_t sendeStop() {
  antriebAusBestaetigt=false;
  uint32_t id=neueId();
  stopZeile(id);
  return id;
}
void ruheStoppSenden() {
  // Ein angebrochener UART-Befehl wird vor HALT sicher ungueltig gemacht.
  Serial2.print("!\nHALT\n");
  stopZeile(ruheStopId);
}
void ruheStoppAnfordern() {
  antriebAusBestaetigt=false;
  ruheStopId=neueId();
  ruheStoppSenden();
}
void startFreigabeAnfordern() {
  warteId=sendeStop();
  setzePhase(START_ACK,"Warte auf Stoppbestaetigung vom UNO.");
}
void pulsSetzen(int us) {
  if (pwmBereit) ledcWrite(SERVO,us ? us*16384UL/20000UL : 0);
}
void sperre(const char* grund) {
  // HALT verwirft auch einen noch an der Box wartenden Auftrag.
  if (!ruheStopId) ruheStoppAnfordern();
  pulsSetzen(0);
  autoFreigabe=false; boxWartetAufLinie=false;
  direktBereit=false; schalterBekannt=false;
  warteId=0;
  setzePhase(FEHLER,grund);
}
bool sensorSpeichern(int l,int m,int r,int b) {
  if (l<0 || l>1023 || m<0 || m>1023 || r<0 || r>1023 || b<0 || b>7) return false;
  rohL=l; rohM=m; rohR=r; bits=b; sensorInfo=true; letzteSensoren=millis();
  return true;
}
void uartBefehl(const char* s) {
  unsigned long id=0;
  unsigned int markBox=0;
  int l,m,r,b;
  char version[8]={0}, rest;
  bool stoppAntwort=sscanf(s,"STOPPED %lu %7s %c",&id,version,&rest)==2 && id;
  if (stoppAntwort && id==ruheStopId) {
    if (strcmp(version,UNO_PROTOKOLL)==0) {
      ruheStopId=0;
      antriebAusBestaetigt=true;
    }
    return;
  }
  if (sscanf(s,"SENS %d %d %d %d %c",&l,&m,&r,&b,&rest)==4) {
    if (phase!=FAHRT && phase!=RUECKFAHRT) sensorSpeichern(l,m,r,b);
    return;
  }
  if (sscanf(s,"LINE %lu %d %d %d %d %c",&id,&l,&m,&r,&b,&rest)==5) {
    if (id!=job || !linienmodus() ||
        !(direktAktiv() || (leaseNoetig() && jobFreigegeben())) ||
        !sensorSpeichern(l,m,r,b)) return;
    if (!boxProfil) {
      letzteDirektAntwort=millis();
      if (phase==GO_ACK) setzePhase(FAHRT,"Wagen folgt der Linie.");
    }
    return;
  }
  if (s[0]=='G') { gpsUart(s); return; }
  if (direktAktiv() && linienmodus()) {
    if (phase==START_ACK && stoppAntwort && id==warteId) {
      if (strcmp(version,UNO_PROTOKOLL)!=0) {
        sperre("Bitte den mitgelieferten UNO-Sketch hochladen."); return;
      }
      warteId=0;
      Serial2.printf("LINEGO %lu %lu\n",(unsigned long)job,id);
      letztesLive=millis();
      setzePhase(GO_ACK,"UNO prueft die Linie.");
    } else if (strstr(s,"ERR ")==s && sscanf(s,"ERR %lu",&id)==1 && id==job) {
      if (strstr(s,"ENDMARKE")) {
        sperre("Endmarke 101 erreicht. Zum Neustart auf STOPP.");
        setzePhase(BEREIT,"Endmarke 101 erreicht. Zum Neustart auf STOPP.");
      } else if (strstr(s,"KEINE_LINIE_AM_START")) {
        sperre("Wagen auf die Spur setzen und ueber STOPP erneut starten.");
      } else if (strstr(s,"SPUR_VERLOREN")) {
        sperre("Spur verloren. Zum Neustart auf STOPP.");
      } else {
        sperre("UNO hat angehalten. Zum Neustart auf STOPP.");
      }
    }
    return;
  }
  if (!leaseNoetig() || !jobFreigegeben()) return;
  if (stoppAntwort && id==warteId) {
    if (strcmp(version,UNO_PROTOKOLL)!=0) {
      sperre("Bitte den mitgelieferten UNO-Sketch (AUTO7) hochladen."); return;
    }
    warteId=0;
    antriebAusBestaetigt=true;
    if (phase==START_ACK) {
      if (!unten()) { sperre("Mulde am Start nicht unten."); return; }
      antriebAusBestaetigt=false;
      Serial2.printf("GO %lu %d %lu\n",(unsigned long)job,box,id);
      letztesLive=millis();
      setzePhase(GO_ACK,"Warte auf Fahrbestaetigung.");
    } else if (phase==KIPP_ACK) {
      setzePhase(AUSROLLEN,"Treiber aus. Warte vor dem Kippen auf Ausrollen.");
    } else if (phase==KIPP_ACK_2) {
      if (!unten() || !angedockt || gewendet) {
        sperre("Kippfreigabe verloren."); return;
      }
      puls=RUHE; pulsSetzen(puls);
      setzePhase(HEBEN,"Mulde hebt an.");
    } else if (phase==RUECK_STOPP) {
      if (!unten()) { sperre("Mulde fuer Rueckfahrt nicht unten."); return; }
      antriebAusBestaetigt=false;
      Serial2.printf("RETURN %lu %d %lu\n",(unsigned long)job,box,id);
      letztesLive=millis();
      setzePhase(RETURN_ACK,"Warte auf Annahme der Wende und Rueckfahrt.");
    } else if (phase==HOME_STOPP) {
      setzePhase(FERTIG,"Beladeposition erreicht. UNO-Stopp bestaetigt. Warte auf naechste Beladung.");
    }
  } else if (sscanf(s,"STARTED %lu %7s %c",&id,version,&rest)==2 &&
             strcmp(version,UNO_PROTOKOLL)==0 && id==job && phase==GO_ACK) {
    setzePhase(FAHRT,"Wagen faehrt zur Box.");
  } else if (sscanf(s,"TURNED %lu %7s %c",&id,version,&rest)==2 &&
             strcmp(version,UNO_PROTOKOLL)==0 && id==job) {
    if (phase!=RUECKFAHRT) { sperre("Wende ausserhalb der Rueckfahrt."); return; }
    if (gewendet) return;
    gewendet=true;
    info="Wende an der Box bestaetigt. Wagen faehrt vorwaerts zur Basis.";
  } else if (sscanf(s,"DOCKED %lu %u 101 %7s %c",&id,&markBox,version,&rest)==3 &&
             strcmp(version,UNO_PROTOKOLL)==0 && id==job && phase==FAHRT) {
    if (gewendet || markBox!=(unsigned int)box || !unten()) {
      sperre("Keine Kippfreigabe: Route, Wendezustand oder Mulde ungueltig."); return;
    }
    angedockt=true;
    warteId=sendeStop();
    setzePhase(KIPP_ACK,"Frontmarke 101 nach Sollroute. Fordere Antrieb aus an.");
  } else if (sscanf(s,"RETURNING %lu %7s %c",&id,version,&rest)==2 &&
             strcmp(version,UNO_PROTOKOLL)==0 && id==job && phase==RETURN_ACK) {
    setzePhase(RUECKFAHRT,"Mulde unten. Wagen wendet jetzt an der Box.");
  } else if (sscanf(s,"HOME %lu %7s %c",&id,version,&rest)==2 &&
             strcmp(version,UNO_PROTOKOLL)==0 && id==job && phase==RUECKFAHRT) {
    if (!gewendet) { sperre("Basis zu frueh: Boxwende fehlt."); return; }
    warteId=sendeStop();
    setzePhase(HOME_STOPP,"Start und Wende gemeldet. Warte auf frischen Stopp.");
  } else if (strstr(s,"ERR ")==s && sscanf(s,"ERR %lu",&id)==1 && id==job) {
    if (strstr(s,"UART_TIMEOUT")) sperre("UNO: Verbindung verloren.");
    else if (phase==GO_ACK && strstr(s,"NICHT_MITTIG_AM_START"))
      sperre("Basisstart: Front zum Band und Frontsensoren mittig auf 101 stellen.");
    else if (strstr(s,"BASIS_DOPPEL_TIMEOUT")) sperre("Basis-Doppelstrich bei Rueckwaertsfahrt nicht erkannt.");
    else if (strstr(s,"SPUR_VERLOREN")) sperre("UNO: Spur verloren. Kein Kippen.");
    else if (strstr(s,"TIMEOUT")) sperre("UNO: Zeitlimit erreicht.");
    else sperre("UNO: Navigation oder Sensorfreigabe ungueltig.");
  } else if (sscanf(s,"ARRIVED %lu",&id)==1 && id==job) {
    sperre("Alte ARRIVED-Meldung reicht nicht. Keine Kippfreigabe.");
  }
}
void uartLesen() {
  int limit=180;
  while (Serial2.available() && limit--) {
    char c=Serial2.read();
    if (c=='\r') continue;
    if (c=='\n') {
      uartZeile[uartPos]=0;
      if (!uartVerwerfen && uartPos) uartBefehl(uartZeile);
      uartPos=0; uartVerwerfen=false;
    } else if (uartPos<sizeof(uartZeile)-1) {
      if (!uartVerwerfen) uartZeile[uartPos++]=c;
    } else uartVerwerfen=true;
  }
}
void gpsLesen() {
  int limit=100;
  while (Serial1.available() && limit--) {
    char c=Serial1.read();
    if (c=='\r') continue;
    if (c=='\n') {
      gpsZeile[gpsPos]=0;
      if (!gpsVerwerfen && gpsPos) gpsroute::gga(gpsZeile,(uint32_t)millis(),gFix);
      gpsPos=0; gpsVerwerfen=false;
    } else if (gpsPos<sizeof(gpsZeile)-1) {
      if (!gpsVerwerfen) gpsZeile[gpsPos++]=c;
    } else gpsVerwerfen=true;
  }
}
void direktTick() {
  const unsigned long jetzt=millis();
  const uint8_t schalter=schalterLesen();
  if (schalter!=1 && direktAktiv()) {
    sperre("Hebel ausserhalb LINIE. UNO-Stopp angefordert.");
    setzePhase(BEREIT,"Hebel ausserhalb LINIE. UNO-Stopp angefordert.");
    return;
  }
  if (!schalterBekannt || schalter!=schalterVorher) {
    schalterVorher=schalter; schalterBekannt=true; seitSchalter=jetzt;
  }
  if (schalter!=1) {
    if (schalter!=0) direktBereit=false;
    else if (!direktBereit && antriebAusBestaetigt && jetzt-seitSchalter>=SCHALTER_MS) {
      direktBereit=true;
      setzePhase(BEREIT,"Kippschalter auf LINIE stellen.");
    }
    return;
  }
  if (direktBereit && jetzt-seitSchalter>=SCHALTER_MS) {
    direktBereit=false;
    job=neueId(); box=0; sensorInfo=false;
    startFreigabeAnfordern();
    return;
  }
  const unsigned long dauer=jetzt-seitPhase;
  if (phase==START_ACK) {
    if (dauer>=ANTWORT_MAX) {
      sperre("UNO antwortet nicht. Akku und UART pruefen.");
    } else if (jetzt-letzterStop>=STOPP_WIEDERHOL_MS) {
      stopZeile(warteId);
    }
  } else if (phase==GO_ACK && dauer>=ANTWORT_MAX) {
    sperre("Keine Fahrbestaetigung. Bitte den mitgelieferten UNO-Sketch hochladen.");
  } else if (phase==FAHRT) {
    if (jetzt-letzteDirektAntwort>=SENSOR_TIMEOUT) sperre("UNO-Verbindung unterbrochen. Zum Neustart auf STOPP.");
    else if (jetzt-letztesLive>=UART_PULS) {
      letztesLive=jetzt; Serial2.printf("LIVE %lu\n",(unsigned long)job);
    }
  }
}

void fortschritt() {
  unsigned long jetzt=millis(), dauer=jetzt-seitPhase;
  if (boxWartetAufLinie) {
    if (stoppmodus()) return;
    boxWartetAufLinie=false;
    if (linienmodus()) setzePhase(BEREIT,"Basis bestaetigt. Warte auf Ziel und Beladung.");
  }
  if (autoFreigabe && !linienmodus()) {
    sperre("Moduswechsel: UNO-Stopp angefordert."); return;
  }
  if (leaseNoetig() && !jobFreigegeben()) {
    sperre("PC-Verbindung abgelaufen. UNO-Stopp angefordert."); return;
  }
  if (warteId && dauer<ANTWORT_MAX && jetzt-letzterStop>=STOPP_WIEDERHOL_MS) stopZeile(warteId);
  bool muldeMussUnten = (phase>=BELADE_WARTE && phase<=KIPP_ACK_2) ||
                        (phase>=RUECK_STOPP && phase<=HOME_STOPP);
  if (muldeMussUnten && !unten()) {
    sperre("Mulde nicht unten. Keine Fahrt/Kippfreigabe."); return;
  }
  if (phase==BELADE_WARTE && dauer>=BELADE_WARTE_MS) {
    startFreigabeAnfordern();
    return;
  }
  if ((phase==START_ACK || phase==GO_ACK ||
       phase==KIPP_ACK || phase==KIPP_ACK_2 || phase==RUECK_STOPP ||
       phase==RETURN_ACK || phase==HOME_STOPP) && dauer>=ANTWORT_MAX) {
    sperre("Keine passende UNO-Bestaetigung. UNO-Stopp angefordert."); return;
  }
  if (phase==FAHRT || phase==RUECKFAHRT) {
    if (dauer>=WEG_MAX_MS) { sperre("Fahrt-Zeitlimit. UNO-Stopp angefordert."); return; }
    if (jetzt-letztesLive>=UART_PULS) {
      letztesLive=jetzt; Serial2.printf("LIVE %lu\n",(unsigned long)job);
    }
  }
  if (phase==AUSROLLEN && dauer>=AUSROLL_MS) {
    warteId=sendeStop(); setzePhase(KIPP_ACK_2,"Zweite Stoppbestaetigung.");
  } else if (phase==HEBEN && dauer>=50) {
    puls=max(KIPP,puls-25); pulsSetzen(puls); seitPhase=jetzt;
    if (puls==KIPP) setzePhase(HALTEN,"Mulde gekippt: Haltezeit laeuft.");
  } else if (phase==HALTEN && dauer>=KIPP_HALTE_MS) {
    if (unten()) { sperre("Endschalter hat oben nicht freigegeben."); return; }
    setzePhase(SENKEN,"Mulde senkt ab.");
  } else if (phase==SENKEN && dauer>=50) {
    puls=min(RUHE,puls+25); pulsSetzen(puls); seitPhase=jetzt;
    if (puls==RUHE) setzePhase(UNTEN_PRUEFEN,"Pruefe Ruhelage.");
  } else if (phase==UNTEN_PRUEFEN && dauer>=500) {
    pulsSetzen(0);
    if (!unten()) { sperre("Mulde nach dem Absenken nicht unten."); return; }
    warteId=sendeStop();
    setzePhase(RUECK_STOPP,"Mulde unten. Pruefe Freigabe zur Rueckfahrt.");
  }
}

bool zugang() {
  if (web.header("X-SolarSort-Key")==API_KEY) return true;
  web.send(401,"application/json","{\"error\":\"API-Schluessel stimmt nicht\"}");
  return false;
}
void jsonStatus(int code) {
  char b[900];
  unsigned long jetzt=millis();
  bool frisch=sensorInfo && jetzt-letzteSensoren<950;
  bool gpsFrisch=gFix.frisch(jetzt);
  bool antriebAktiv=phase==GO_ACK || phase==FAHRT || phase==RETURN_ACK ||
                    phase==RUECKFAHRT || gpsAntriebAktiv();
  snprintf(b,sizeof(b),
    "{\"api\":3,\"phase\":\"%s\",\"info\":\"%s\",\"job\":%lu,\"box\":%d,"
    "\"mode\":\"%s\",\"down\":%s,\"pwm\":%s,\"line\":[%d,%d,%d],"
    "\"bits\":%d,\"sensor_fresh\":%s,\"drive_off\":%s,\"gps\":\"%s\","
    "\"drive_active\":%s,\"profil\":\"%s\",\"sensor_seen\":%s,\"auto\":%s,\"load_id\":%lu,"
    "\"turned\":%s,\"docked\":%s}",
    phasenname(),info,(unsigned long)job,box,modus(),unten()?"true":"false",
    pwmBereit?"true":"false",rohL,rohM,rohR,bits,frisch?"true":"false",
    antriebAusBestaetigt?"true":"false", !gpsFrisch?"KEIN_SIGNAL":gFix.hatPos?"FIX":"SUCHT_FIX",
    antriebAktiv?"true":"false",boxProfil?"BOX":"DIREKT",sensorInfo?"true":"false",autoFreigabe?"true":"false",
    (unsigned long)letztesBeladeId,gewendet?"true":"false",angedockt?"true":"false");
  web.sendHeader("Cache-Control","no-store");
  web.send(code,"application/json",b);
}
void energieJsonWert(char* p,size_t n,const EnergieWert& w) {
  if (w.gueltig) {
    snprintf(p,n,"{\"status\":\"%s\",\"v\":%.4f,\"a\":%.5f,\"w\":%.5f,\"wh\":%.8f}",
             w.status,w.volt,w.ampere,w.watt,w.wattstunden);
  } else {
    snprintf(p,n,"{\"status\":\"%s\",\"v\":null,\"a\":null,\"w\":null,\"wh\":%.8f}",
             w.status,w.wattstunden);
  }
}
void energieAPI() {
  if (!zugang()) return;
  char solar[164], esp32[164], json[380];
  energieJsonWert(solar,sizeof(solar),solarEnergie.wert());
  energieJsonWert(esp32,sizeof(esp32),esp32Energie.wert());
  snprintf(json,sizeof(json),"{\"solar\":%s,\"esp32\":%s}",solar,esp32);
  web.sendHeader("Cache-Control","no-store");
  web.send(200,"application/json",json);
}
uint32_t numerisch(const char* name) {
  String a=web.arg(name);
  if (!a.length() || a.length()>10 || (a.length()==10 && a.compareTo("4294967295")>0)) return 0;
  for(unsigned int i=0;i<a.length();i++) if(a[i]<'0' || a[i]>'9') return 0;
  return (uint32_t)strtoul(a.c_str(),nullptr,10);
}
#include "GpsSteuerung.h"

void autoAPI() {
  if (!zugang()) return;
  if (gpsAktiv() || direktAktiv() || leaseNoetig() || !antriebAusBestaetigt ||
      (!stoppmodus() && !(boxProfil && linienmodus())) ||
      !unten() || !pwmBereit || numerisch("home_ok")!=1) { jsonStatus(409); return; }
  boxProfil=true; boxWartetAufLinie=stoppmodus(); direktBereit=false;
  autoFreigabe=true; job=0; box=0; warteId=0;
  gewendet=false; angedockt=false;
  setzePhase(BEREIT,boxWartetAufLinie?"Basis bestaetigt. Front zum Band auf 101, dann Hebel auf LINIE.":"Automatik bereit. Warte auf Ziel und bestaetigte Beladung.");
  jsonStatus(202);
}
void auftragAPI() {
  if (!zugang()) return;
  uint32_t ziel=numerisch("box"), beladeId=numerisch("load_id");
  if (!boxProfil || !autoFreigabe || (phase!=BEREIT && phase!=FERTIG) ||
      !linienmodus() || !unten() || !pwmBereit || !antriebAusBestaetigt || ziel<1 || ziel>4 ||
      numerisch("beladen")!=1 || !beladeId || beladeId<=letztesBeladeId) {
    jsonStatus(409); return;
  }
  letztesBeladeId=beladeId;
  sensorInfo=false;
  job=neueId(); box=(int)ziel; letzteLease=millis(); warteId=0;
  gewendet=false; angedockt=false;
  setzePhase(BELADE_WARTE,"Uebergabe bestaetigt. Abfahrtswartezeit laeuft.");
  jsonStatus(202);
}
void leaseAPI() {
  if (!zugang()) return;
  if (!leaseNoetig() || !job || numerisch("job")!=job) { jsonStatus(409); return; }
  if (!jobFreigegeben()) { sperre("Verspaetetes Lebenszeichen abgelehnt."); jsonStatus(409); return; }
  letzteLease=millis(); jsonStatus(200);
}
void direktAPI() {
  if (!zugang()) return;
  if (!stoppmodus() || !antriebAusBestaetigt || direktAktiv() || leaseNoetig() || gpsAktiv()) {
    jsonStatus(409); return;
  }
  autoFreigabe=false; boxWartetAufLinie=false;
  boxProfil=false; schalterBekannt=true; schalterVorher=0; direktBereit=true;
  job=0; box=0;
  setzePhase(BEREIT,"Direktfahrt gewaehlt. Hebel auf LINIE stellen.");
  jsonStatus(200);
}
void stopAPI() {
  if (!zugang()) return;
  if (gpsAktiv()) gpsEnde(G_STOPP,"STOPP_VON_APP");
  sperre("Software-STOPP. UNO-Stopp angefordert.");
  jsonStatus(200);
}

void ladeausgangDeaktivieren() {
  gpio_config_t cfg={};
  cfg.pin_bit_mask=1ULL<<LADEAUSGANG;
  cfg.mode=GPIO_MODE_INPUT;
  cfg.pull_up_en=GPIO_PULLUP_ENABLE;
  if (gpio_config(&cfg)==ESP_OK && gpio_set_level(LADEAUSGANG,HIGH)==ESP_OK) {
    gpio_set_direction(LADEAUSGANG,GPIO_MODE_OUTPUT);
  }
}
void setup() {
  ladeausgangDeaktivieren();
  Serial.begin(115200);
  folge=esp_random() & 0x7ffffffful;
  Serial2.begin(9600,SERIAL_8N1,UNO_RX,UNO_TX);
  ruheStoppAnfordern();
  pinMode(ENDE,ENDESCHALTER_NACH_3V3 ? INPUT_PULLDOWN : INPUT_PULLUP);
  pinMode(LINIE,INPUT_PULLUP); pinMode(GPS_MODE,INPUT_PULLUP);
  digitalWrite(SERVO,LOW); pinMode(SERVO,OUTPUT);
  pwmBereit=ledcAttach(SERVO,50,14); pulsSetzen(0);
  Serial1.begin(9600,SERIAL_8N1,GPS_RX,GPS_TX);
  const bool solarBus=Wire.begin(KOMPASS_SDA,KOMPASS_SCL,100000);
  const bool esp32Bus=Wire1.begin(INA_ESP32_SDA,INA_ESP32_SCL,100000);
  if (solarBus) Wire.setTimeOut(12);
  if (esp32Bus) Wire1.setTimeOut(12);
  solarEnergie.begin(solarBus,millis());
  esp32Energie.begin(esp32Bus,millis());
  gpsKompassInit(solarBus);
  WiFi.mode(WIFI_AP);
  apBereit=WiFi.softAP(WLAN_NAME,WLAN_PASS);
  if (!apBereit) { Serial.println("WLAN konnte nicht gestartet werden."); return; }
  web.collectHeaders(headerNamen,1);
  web.on("/",HTTP_GET,[](){web.send(200,"text/plain","SolarSort ESP32 Automatik API v3. Status und Schnittstelle: siehe Anleitung. Linie AUTO7.");});
  web.on("/api/status",HTTP_GET,[](){if(zugang()) jsonStatus(200);});
  web.on("/api/energie",HTTP_GET,energieAPI);
  web.on("/api/auto",HTTP_POST,autoAPI);
  web.on("/api/auftrag",HTTP_POST,auftragAPI);
  web.on("/api/lease",HTTP_POST,leaseAPI);
  web.on("/api/direkt",HTTP_POST,direktAPI);
  web.on("/api/stop",HTTP_POST,stopAPI);
  gpsWebInit();
  web.begin();
  Serial.print("SolarSort Wagen: http://"); Serial.println(WiFi.softAPIP());
}
void loop() {
  // Vor HTTP und vor der Auswertung neuer Antworten lokale Sperren pruefen.
  while (Serial.available()) {
    char c=Serial.read();
    if (c=='x') {
      if (gpsAktiv()) gpsEnde(G_STOPP,"SERIELLER_STOPP");
      sperre("Serieller STOPP.");
    }
    if (c=='e') energieAusgabeUmschalten();
    if (c=='c' && gpsModus() && !gpsAktiv() && antriebAusBestaetigt) gMagDump=!gMagDump;
  }
  if (boxProfil) fortschritt();
  else if (!gpsAktiv()) direktTick();
  else { direktBereit=false; schalterBekannt=false; }
  gpsSperrenTick((uint32_t)millis());
  if (ruheStopId && millis()-letzterStop>=STOPP_WIEDERHOL_MS) ruheStoppSenden();
  uartLesen();
  gpsLesen();
  gpsTick();
  gpsKalibrierAnzeige((uint32_t)millis());
  if (apBereit) web.handleClient();
  energieTick((uint32_t)millis());
}
