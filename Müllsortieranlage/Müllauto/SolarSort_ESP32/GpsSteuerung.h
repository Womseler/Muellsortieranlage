#pragma once
#include "GpsRoute.h"
#if SOLARSORT_GPS_KOMPASS
#include <Preferences.h>
#include <Wire.h>
#endif

using namespace gpsroute;
enum GZ { G_IDLE,G_ACK,G_PROBE,G_VORSCHAU,G_FAHRT,G_FERTIG,G_STOPP };
GZ gz=G_IDLE;
Route gRoute={};
const char* gGrund="KEIN_START";
uint32_t gId=0,gBeginn=0,gSeit=0,gLease=0,gTx=0,gAck=0,gSeq=0,gInnenSeit=0;
uint8_t gIndex=0,gInnen=0;
bool gProbe=false,gMotor=false,gHatInnen=false;
int gTestL=0,gTestR=0;
Punkt gStart={},gVorher={};
constexpr uint32_t G_LEASE_MAX=1500,G_ACK_MAX=450,G_RUN_MAX=120000,G_PROBE_MS=300;
bool gMagChip=false,gMagMessung=false,gMagDump=false,gMagKursPlausibel=false,gMagSpeicher=false;
uint32_t gMagDumpMs=0;
int16_t gMagX=0,gMagY=0,gMagZ=0;
double gKurs=0;
uint32_t gMagMs=0,gMagPolling=0,gMagSeq=0;

struct KompassKalibrierung {
  double x0, y0, xSkala, ySkala, nord;
  int32_t drehsinn;
  uint32_t id;
};
KompassKalibrierung gMagKal={KOMPASS_X0,KOMPASS_Y0,KOMPASS_XSKALA,KOMPASS_YSKALA,
                             KOMPASS_NORDKORREKTUR,KOMPASS_DREHSINN,0};

#if SOLARSORT_GPS_KOMPASS
Preferences kompassNvs;
constexpr const char* KOMPASS_NVS_KEY="cal-v1";
constexpr uint8_t QMC_ADR=0x2c;
bool kalibrierungGueltig(const KompassKalibrierung& k) {
  return k.id && fabs(k.x0)<=32768 && fabs(k.y0)<=32768 && fabs(k.nord)<=180 &&
         k.xSkala>=0.5 && k.xSkala<=2.5 && k.ySkala>=0.5 && k.ySkala<=2.5 &&
         (k.drehsinn==1 || k.drehsinn==-1);
}
bool magLesen(uint8_t reg,uint8_t* b,uint8_t n) {
  Wire.beginTransmission(QMC_ADR);
  if (Wire.write(reg)!=1 || Wire.endTransmission(false)!=0) return false;
  if (Wire.requestFrom(QMC_ADR,(size_t)n)!=(size_t)n) return false;
  for (uint8_t i=0;i<n;i++) { int c=Wire.read(); if(c<0)return false; b[i]=(uint8_t)c; }
  return true;
}
bool magSchreiben(uint8_t reg,uint8_t wert) {
  Wire.beginTransmission(QMC_ADR);
  bool ok=Wire.write(reg)==1 && Wire.write(wert)==1;
  return Wire.endTransmission()==0 && ok;
}
int16_t magAchse(const uint8_t* b) { return (int16_t)((uint16_t)b[0]|((uint16_t)b[1]<<8)); }
#endif
void gpsKursBerechnen() {
  const double x=(gMagX-gMagKal.x0)*gMagKal.xSkala;
  const double y=(gMagY-gMagKal.y0)*gMagKal.ySkala;
  gMagKursPlausibel=isfinite(x)&&isfinite(y) && hypot(x,y)>30;
  gKurs=norm360(gMagKal.drehsinn*atan2(y,x)/RAD+gMagKal.nord);
}
bool gpsMagFrisch(uint32_t jetzt) {
  return gMagChip && gMagMessung && jetzt-gMagMs<KURS_MAX_MS;
}
bool gpsKalibriert() { return gMagKal.id || SOLARSORT_GPS_KALIBRIERT; }
void gpsKompassInit(bool busBereit) {
#if SOLARSORT_GPS_KOMPASS
  gMagSpeicher=kompassNvs.begin("ss-kompass",false);
  KompassKalibrierung gespeichert{};
  if (gMagSpeicher && kompassNvs.getBytesLength(KOMPASS_NVS_KEY)==sizeof(gespeichert) &&
      kompassNvs.getBytes(KOMPASS_NVS_KEY,&gespeichert,sizeof(gespeichert))==sizeof(gespeichert) &&
      kalibrierungGueltig(gespeichert)) gMagKal=gespeichert;
  if (!busBereit) return;
  uint8_t chip=0;
  gMagChip=magLesen(0x00,&chip,1) && chip==0x80 &&
    magSchreiben(0x29,0x06) && magSchreiben(0x0B,0x08) && magSchreiben(0x0A,0xC3);
#else
  (void)busBereit;
#endif
}
void gpsKompassTick(uint32_t jetzt) {
#if SOLARSORT_GPS_KOMPASS
  if (!gMagChip || jetzt-gMagPolling<65) return;
  gMagPolling=jetzt;
  uint8_t status=0,b[6];
  if (!magLesen(0x09,&status,1) || (status&2)) { gMagMessung=false; return; }
  if (!(status&1)) return;
  if (!magLesen(0x01,b,6)) { gMagMessung=false; return; }
  gMagX=magAchse(b); gMagY=magAchse(b+2); gMagZ=magAchse(b+4);
  gMagMs=jetzt; gMagMessung=true; ++gMagSeq;
  gpsKursBerechnen();
#else
  (void)jetzt;
#endif
}
bool gpsKursOK(uint32_t jetzt) {
  return gpsKalibriert() && gpsMagFrisch(jetzt) && gMagKursPlausibel &&
    isfinite(gKurs) && gMagKal.xSkala>0 && gMagKal.ySkala>0 &&
    (gMagKal.drehsinn==1 || gMagKal.drehsinn==-1);
}
bool gpsModus() { return digitalRead(LINIE)==HIGH && digitalRead(GPS_MODE)==LOW; }
bool gpsAktiv() {
  return gz==G_ACK||gz==G_PROBE||gz==G_FAHRT||gz==G_VORSCHAU;
}
bool gpsAntriebAktiv() { return gz==G_PROBE || gz==G_FAHRT; }
const char* gpsPhase() {
  switch (gz) {
    case G_ACK:return "UNO_FREIGABE";
    case G_PROBE:return "MOTORPROBE";
    case G_VORSCHAU:return "VORSCHAU";
    case G_FAHRT:return gHatInnen?"ZIELBEREICH":"FAHRT";
    case G_FERTIG:return "FERTIG";
    case G_STOPP:return "STOPP";
    default:return "BEREIT";
  }
}
void gpsEnde(GZ zustand,const char* grund) {
  if (gpsAktiv() && gMotor) ruheStoppAnfordern();
  gMotor=false; gProbe=false; gHatInnen=false;
  gz=zustand; gGrund=grund;
}
void gpsUart(const char* s) {
  if (!gpsAktiv() || !gMotor || !gpsModus()) return;
  unsigned long id=0; char rest;
  if (gz==G_ACK && sscanf(s,"GREADY %lu %c",&id,&rest)==1 && id==gId) {
    if ((uint32_t)millis()-gSeit>=ANTWORT_MAX) return;
    gAck=gTx=gSeit=millis();
    gz=gProbe?G_PROBE:G_FAHRT;
  } else if ((gz==G_FAHRT||gz==G_PROBE) && sscanf(s,"GACK %lu %c",&id,&rest)==1 && id==gId) {
    if ((uint32_t)millis()-gAck<G_ACK_MAX) gAck=millis();
  }
}
void gpsSende(int l,int r,uint32_t jetzt) {
  if (jetzt-gTx>=UART_PULS) {
    Serial2.printf("GDR %lu %d %d\n",(unsigned long)gId,l,r);
    gTx=jetzt;
  }
}
void gpsSperrenTick(uint32_t jetzt) {
  if (!gpsAktiv()) return;
  if (!gpsModus() || !unten() || autoFreigabe) { gpsEnde(G_STOPP,"MODUS_ODER_MULDE"); return; }
  if (!gProbe && jetzt-gLease>=G_LEASE_MAX) { gpsEnde(G_STOPP,"APP_TIMEOUT"); return; }
  if (jetzt-gBeginn>=G_RUN_MAX) { gpsEnde(G_STOPP,"ZEITLIMIT"); return; }
  if (gMotor && !gProbe && !gpsKursOK(jetzt)) { gpsEnde(G_STOPP,"KOMPASS_UNGUELTIG"); return; }
  if (!gProbe && !gFix.brauchbar(jetzt)) { gpsEnde(G_STOPP,"GPS_FIX_UNGUELTIG"); return; }
  if ((gz==G_FAHRT||gz==G_PROBE) && jetzt-gAck>=G_ACK_MAX) { gpsEnde(G_STOPP,"UNO_TIMEOUT"); return; }
  if (gz==G_PROBE && jetzt-gSeit>=G_PROBE_MS+UART_PULS) gpsEnde(G_FERTIG,"PROBE_ABGELAUFEN");
}
void gpsWegpunktTick(uint32_t jetzt) {
  if (gIndex>=gRoute.count) { gpsEnde(G_FERTIG,"ROUTE_BEENDET"); return; }
  const auto& w=gRoute.wp[gIndex];
  const double d=dist(gFix.pos,w.pos);
  if (d>MAX_ETAPPE_M+8 || dist(gStart,gFix.pos)>85) { gpsEnde(G_STOPP,"BEREICH_VERLASSEN"); return; }
  if (gFix.seq!=gSeq) {
    gSeq=gFix.seq;
    if (dist(gVorher,gFix.pos)>14) { gpsEnde(G_STOPP,"GPS_POSITIONSSPRUNG"); return; }
    gVorher=gFix.pos;
    if (d<=w.radius) {
      if (!gHatInnen) { gHatInnen=true; gInnenSeit=jetzt; gInnen=0; }
      if (gInnen<2) ++gInnen;
      if (gInnen>=2 && jetzt-gInnenSeit>=1000u*w.halt) {
        if (++gIndex==gRoute.count) { gpsEnde(G_FERTIG,"ROUTE_BEENDET"); return; }
        gHatInnen=false; gInnen=0;
        if (gMotor) gpsSende(0,0,jetzt);
        return;
      }
    } else { gHatInnen=false; gInnen=0; }
  }
  if (!gMotor) return;
  if (d<=w.radius || gHatInnen) { gpsSende(0,0,jetzt); return; }
  double a=winkelfehler(peilung(gFix.pos,w.pos),gKurs);
  int l=w.pwm,r=w.pwm;
  if (fabs(a)>30) { l=a>0?65:-65; r=-l; }
  else {
    int b=(int)(fabs(a)*0.85);
    if (a>0) r=max(0,r-b);
    else l=max(0,l-b);
  }
  gpsSende(l,r,jetzt);
}
void gpsKalibrierAnzeige(uint32_t jetzt) {
  if (gMagDump && gpsModus() && !gpsAktiv() && antriebAusBestaetigt && jetzt-gMagDumpMs>=400) {
    gMagDumpMs=jetzt;
    if (gpsMagFrisch(jetzt))
      Serial.printf("MAG X=%d Y=%d Z=%d Kurs=%.1f (gueltig: %s)\n",
        (int)gMagX,(int)gMagY,(int)gMagZ,gKurs,gpsKursOK(jetzt)?"ja":"nein");
    else Serial.println("MAG: keine frischen Daten. Kompassprofil, I2C und Chip-ID pruefen.");
  }
}
void gpsTick() {
  uint32_t jetzt=millis();
  gpsKompassTick(jetzt);
  gpsSperrenTick(jetzt);
  if (gz==G_ACK) {
    if (jetzt-gSeit>=ANTWORT_MAX) gpsEnde(G_STOPP,"UNO_GPS1_FEHLT");
    else if (jetzt-gTx>=STOPP_WIEDERHOL_MS) {
      Serial2.printf("GHELLO %lu\n",(unsigned long)gId);
      gTx=jetzt;
    }
  } else if (gz==G_PROBE) {
    gpsSende(gTestL,gTestR,jetzt);
  } else if (gz==G_VORSCHAU || gz==G_FAHRT) gpsWegpunktTick(jetzt);
}
void gpsJson(int code,const char* grund="") {
  char b[940], pos[70], mag[40], kurs[28], ziel[145];
  uint32_t jetzt=millis();
  bool posOK=gFix.frisch(jetzt) && gFix.hatPos;
  if (posOK) snprintf(pos,sizeof(pos),"{\"lat_e7\":%ld,\"lon_e7\":%ld}",(long)gFix.pos.lat,(long)gFix.pos.lon);
  else strcpy(pos,"null");
  if (gpsMagFrisch(jetzt))
    snprintf(mag,sizeof(mag),"[%d,%d,%d]",(int)gMagX,(int)gMagY,(int)gMagZ);
  else strcpy(mag,"null");
  if (gpsKursOK(jetzt)) snprintf(kurs,sizeof(kurs),"%.1f",gKurs); else strcpy(kurs,"null");
  if (gIndex<gRoute.count) {
    auto w=gRoute.wp[gIndex];
    if (posOK) snprintf(ziel,sizeof(ziel),"{\"lat_e7\":%ld,\"lon_e7\":%ld,\"radius_m\":%u,\"pwm\":%u,\"distance_m\":%.1f,\"bearing_deg\":%.1f}",
      (long)w.pos.lat,(long)w.pos.lon,(unsigned)w.radius,(unsigned)w.pwm,dist(gFix.pos,w.pos),peilung(gFix.pos,w.pos));
    else snprintf(ziel,sizeof(ziel),"{\"lat_e7\":%ld,\"lon_e7\":%ld,\"radius_m\":%u,\"pwm\":%u,\"distance_m\":null,\"bearing_deg\":null}",
      (long)w.pos.lat,(long)w.pos.lon,(unsigned)w.radius,(unsigned)w.pwm);
  } else strcpy(ziel,"null");
  snprintf(b,sizeof(b),"{\"api\":1,\"mode\":\"%s\",\"state\":\"%s\",\"reason\":\"%s\",\"error\":\"%s\","
    "\"route_id\":%lu,\"session_id\":%lu,\"index\":%u,\"count\":%u,\"target\":%s,"
    "\"motor_profile\":%s,\"motor_active\":%s,\"fix_ok\":%s,\"fix_quality\":%u,\"satellites\":%u,\"hdop\":%.2f,"
    "\"position\":%s,\"compass_enabled\":%s,\"compass_detected\":%s,"
    "\"compass_calibrated\":%s,\"compass_nvs\":%s,\"compass_cal_id\":%lu,"
    "\"compass_seq\":%lu,\"mag_xyz\":%s,\"heading_deg\":%s}",
    modus(),gpsPhase(),gGrund,grund,(unsigned long)gRoute.id,(unsigned long)gId,(unsigned)gIndex,(unsigned)gRoute.count,ziel,
    SOLARSORT_GPS_MOTOR?"true":"false",gpsAntriebAktiv()?"true":"false",gFix.brauchbar(jetzt)?"true":"false",
    (unsigned)gFix.qual,(unsigned)gFix.sats,gFix.hdop,pos,SOLARSORT_GPS_KOMPASS?"true":"false",
    gMagChip?"true":"false",gpsKalibriert()?"true":"false",gMagSpeicher?"true":"false",
    (unsigned long)gMagKal.id,(unsigned long)gMagSeq,mag,kurs);
  web.sendHeader("Cache-Control","no-store"); web.send(code,"application/json",b);
}
void gpsRouteAPI() {
  if (!zugang()) return;
  if (gpsAktiv() || autoFreigabe || direktAktiv() || !antriebAusBestaetigt) { gpsJson(409,"BETRIEB_AKTIV"); return; }
  String wp=web.arg("wp");
  const char* fehler=wp.length()>1024?"ROUTE_ZU_LANG":routeLesen(wp.c_str(),numerisch("route_id"),gRoute);
  if (fehler) { gpsJson(400,fehler); return; }
  gz=G_IDLE; gGrund="ROUTE_GELADEN"; gIndex=0; gId=0; gpsJson(200);
}
bool gpsStartFrei() {
  return gpsModus() && unten() && !autoFreigabe && !gpsAktiv() && !direktAktiv() && antriebAusBestaetigt;
}
void gpsNeuerLauf(bool motor,bool probe) {
  gMotor=motor; gProbe=probe; gId=neueId(); gBeginn=gSeit=gLease=millis();
  gSeq=gFix.seq; gStart=gVorher=gFix.pos;
  gIndex=0; gHatInnen=false; gInnen=0;
  gz=motor?G_ACK:G_VORSCHAU;
  gGrund=probe?"PROBE":motor?"ROUTE_MOTOR":"ROUTE_VORSCHAU";
  if (motor) {
    antriebAusBestaetigt=false;
    Serial2.printf("GHELLO %lu\n",(unsigned long)gId);
    gTx=gSeit;
  }
}
void gpsStartAPI() {
  if (!zugang()) return;
  const String kind=web.arg("kind");
  const bool motor=kind=="drive";
  if (!motor && !(kind=="preview")) { gpsJson(400,"KIND_UNGUELTIG"); return; }
  if (!gpsStartFrei() || !gRoute.count || numerisch("route_id")!=gRoute.id) { gpsJson(409,"START_GESPERRT"); return; }
  auto jetzt=(uint32_t)millis();
  if (!gFix.brauchbar(jetzt) || dist(gFix.pos,gRoute.wp[0].pos)>MAX_START_M) { gpsJson(409,"FIX_ODER_STARTBEREICH"); return; }
  if (motor && (!SOLARSORT_GPS_MOTOR || !gpsKursOK(jetzt))) { gpsJson(409,"MOTOR_ODER_KALIBRIERUNG_GESPERRT"); return; }
  gpsNeuerLauf(motor,false); gpsJson(202);
}
bool gpsProbeWert(const char* name,int& val) {
  String a=web.arg(name);
  if (a.length()>4) return false;
  const char* p=a.c_str(); int32_t z=0;
  if (!ganz(p,z) || *p || z>78 || z<-78) return false;
  val=z; return true;
}
void gpsProbeAPI() {
  if (!zugang()) return;
  if (!SOLARSORT_GPS_MOTOR || !gpsStartFrei() || numerisch("aufgebockt")!=1) { gpsJson(409,"PROBE_GESPERRT"); return; }
  int l,r;
  if (!gpsProbeWert("left",l) || !gpsProbeWert("right",r) || (!l && !r)) { gpsJson(400,"PWM_UNGUELTIG"); return; }
  gTestL=l; gTestR=r;
  gpsNeuerLauf(true,true); gpsJson(202);
}
void gpsLeaseAPI() {
  if (!zugang()) return;
  const uint32_t jetzt=millis();
  gpsSperrenTick(jetzt);
  if (!gpsAktiv() || gProbe || numerisch("session_id")!=gId) { gpsJson(409,"SESSION_UNGUELTIG"); return; }
  gLease=jetzt; gpsJson(200);
}
void gpsStopAPI() {
  if (!zugang()) return;
  if (gpsAktiv()) gpsEnde(G_STOPP,"STOPP_VON_APP");
  gpsJson(200);
}
#if SOLARSORT_GPS_KOMPASS
bool kalibrierWert(const char* name,double& wert) {
  const String feld=web.arg(name);
  if (!feld.length() || feld.length()>20) return false;
  const char* start=feld.c_str();
  char* ende;
  wert=strtod(start,&ende);
  return ende!=start && !*ende && isfinite(wert);
}

void gpsKalibrierAPI() {
  if (!zugang()) return;
  if (gpsAktiv() || autoFreigabe || !stoppmodus() || !antriebAusBestaetigt) {
    gpsJson(409,"KALIBRIERUNG_NUR_IM_STOPP"); return;
  }
  if (!gpsMagFrisch(millis())) { gpsJson(409,"KOMPASS_OHNE_ROHDATEN"); return; }
  if (!gMagSpeicher) { gpsJson(503,"KOMPASS_SPEICHER_FEHLER"); return; }
  KompassKalibrierung neu{};
  neu.id=numerisch("id");
  double drehsinn;
  if (!kalibrierWert("x0",neu.x0) || !kalibrierWert("y0",neu.y0) ||
      !kalibrierWert("sx",neu.xSkala) || !kalibrierWert("sy",neu.ySkala) ||
      !kalibrierWert("north",neu.nord) || !kalibrierWert("dir",drehsinn) ||
      (drehsinn!=-1 && drehsinn!=1)) { gpsJson(400,"KALIBRIERWERTE_UNGUELTIG"); return; }
  neu.drehsinn=(int32_t)drehsinn;
  if (!kalibrierungGueltig(neu)) { gpsJson(400,"KALIBRIERWERTE_UNGUELTIG"); return; }
  if (kompassNvs.putBytes(KOMPASS_NVS_KEY,&neu,sizeof(neu))!=sizeof(neu)) {
    gpsJson(503,"KOMPASS_SPEICHER_FEHLER"); return;
  }
  gMagKal=neu;
  gpsKursBerechnen();
  gpsJson(200);
}
#endif

void gpsWebInit() {
  web.on("/api/gps/status",HTTP_GET,[](){if(zugang()) gpsJson(200);});
  web.on("/api/gps/route",HTTP_POST,gpsRouteAPI);
  web.on("/api/gps/start",HTTP_POST,gpsStartAPI);
  web.on("/api/gps/lease",HTTP_POST,gpsLeaseAPI);
  web.on("/api/gps/stop",HTTP_POST,gpsStopAPI);
  web.on("/api/gps/probe",HTTP_POST,gpsProbeAPI);
#if SOLARSORT_GPS_KOMPASS
  web.on("/api/gps/compass/calibrate",HTTP_POST,gpsKalibrierAPI);
#endif
}
