#pragma once
#include <stdint.h>
#include <math.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

namespace gpsroute {
constexpr double RAD=0.017453292519943295, ERDE=6371000.0;
constexpr uint8_t MAX_PUNKTE=20;
constexpr uint32_t FIX_MAX_MS=2800, KURS_MAX_MS=500;
constexpr double MAX_ETAPPE_M=45.0, MAX_GESAMT_M=160.0, MAX_START_M=35.0;
// Keine gute Ortung aus einem HDOP ableiten: nur grober Eingangstest.
struct Punkt { int32_t lat,lon; };
struct Wegpunkt { Punkt pos; uint8_t radius, halt, pwm; };
struct Route { Wegpunkt wp[MAX_PUNKTE]; uint8_t count; uint32_t id; };

inline double norm360(double a) { a=fmod(a,360.0); return a<0?a+360.0:a; }
inline double winkelfehler(double soll,double ist) { return norm360(soll-ist+180)-180; }
inline double latRad(Punkt p) { return (double)p.lat*1e-7*RAD; }
inline double dlonRad(Punkt a,Punkt b) { return ((double)b.lon-a.lon)*1e-7*RAD; }
inline double dist(Punkt a,Punkt b) {
  const double la=latRad(a), lb=latRad(b), d=(lb-la)*0.5, l=dlonRad(a,b)*0.5;
  double h=sin(d)*sin(d)+cos(la)*cos(lb)*sin(l)*sin(l);
  return 2*ERDE*asin(sqrt(fmin(1.0,fmax(0.0,h))));
}
inline double peilung(Punkt a,Punkt b) {
  const double la=latRad(a),lb=latRad(b),l=dlonRad(a,b);
  return norm360(atan2(sin(l)*cos(lb),cos(la)*sin(lb)-sin(la)*cos(lb)*cos(l))/RAD);
}
inline bool ganz(const char*& p,int32_t& v) {
  bool minus=*p=='-'; if (minus) ++p;
  if (*p<'0'||*p>'9') return false;
  uint32_t n=0; int z=0;
  while (*p>='0'&&*p<='9') {
    if (++z>10 || n>214748364u || (n==214748364u && *p>'7')) return false;
    n=n*10+(*p++-'0');
  }
  v=minus ? -(int32_t)n : (int32_t)n;
  return true;
}
inline const char* routeLesen(const char* p,uint32_t id,Route& ziel) {
  if (!id || !*p) return "ROUTE_FEHLT";
  Route tmp={}; tmp.id=id; double gesamt=0;
  for (;;) {
    if (tmp.count==MAX_PUNKTE) return "ZU_VIELE_PUNKTE";
    int32_t f[5];
    for (int i=0;i<5;i++) {
      if (!ganz(p,f[i])) return "FORMAT";
      if (i<4 && *p++!=',') return "FORMAT";
    }
    if (f[0]<-850000000L || f[0]>850000000L || f[1]<-1800000000L || f[1]>1800000000L ||
        f[2]<6 || f[2]>15 || f[3]<0 || f[3]>15 || f[4]<65 || f[4]>100) return "WERT_AUSSERHALB";
    Wegpunkt w={{f[0],f[1]},(uint8_t)f[2],(uint8_t)f[3],(uint8_t)f[4]};
    if (tmp.count) {
      auto a=tmp.wp[tmp.count-1];
      double d=dist(a.pos,w.pos); gesamt+=d;
      if (d<((double)a.radius+w.radius+2) || d>MAX_ETAPPE_M || gesamt>MAX_GESAMT_M) return "ETAPPE_AUSSERHALB";
    }
    tmp.wp[tmp.count++]=w;
    if (!*p) { ziel=tmp; return nullptr; }
    if (*p++!=';') return "FORMAT";
  }
}
inline bool ziffern(const char* s) {
  if (!*s) return false;
  for (;*s;s++) if (*s<'0'||*s>'9') return false;
  return true;
}
inline bool dezimal(const char* s,double& v) {
  unsigned n=0, punkte=0;
  for (const char* p=s;*p;p++) {
    if (*p=='.') { if (++punkte>1) return false; }
    else if (*p>='0'&&*p<='9') { if (++n>14) return false; }
    else return false;
  }
  if (!n) return false;
  v=strtod(s,nullptr); return isfinite(v);
}
inline bool koordinaten(const char* s,const char* dir,bool lat,int32_t& ergebnis) {
  int vor=0; while (s[vor]>='0'&&s[vor]<='9') ++vor;
  if (vor!=(lat?4:5) || s[vor]!='.' || !s[vor+1] ||
      !*dir || dir[1] || !strchr(lat?"NS":"EW",*dir)) return false;
  double n;
  if (!dezimal(s,n)) return false;
  double grad=floor(n/100), minuten=n-grad*100, maxgrad=lat?90:180;
  if (grad>maxgrad || minuten>=60 || (grad==maxgrad && minuten>0)) return false;
  ergebnis=(int32_t)round((grad+minuten/60)*1e7*((*dir=='S'||*dir=='W')?-1:1));
  return true;
}
inline int hex(char c) {
  if (c>='0'&&c<='9') return c-'0';
  if (c>='A'&&c<='F') return c-'A'+10;
  if (c>='a'&&c<='f') return c-'a'+10;
  return -1;
}
struct Fix {
  Punkt pos={0,0};
  uint32_t ms=0, seq=0, utcSek=0;
  uint8_t qual=0, sats=0;
  double hdop=0;
  bool seen=false, hatPos=false;
  bool frisch(uint32_t jetzt) const { return seen && jetzt-ms<FIX_MAX_MS; }
  bool brauchbar(uint32_t jetzt) const {
    return frisch(jetzt) && hatPos && (qual==1 || qual==2 || qual==4 || qual==5) &&
           sats>=5 && hdop>0 && hdop<=3.0;
  }
};
inline bool gga(const char* s,uint32_t jetzt,Fix& f) {
  if (strlen(s)<13 || *s!='$' || !isalpha((unsigned char)s[1]) || !isalpha((unsigned char)s[2]) ||
      strncmp(s+3,"GGA,",4)!=0) return false;
  const char* stern=strchr(s,'*');
  if (!stern || strlen(stern)!=3 || hex(stern[1])<0 || hex(stern[2])<0 || stern-s>=96) return false;
  int cs=0; for (const char* p=s+1;p<stern;p++) cs^=(uint8_t)*p;
  if (cs!=16*hex(stern[1])+hex(stern[2])) return false;
  char b[96]; size_t len=stern-(s+7); memcpy(b,s+7,len); b[len]=0;
  char* feld[8]; feld[0]=b;
  for (int i=1;i<8;i++) {
    char* c=strchr(feld[i-1],','); if (!c) return false;
    *c=0; feld[i]=c+1;
  }
  if (char* c=strchr(feld[7],',')) *c=0;
  if (!*feld[5] || feld[5][1] || !ziffern(feld[5])) return false;
  Fix neu=f; neu.qual=(uint8_t)(*feld[5]-'0'); neu.seen=true;
  double utc=0; size_t vor=strcspn(feld[0],".");
  bool zeitOk=vor==6 && dezimal(feld[0],utc);
  uint32_t hms=(uint32_t)utc;
  uint32_t h=hms/10000,m=hms/100%100,sek=hms%100;
  zeitOk=zeitOk && h<24 && m<60 && sek<60;
  neu.utcSek=h*3600+m*60+sek;
  neu.hatPos=neu.qual && zeitOk && koordinaten(feld[1],feld[2],true,neu.pos.lat)
        && koordinaten(feld[3],feld[4],false,neu.pos.lon);
  neu.sats=ziffern(feld[6]) && strlen(feld[6])<=2 ? (uint8_t)atoi(feld[6]) : 0;
  if (!dezimal(feld[7],neu.hdop)) neu.hdop=0;
  if (neu.hatPos && f.hatPos) {
    auto delta=(neu.utcSek+86400-f.utcSek)%86400;
    if (!delta) return false; // identischer Positionszeitstempel erneuert keinen age/Zaehler
    if (f.frisch(jetzt) && delta>12) neu.hatPos=false;
  }
  neu.ms=jetzt; neu.seq++; f=neu; return true;
}
}
