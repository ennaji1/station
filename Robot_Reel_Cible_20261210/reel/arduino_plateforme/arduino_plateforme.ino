// Mega 2560, MD10C. Encodeurs : un front montant de A (comptage x1).
#include <Arduino.h>
#include <util/atomic.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// Mesures precedentes de cette plateforme, comptage x1 sur front montant A.
// Rayon 11 cm ; 531/594 comptes par tour : a conserver seulement si memes roues/encodeurs.
const float RAYON_M = 0.11f;
const float COMPTES_TOUR_G = 531.0f, COMPTES_TOUR_D = 594.0f;
// Correction physique confirmee par utilisateur : LOW/LOW avance.
// Les essais precedents LOW/HIGH etaient une rotation, pas une translation.
const int SIGNE_ENCODEUR_G = 1, SIGNE_ENCODEUR_D = 1;
const bool AVANT_G_HIGH = false, AVANT_D_HIGH = false;
const float ENTRAXE_M = .400f;
// Reglage du 08/12 sur essais courts avant/arriere 0.05 et 0.10 m/s.
// Correspondance LOW/LOW avant corrigee puis testee : voir bilan_reglage.json.
float KP_G = 150, KI_G = 400, KP_D = 150, KI_D = 600;
float FF_G=322, FF_D=383, BIAIS_G=7.f, BIAIS_D=10.46f;
const float PWM_MAX = 110, ACCEL_ROUE = .30f;
const byte DIR_G=8, PWM_G=6, DIR_D=12, PWM_D=11;
const byte A_G=19, B_G=18, A_D=2, B_D=3;
volatile int32_t compteurG=0, compteurD=0;
int32_t precedentG=0, precedentD=0;
int32_t rapportPrecedentG=0, rapportPrecedentD=0;
float demandeG=0, demandeD=0, cibleG=0, cibleD=0;
float mesureG=0, mesureD=0, integraleG=0, integraleD=0;
int sortieG=0, sortieD=0;
uint32_t dernierOrdre=0, dernierCalcul=0, dernierRapport=0;
uint32_t bloqueG=0, bloqueD=0;
bool defaut=false;
bool afficherMesure=false;
bool armee=false;
char ligne[96]; byte longueur=0; bool debordement=false;

void encodeurG(){compteurG += digitalRead(B_G) ? -1 : 1;}
void encodeurD(){compteurD += digitalRead(B_D) ? -1 : 1;}
bool calibre(){return RAYON_M>0 && COMPTES_TOUR_G>0 && COMPTES_TOUR_D>0;}
void arreter(){
  demandeG=demandeD=cibleG=cibleD=integraleG=integraleD=0;
  sortieG=sortieD=0; bloqueG=bloqueD=0;
  analogWrite(PWM_G,0);analogWrite(PWM_D,0);
}
void identite(){
  Serial.print(F("GEOM:")); Serial.print(ENTRAXE_M,4); Serial.print(','); Serial.print(RAYON_M,4); Serial.print(','); Serial.print(COMPTES_TOUR_G,0); Serial.print(','); Serial.print(COMPTES_TOUR_D,0); Serial.print(','); Serial.println(ACCEL_ROUE,3);
  Serial.println(F("PLATEFORME_20261208;V=4;ENC_INTERVALLE;AVANT=LOW_LOW;DIR_G=8;DIR_D=12;PWM_G=6;PWM_D=11"));
  Serial.println(F("USB_OK;ARM requis apres chaque STOP ou expiration"));
  Serial.println(F("ESSAI_SIGNE_ENCODEUR_JOURNALISE_SANS_ARRET"));
  if(calibre()) Serial.println(F("MODELE_PWM_V1;PI_ENCODEURS;57600"));
  else Serial.println(F("PI_CALIBRATION_REQUISE;Z puis un tour manuel par roue"));
}
bool nombre(char *s,float &v){char *fin;v=strtod(s,&fin);return fin!=s && !*fin && isfinite(v);}
void commande(){
  ligne[longueur]=0;
  if(debordement){arreter();}
  else if(!strcmp(ligne,"C")){afficherMesure=true;}
  else if(!strcmp(ligne,"STOP")){arreter();defaut=false;armee=false;}
  else if(!strcmp(ligne,"ARM")){arreter();if(!defaut){armee=true;dernierOrdre=millis();Serial.println(F("ARM_OK"));}}
  else if(!strncmp(ligne,"GAINS:",6)){
    arreter();armee=false;
    float v[5];bool ok=true;char *part=strtok(ligne+6,":");
    for(byte i=0;i<5;i++){
      if(!part || !nombre(part,v[i]) || v[i]<0 || v[i]>2000){ok=false;break;}
      part=strtok(NULL,":");
    }
    if(ok && !part){KP_G=v[0];KI_G=v[1];KP_D=v[2];KI_D=v[3];FF_G=FF_D=v[4];BIAIS_G=BIAIS_D=0;Serial.println(F("GAINS_OK"));}
    else Serial.println(F("GAINS_INVALIDES"));
  }
  else if(!strncmp(ligne,"FEED:",5)){
    arreter();armee=false;
    float v[4];bool ok=true;char *part=strtok(ligne+5,":");
    for(byte i=0;i<4;i++){
      if(!part || !nombre(part,v[i]) || v[i]<0 || v[i]>(i%2?30:2000)){ok=false;break;}
      part=strtok(NULL,":");
    }
    if(ok && !part){FF_G=v[0];BIAIS_G=v[1];FF_D=v[2];BIAIS_D=v[3];Serial.println(F("FEED_OK"));}
    else Serial.println(F("FEED_INVALIDE"));
  }
  else if(!strcmp(ligne,"Z")){
    arreter();
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE){compteurG=compteurD=0;}
    precedentG=precedentD=rapportPrecedentG=rapportPrecedentD=0;mesureG=mesureD=0;dernierRapport=0;
    Serial.println(F("ZERO_OK"));
  }
  else if(longueur && ligne[0]=='M'){
    char *separateur=strchr(ligne+1,':');float v=0,w=0;bool ok=false;
    if(separateur){*separateur=0;ok=nombre(ligne+1,v)&&nombre(separateur+1,w);}
    if(!ok || !armee || !calibre() || defaut || v<0 || v>.15f || fabsf(w)>.25f) arreter();
    else{
      demandeG=v-w*ENTRAXE_M/2;demandeD=v+w*ENTRAXE_M/2;
      // HIGH/HIGH ne fonctionne pas sur cette plateforme. Ne pas integrer a l'arret.
      if(demandeG<0 && demandeD<0){arreter();armee=false;longueur=0;debordement=false;Serial.println(F("DEFAUT_RECUL_DEUX_ROUES_NON_DISPONIBLE;STOP"));return;}
      dernierOrdre=millis();
      if(v==0 && w==0) arreter();
    }
  }
  else if(longueur) arreter();
  longueur=0;debordement=false;
}
float reguler(float cible,float mesure,float &integrale,float kp,float ki,float ff,float biais,float dt){
  if(fabsf(cible)<.001f){integrale=0;return 0;}
  float erreur=cible-mesure;
  float base=ff*cible+(cible>0?biais:-biais)+kp*erreur;
  float candidate=constrain(integrale+ki*erreur*dt,-PWM_MAX,PWM_MAX);
  float brut=base+candidate;
  // Anti-windup : integrer seulement vers la zone non saturee.
  if((brut<=PWM_MAX && brut>=-PWM_MAX)||(brut>PWM_MAX && erreur<0)||(brut<-PWM_MAX && erreur>0))integrale=candidate;
  float pwm=constrain(base+integrale,-PWM_MAX,PWM_MAX);
  // Freinage sans inversion electrique pendant le suivi d'une consigne.
  return cible>0 ? max(0.0f,pwm) : min(0.0f,pwm);
}
void appliquer(byte dir,byte pwm,int valeur,bool avantHigh){
  digitalWrite(dir,(valeur>=0 ? avantHigh : !avantHigh)?HIGH:LOW);
  analogWrite(pwm,abs(valeur));
}
void calculer(uint32_t maintenant){
  uint32_t ecoule=maintenant-dernierCalcul;if(ecoule<20)return;
  dernierCalcul=maintenant;float dt=ecoule*.001f;
  int32_t g,d;ATOMIC_BLOCK(ATOMIC_RESTORESTATE){g=compteurG;d=compteurD;}
  int32_t dg=g-precedentG,dd=d-precedentD;precedentG=g;precedentD=d;
  if(!calibre() || ecoule>100){arreter();armee=false;return;}
  float vg=SIGNE_ENCODEUR_G*dg*(2*PI*RAYON_M)/(COMPTES_TOUR_G*dt);
  float vd=SIGNE_ENCODEUR_D*dd*(2*PI*RAYON_M)/(COMPTES_TOUR_D*dt);
  float alpha=dt/(.06f+dt);mesureG+=alpha*(vg-mesureG);mesureD+=alpha*(vd-mesureD);
  // Mesure active meme a l'arret/desarme, pour l'apercu du modele.
  if(defaut || !armee || maintenant-dernierOrdre>400){arreter();armee=false;return;}
  // Une mesure de signe oppose indique un signe encodeur/polarite a verifier.
  if((sortieG>20 && vg<-.02f)||(sortieG<-20 && vg>.02f)||
     (sortieD>20 && vd<-.02f)||(sortieD<-20 && vd>.02f)){
    // Essai demande : journaliser le signe oppose sans arreter.
    static uint32_t dernierSigne=0;
    if(maintenant-dernierSigne>=200){
      dernierSigne=maintenant;
      Serial.print(F("INFO_SIGNE_ENCODEUR;VG="));Serial.print(vg,4);
      Serial.print(F(";VD="));Serial.println(vd,4);
    }
  }
  // Passage par zero avant changement de sens ; rampe commune aux deux roues.
  float gBut=demandeG,dBut=demandeD;
  if(cibleG*gBut<0 || cibleD*dBut<0){gBut=dBut=0;}
  float dgBut=gBut-cibleG,ddBut=dBut-cibleD;
  float amplitude=max(fabsf(dgBut),fabsf(ddBut));
  float facteur=amplitude>0 ? min(1.0f,ACCEL_ROUE*dt/amplitude) : 1;
  cibleG+=facteur*dgBut;cibleD+=facteur*ddBut;
  if(fabsf(cibleG)<.0001f)cibleG=0;if(fabsf(cibleD)<.0001f)cibleD=0;
  sortieG=lroundf(reguler(cibleG,mesureG,integraleG,KP_G,KI_G,FF_G,BIAIS_G,dt));
  sortieD=lroundf(reguler(cibleD,mesureD,integraleD,KP_D,KI_D,FF_D,BIAIS_D,dt));
  if(dg || abs(sortieG)<20 || fabsf(cibleG)<.015f)bloqueG=maintenant;
  if(dd || abs(sortieD)<20 || fabsf(cibleD)<.015f)bloqueD=maintenant;
  if(maintenant-bloqueG>800 || maintenant-bloqueD>800){
    defaut=true;arreter();Serial.println(F("DEFAUT_ENCODEUR_OU_ROUE_BLOQUEE;STOP pour reinitialiser"));return;
  }
  appliquer(DIR_G,PWM_G,sortieG,AVANT_G_HIGH);appliquer(DIR_D,PWM_D,sortieD,AVANT_D_HIGH);
}
void setup(){
  pinMode(DIR_G,OUTPUT);pinMode(DIR_D,OUTPUT);pinMode(PWM_G,OUTPUT);pinMode(PWM_D,OUTPUT);arreter();
  pinMode(A_G,INPUT_PULLUP);pinMode(B_G,INPUT_PULLUP);pinMode(A_D,INPUT_PULLUP);pinMode(B_D,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(A_G),encodeurG,RISING);
  attachInterrupt(digitalPinToInterrupt(A_D),encodeurD,RISING);
  Serial.begin(57600);identite();dernierCalcul=millis();
}
void loop(){
  for(byte n=0;n<64 && Serial.available();++n){
    char c=Serial.read();
    if(c=='?'){longueur=0;debordement=false;identite();}
    else if(c=='\n')commande();
    else if(c!='\r'){
      if(longueur<sizeof(ligne)-1)ligne[longueur++]=c;else{debordement=true;arreter();}
    }
  }
  calculer(millis());
  if(afficherMesure && Serial.availableForWrite()>=60){
    afficherMesure=false;
    uint32_t now=millis(),dtRapport=dernierRapport?now-dernierRapport:0;
    dernierRapport=now;int32_t g,d;ATOMIC_BLOCK(ATOMIC_RESTORESTATE){g=compteurG;d=compteurD;}
    Serial.print(F("ENC:"));Serial.print(SIGNE_ENCODEUR_G*(g-rapportPrecedentG));Serial.print(',');
    Serial.print(SIGNE_ENCODEUR_D*(d-rapportPrecedentD));Serial.print(',');Serial.println(dtRapport);
    rapportPrecedentG=g;rapportPrecedentD=d;
    Serial.print(F("L:"));Serial.print(g);Serial.print(F(",R:"));Serial.println(d);
    if(calibre()){
      Serial.print(F("PI:"));Serial.print(cibleG,3);Serial.print(',');Serial.print(mesureG,3);
      Serial.print(',');Serial.print(cibleD,3);Serial.print(',');Serial.print(mesureD,3);
      Serial.print(',');Serial.print(sortieG);Serial.print(',');Serial.println(sortieD);
    }
  }
}
