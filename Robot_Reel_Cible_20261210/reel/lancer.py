"""Reseau v/omega, coins camera et historique encodeurs ; aucun PnP en commande."""
import argparse,json,os,sys,threading,time,hashlib,queue
from pathlib import Path
from datetime import datetime,timezone
os.environ['QT_QPA_FONTDIR']='/usr/share/fonts/truetype/dejavu'
import cv2,numpy as np
# Le paquet cv2 peut reecrire cette variable pendant son import.
os.environ['QT_QPA_FONTDIR']='/usr/share/fonts/truetype/dejavu'
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from geometrie import CFG,TARGET
from politique import Policy
# Modules materiels locaux : aucun dossier historique requis.
from liaison import Liaison
from camera_fraiche import CameraFraiche
from observation import Observation
from enregistrement import Enregistrement
cv2.setNumThreads(1)

class Vision:
 def __init__(self,camera,recorder=None):
  self.recorder=recorder
  self.camera=camera;self.lock=threading.Lock();self.stop=threading.Event();self.latest=None;self.failure=None
  self.worker=threading.Thread(target=self.run,daemon=True);self.worker.start()
 def run(self):
  parameters=cv2.aruco.DetectorParameters();parameters.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
  detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100),parameters);index=0;last_marker=None;visible_before=None;lost_started=None
  try:
   while not self.stop.is_set():
    frame=self.camera.read(index)
    if frame is None:self.stop.wait(.005);continue
    index,stamp,image=frame;c,ids,rejected=detector.detectMarkers(image);raw=None
    if ids is not None and 23 in ids:
     raw=c[np.flatnonzero(ids.ravel()==23)[0]].reshape(4,2).copy();last_marker=(index,stamp,raw,[image.shape[1],image.shape[0]])
     cv2.aruco.drawDetectedMarkers(image,[raw.reshape(1,4,2)],np.array([[23]],np.int32))
    if self.recorder is not None:
     visible=raw is not None;size=[image.shape[1],image.shape[0]]
     margins=None if raw is None else dict(gauche=float(raw[:,0].min()),droite=float(size[0]-1-raw[:,0].max()),haut=float(raw[:,1].min()),bas=float(size[1]-1-raw[:,1].max()))
     self.recorder.event('detection',image_index=index,image_t=stamp,detecte=visible,coins_bruts=None if raw is None else raw.tolist(),taille=size,marges_bords_px=margins,ids=[] if ids is None else ids.ravel().tolist(),candidats_rejetes=len(rejected),delai_detection_s=time.monotonic()-stamp)
     if visible_before is True and not visible:
      lost_started=stamp;old=last_marker[2];oldsize=last_marker[3]
      oldmargins=dict(gauche=float(old[:,0].min()),droite=float(oldsize[0]-1-old[:,0].max()),haut=float(old[:,1].min()),bas=float(oldsize[1]-1-old[:,1].max()))
      self.recorder.event('perte_marqueur',image_index=index,image_t=stamp,derniere_image_detectee=last_marker[0],derniers_coins_bruts=old.tolist(),marges_avant_perte_px=oldmargins,bord_le_plus_proche=min(oldmargins,key=oldmargins.get))
     if visible and visible_before is not True:
      self.recorder.event('acquisition_marqueur' if visible_before is None else 'retrouve_marqueur',image_index=index,image_t=stamp,duree_absence_s=None if lost_started is None else stamp-lost_started)
      lost_started=None
     visible_before=visible
    with self.lock:self.latest=(index,stamp,image,last_marker)
  except Exception as exc:self.failure=str(exc)
 def read(self):
  with self.lock:return self.latest
 def close(self):self.stop.set();self.worker.join(timeout=2)

class Control:
 def __init__(self,link,vision,policy,folder,scale,execute,manual=False,compensateur=None):
  self.compensateur=compensateur
  self.link=link;self.vision=vision;self.policy=policy;self.scale=scale;self.execute=execute
  self.observation=Observation(CFG);self.stop=threading.Event();self.lock=threading.Lock();self.view={};self.failure=None;self.done=False
  self.annotations=queue.SimpleQueue()
  self.manual=manual;self.armed=threading.Event();self.start_requested=threading.Event();self.pause_requested=threading.Event();self.episode=0;self.arrived=False
  if not manual:self.armed.set()
  self.log=(folder/'mesures.jsonl').open('w');self.worker=threading.Thread(target=self.run,daemon=True);self.worker.start()
 def run(self):
  next_predict=0.;last_encoder=0.;feedback=np.zeros(2);prediction=np.zeros(2);applied=np.zeros(2);stable=0;last_image=-1;error=None;state='ATTENTE ARUCO';deadline=time.monotonic();previous_state=None;last_predict=None;encoder_dt=.2
  try:
   while not self.stop.is_set() and not self.done:
    now=time.monotonic()
    while not self.annotations.empty():
     self.log.write(json.dumps(dict(type='evenement',action=self.annotations.get_nowait(),episode=self.episode,t=now))+'\n')
    if self.pause_requested.is_set():
     self.pause_requested.clear();self.armed.clear();self.arrived=False
     self.log.write(json.dumps(dict(type='evenement',action='pause',episode=self.episode,t=now))+'\n')
    if self.start_requested.is_set():
     self.start_requested.clear();self.episode+=1;self.arrived=False;self.armed.set();self.observation.history[:]=0;stable=0;next_predict=0
     self.log.write(json.dumps(dict(type='evenement',action='depart',episode=self.episode,t=now))+'\n')
    if self.link.failure:raise RuntimeError(self.link.failure)
    if self.vision.failure:raise RuntimeError(self.vision.failure)
    for stamp,velocity,wheels,dt in self.link.take():
     self.observation.history=np.vstack([self.observation.history[1:],velocity]);feedback=velocity;last_encoder=stamp;encoder_dt=dt
     self.log.write(json.dumps(dict(type='encodeur',t=stamp,dt=dt,v_omega=velocity.tolist(),roues=wheels.tolist()))+'\n')
    value=self.vision.read();marker=None if value is None else value[3]
    fresh=marker is not None and now-marker[1]<.4
    encoders=self.link.ready and now-last_encoder<.5
    if now>=next_predict:
     predict_dt=None if last_predict is None else now-last_predict;last_predict=now;infer_started=time.monotonic()
     next_predict=now+.2;applied=np.zeros(2);raw=None;canonical=None;error=None
     if fresh and encoders:
      index,stamp,raw,size=marker;canonical=self.observation.rectify(raw,size);prediction=self.policy.command(canonical,self.observation.history)
      error=float(np.sqrt(np.mean((canonical-TARGET)**2)))
      if not self.armed.is_set():
       stable=0;state='CIBLE - R POUR REPARTIR' if self.arrived else 'PAUSE - R POUR PARTIR'
      else:
       if index!=last_image:stable=stable+1 if error<8 else 0;last_image=index
       if error<8:state='CIBLE';applied=np.zeros(2)
       else:
        state='MODELE' if self.execute else 'APERCU'
        if self.execute:
         applied=prediction*self.scale
         if self.compensateur is not None:applied=self.compensateur.command(applied,self.observation.history,encoder_dt)
      if stable>=4 and abs(feedback[0])<.015 and abs(feedback[1])<.03:
       self.arrived=True;self.armed.clear();self.done=not self.manual
       self.log.write(json.dumps(dict(type='evenement',action='arrivee',episode=self.episode,t=now,erreur_px=error))+'\n')
     else:stable=0;state='ATTENTE ENCODEURS' if not encoders else 'MARQUEUR ABSENT'
     self.log.write(json.dumps(dict(type='modele',episode=self.episode,t=now,etat=state,compensation_moteur=None if self.compensateur is None else self.compensateur.last,prediction_valide=bool(fresh and encoders),arme=self.armed.is_set(),execution=self.execute,image_index_courante=None if value is None else value[0],image_t_courante=None if value is None else value[1],image_index_modele=None if marker is None else marker[0],age_marqueur_s=None if marker is None else now-marker[1],age_encodeurs_s=None if not last_encoder else now-last_encoder,dt_prediction_s=predict_dt,duree_calcul_s=time.monotonic()-infer_started,prediction=prediction.tolist(),commande_appliquee=applied.tolist(),encodeurs=feedback.tolist(),historique_encodeurs=self.observation.history.tolist(),coins_bruts=None if raw is None else raw.tolist(),coins_rectifies=None if canonical is None else canonical.tolist(),erreur_px=error))+'\n');self.log.flush()
    effective=applied if self.execute and self.armed.is_set() and fresh and encoders and not self.done else np.zeros(2)
    if self.compensateur is not None and np.max(np.abs(effective))<1e-8:self.compensateur.reset()
    self.link.set_command(effective)
    self.log.write(json.dumps(dict(type='consigne_liaison',episode=self.episode,t=now,v_omega=effective.tolist(),v_omega_serie=(effective*np.array([1.,-1.])).tolist(),marqueur_frais=bool(fresh),encodeurs_frais=bool(encoders),arme=self.armed.is_set()))+'\n')
    if state!=previous_state:
     self.log.write(json.dumps(dict(type='evenement',action='changement_etat',episode=self.episode,t=now,avant=previous_state,apres=state))+'\n');previous_state=state
    self.log.flush()
    with self.lock:self.view=dict(etat=state,prediction=prediction.copy(),applied=effective.copy(),feedback=feedback.copy(),error=error)
    deadline+=.05;wait=deadline-time.monotonic()
    if wait<0:deadline=time.monotonic();wait=0
    self.stop.wait(wait)
  except Exception as exc:
   self.failure=str(exc);self.log.write(json.dumps(dict(type='evenement',action='erreur_controle',episode=self.episode,t=time.monotonic(),erreur=self.failure))+'\n')
  finally:self.link.set_command(np.zeros(2));self.log.flush()
 def snapshot(self):
  with self.lock:return self.view.copy()
 def close(self):self.stop.set();self.worker.join(timeout=3);self.log.close()

def main():
 p=argparse.ArgumentParser();p.add_argument('--compensation-moteur',action='store_true');p.add_argument('--execute',action='store_true');p.add_argument('--depart-manuel',action='store_true',default=True);p.add_argument('--modele');p.add_argument('--duree',type=float,default=30);p.add_argument('--vitesse',type=float,default=.15);p.add_argument('--camera',default='/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0');p.add_argument('--port',default='/dev/ttyACM0');a=p.parse_args()
 if not 0<a.vitesse<=.15:p.error('Vitesse maximale .15 m/s')
 if not np.isfinite(a.duree) or a.duree<=0:p.error('Duree positive requise')
 selection=json.loads((ROOT/'selection.json').read_text()) if (ROOT/'selection.json').exists() else {}
 name=a.modele or selection.get('modele')
 if not name:raise RuntimeError('Aucun modele retenu : preciser --modele pour un candidat')
 model=ROOT/name;policy=Policy(model);compensateur=None
 if a.compensation_moteur:
  sys.path.insert(0,str(ROOT/'moteurs'))
  from modele import Compensation
  compensateur=Compensation(ROOT/'moteurs/modeles',CFG['entraxe_m'])
 folder=ROOT/'donnees/reel'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ');folder.mkdir(parents=True)
 (folder/'geometrie.json').write_text((ROOT/'config/geometrie.json').read_text())
 (folder/'selection.json').write_text(json.dumps(selection,indent=2))
 (folder/'configuration.json').write_text(json.dumps(dict(arguments=vars(a),date_utc=datetime.now(timezone.utc).isoformat(),horloge_monotonic=time.monotonic(),geometrie_sha256=hashlib.sha256((ROOT/'config/geometrie.json').read_bytes()).hexdigest(),code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),modele=str(model),sha256=hashlib.sha256(model.read_bytes()).hexdigest(),input='coins et vitesses encodeurs mesurees, aucun PnP',commande_hz=20,inference_hz=5,conversion_serie='v_wire=v_modele, omega_wire=-omega_modele'),indent=2))
 camera=vision=link=control=recorder=None;last=None;reason='DUREE_TERMINEE';image=None;started=time.monotonic();window='IA Bezier | Q arret'
 try:
  recorder=Enregistrement(folder);camera=CameraFraiche(a.camera,recorder);vision=Vision(camera,recorder);link=Liaison(a.port,CFG,folder/'serie.jsonl',a.execute,-1);control=Control(link,vision,policy,folder,a.vitesse/.15,a.execute,a.depart_manuel,compensateur)
  while time.monotonic()-started<a.duree:
   if recorder.failure:raise RuntimeError(recorder.failure)
   if control.failure:raise RuntimeError(control.failure)
   value=vision.read()
   if value is not None and value[0]!=last:
    last,stamp,image,_=value;image=image.copy();v=control.snapshot();size=[image.shape[1],image.shape[0]]
    k=np.array(CFG['K_reel'],float);sc=np.array(size)/CFG['taille_image_reelle'];k[0]*=sc[0];k[1]*=sc[1]
    # Rectifier uniquement pour le reseau ; l'image affichee reste brute.
    K=np.array(CFG['K_sim']);rays=cv2.undistortPoints(TARGET.reshape(4,1,2),K,None).reshape(4,2)
    pixels=cv2.projectPoints(np.c_[rays,np.ones(4)],np.zeros(3),np.zeros(3),k,np.array(CFG['dist_reel']))[0].reshape(4,2)
    cv2.polylines(image,[pixels.astype(np.int32)],True,(255,0,255),2)
    texts=[v.get('etat','ATTENTE'), 'Modele v=%.3f omega=%.3f'%tuple(v.get('prediction',[0,0])),'Applique v=%.3f omega=%.3f'%tuple(v.get('applied',[0,0])),'Encodeurs v=%.3f omega=%.3f'%tuple(v.get('feedback',[0,0]))]
    if a.depart_manuel:texts.append('R : depart | ESPACE : pause | F : echec | M : deplacement | Q : quitter')
    texts.append('Version : '+model.parent.name)
    for i,text in enumerate(texts):cv2.putText(image,text,(20,35+32*i),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,255,0),2)
    cv2.imshow(window,cv2.resize(image,(1280,720)))
   key=cv2.waitKey(1)&255
   if key in [ord('q'),27] or control.done:
    reason='TOUCHE_QUITTER' if not control.done else 'CIBLE';break
   if a.depart_manuel and key in [ord('r'),ord('R')]:control.start_requested.set()
   if a.depart_manuel and key==32:control.armed.clear();control.pause_requested.set()
   if key in [ord('f'),ord('F'),ord('m'),ord('M')]:
    action='echec_signale' if key in [ord('f'),ord('F')] else 'repositionnement_manuel'
    control.armed.clear();control.pause_requested.set();control.annotations.put(action)
    recorder.event('annotation_utilisateur',action=action,episode=control.episode,image_index=last)
   if image is not None:
    try:
     if cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:reason='FENETRE_FERMEE';break
    except cv2.error:reason='FENETRE_FERMEE';break
   time.sleep(.01)
 except KeyboardInterrupt:
  reason='CTRL_C'
 except Exception as exc:
  reason='ERREUR: '+str(exc);raise
 finally:
  if recorder is not None:recorder.event('fin_session',raison=reason)
  try:
   if control is not None:control.close()
  finally:
   if link is not None:link.close()
   if vision is not None:vision.close()
   if camera is not None:camera.close()
   if recorder is not None:recorder.close()
   if image is not None:cv2.imwrite(str(folder/'derniere_image.jpg'),image)
   cv2.destroyAllWindows();print('Mesures :',folder,flush=True)
if __name__=='__main__':main()
