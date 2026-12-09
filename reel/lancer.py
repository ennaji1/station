"""Reseau v/omega, coins camera et historique encodeurs ; aucun PnP en commande."""
import argparse,json,os,sys,threading,time,hashlib
from pathlib import Path
from datetime import datetime,timezone
os.environ['QT_QPA_FONTDIR']='/usr/share/fonts/truetype/dejavu'
import cv2,numpy as np
# Le paquet cv2 peut reecrire cette variable pendant son import.
os.environ['QT_QPA_FONTDIR']='/usr/share/fonts/truetype/dejavu'
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from geometrie import CFG,TARGET
from politique import Policy
sys.path.append(str(ROOT.parent/'Retour_Station_Gazebo_20261208/reel'))
from liaison import Liaison
from camera_fraiche import CameraFraiche
from observation import Observation
cv2.setNumThreads(1)

class Vision:
 def __init__(self,camera):
  self.camera=camera;self.lock=threading.Lock();self.stop=threading.Event();self.latest=None;self.failure=None
  self.worker=threading.Thread(target=self.run,daemon=True);self.worker.start()
 def run(self):
  parameters=cv2.aruco.DetectorParameters();parameters.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
  detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100),parameters);index=0;last_marker=None
  try:
   while not self.stop.is_set():
    frame=self.camera.read(index)
    if frame is None:self.stop.wait(.005);continue
    index,stamp,image=frame;c,ids,_=detector.detectMarkers(image);raw=None
    if ids is not None and 23 in ids:
     raw=c[np.flatnonzero(ids.ravel()==23)[0]].reshape(4,2).copy();last_marker=(index,stamp,raw,[image.shape[1],image.shape[0]])
     cv2.aruco.drawDetectedMarkers(image,[raw.reshape(1,4,2)],np.array([[23]],np.int32))
    with self.lock:self.latest=(index,stamp,image,last_marker)
  except Exception as exc:self.failure=str(exc)
 def read(self):
  with self.lock:return self.latest
 def close(self):self.stop.set();self.worker.join(timeout=2)

class Control:
 def __init__(self,link,vision,policy,folder,scale,execute,manual=False):
  self.link=link;self.vision=vision;self.policy=policy;self.scale=scale;self.execute=execute
  self.observation=Observation(CFG);self.stop=threading.Event();self.lock=threading.Lock();self.view={};self.failure=None;self.done=False
  self.manual=manual;self.armed=threading.Event();self.start_requested=threading.Event();self.pause_requested=threading.Event();self.episode=0;self.arrived=False
  if not manual:self.armed.set()
  self.log=(folder/'mesures.jsonl').open('w');self.worker=threading.Thread(target=self.run,daemon=True);self.worker.start()
 def run(self):
  next_predict=0.;last_encoder=0.;feedback=np.zeros(2);prediction=np.zeros(2);applied=np.zeros(2);stable=0;last_image=-1;error=None;state='ATTENTE ARUCO';deadline=time.monotonic()
  try:
   while not self.stop.is_set() and not self.done:
    now=time.monotonic()
    if self.pause_requested.is_set():
     self.pause_requested.clear();self.armed.clear();self.arrived=False
     self.log.write(json.dumps(dict(type='evenement',action='pause',episode=self.episode,t=now))+'\n')
    if self.start_requested.is_set():
     self.start_requested.clear();self.episode+=1;self.arrived=False;self.armed.set();self.observation.history[:]=0;stable=0;next_predict=0
     self.log.write(json.dumps(dict(type='evenement',action='depart',episode=self.episode,t=now))+'\n')
    if self.link.failure:raise RuntimeError(self.link.failure)
    if self.vision.failure:raise RuntimeError(self.vision.failure)
    for stamp,velocity,wheels,dt in self.link.take():
     self.observation.history=np.vstack([self.observation.history[1:],velocity]);feedback=velocity;last_encoder=stamp
     self.log.write(json.dumps(dict(type='encodeur',t=stamp,dt=dt,v_omega=velocity.tolist(),roues=wheels.tolist()))+'\n')
    value=self.vision.read();marker=None if value is None else value[3]
    fresh=marker is not None and now-marker[1]<.4
    encoders=self.link.ready and now-last_encoder<.5
    if now>=next_predict:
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
        if self.execute:applied=prediction*self.scale
      if stable>=4 and abs(feedback[0])<.015 and abs(feedback[1])<.03:
       self.arrived=True;self.armed.clear();self.done=not self.manual
       self.log.write(json.dumps(dict(type='evenement',action='arrivee',episode=self.episode,t=now,erreur_px=error))+'\n')
     else:stable=0;state='ATTENTE ENCODEURS' if not encoders else 'MARQUEUR ABSENT'
     self.log.write(json.dumps(dict(type='modele',episode=self.episode,t=now,etat=state,prediction=prediction.tolist(),commande_appliquee=applied.tolist(),encodeurs=feedback.tolist(),historique_encodeurs=self.observation.history.tolist(),coins_bruts=None if raw is None else raw.tolist(),coins_rectifies=None if canonical is None else canonical.tolist(),erreur_px=error))+'\n');self.log.flush()
    self.link.set_command(applied if self.execute and self.armed.is_set() and fresh and encoders and not self.done else np.zeros(2))
    with self.lock:self.view=dict(etat=state,prediction=prediction.copy(),applied=applied.copy(),feedback=feedback.copy(),error=error)
    deadline+=.05;wait=deadline-time.monotonic()
    if wait<0:deadline=time.monotonic();wait=0
    self.stop.wait(wait)
  except Exception as exc:self.failure=str(exc)
  finally:self.link.set_command(np.zeros(2));self.log.flush()
 def snapshot(self):
  with self.lock:return self.view.copy()
 def close(self):self.stop.set();self.worker.join(timeout=3);self.log.close()

def main():
 p=argparse.ArgumentParser();p.add_argument('--execute',action='store_true');p.add_argument('--depart-manuel',action='store_true');p.add_argument('--modele');p.add_argument('--duree',type=float,default=60);p.add_argument('--vitesse',type=float,default=.15);p.add_argument('--camera',default='/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0');p.add_argument('--port',default='/dev/ttyACM0');a=p.parse_args()
 if not 0<a.vitesse<=.15:p.error('Vitesse maximale .15 m/s')
 selection=json.loads((ROOT/'selection.json').read_text()) if (ROOT/'selection.json').exists() else {}
 name=a.modele or selection.get('modele')
 if not name:raise RuntimeError('Aucun modele retenu : preciser --modele pour un candidat')
 model=ROOT/name;policy=Policy(model)
 folder=ROOT/'donnees/reel'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ');folder.mkdir(parents=True)
 (folder/'configuration.json').write_text(json.dumps(dict(arguments=vars(a),modele=str(model),sha256=hashlib.sha256(model.read_bytes()).hexdigest(),input='coins et vitesses encodeurs mesurees, aucun PnP',commande_hz=20,inference_hz=5,conversion_serie='v_wire=v_modele, omega_wire=-omega_modele'),indent=2))
 camera=vision=link=control=None;last=None;image=None;started=time.monotonic();window='IA Bezier | Q arret'
 try:
  camera=CameraFraiche(a.camera);vision=Vision(camera);link=Liaison(a.port,CFG,folder/'serie.jsonl',a.execute,-1);control=Control(link,vision,policy,folder,a.vitesse/.15,a.execute,a.depart_manuel)
  while time.monotonic()-started<a.duree:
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
    if a.depart_manuel:texts.append('R : depart | ESPACE : pause | Q : quitter')
    texts.append('Version : '+model.parent.name)
    for i,text in enumerate(texts):cv2.putText(image,text,(20,35+32*i),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,255,0),2)
    cv2.imshow(window,cv2.resize(image,(1280,720)))
   key=cv2.waitKey(1)&255
   if key in [ord('q'),27] or control.done:break
   if a.depart_manuel and key in [ord('r'),ord('R')]:control.start_requested.set()
   if a.depart_manuel and key==32:control.armed.clear();control.pause_requested.set()
   if image is not None:
    try:
     if cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:break
    except cv2.error:break
   time.sleep(.01)
 finally:
  try:
   if control is not None:control.close()
  finally:
   if link is not None:link.close()
   if vision is not None:vision.close()
   if camera is not None:camera.close()
   if image is not None:cv2.imwrite(str(folder/'derniere_image.jpg'),image)
   cv2.destroyAllWindows();print('Mesures :',folder,flush=True)
if __name__=='__main__':main()
