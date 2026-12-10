"""Deux modeles moteur distincts du reseau visuel ; aucune ouverture USB."""
from pathlib import Path
import numpy as np

class Regression:
 def __init__(self,path):
  with np.load(path) as a:self.d={k:a[k] for k in a.files}
 def predict(self,x):
  return np.r_[(np.asarray(x)-self.d['mean'])/self.d['std'],1.]@self.d['W']

class Compensation:
 def __init__(self,folder,track=.4):
  self.direct=Regression(Path(folder)/'direct.npz');self.inverse=Regression(Path(folder)/'inverse.npz')
  self.track=track;self.previous=np.zeros(2);self.last={}
 def wheels(self,body):
  v,w=np.asarray(body);return np.array([v+self.track*w/2,v-self.track*w/2])
 def body(self,wheels):
  g,d=wheels;return np.array([(g+d)/2,(g-d)/self.track])
 def reset(self):self.previous[:]=0
 def command(self,desired,history,dt=.2):
  desired=np.asarray(desired,dtype=float);history=np.asarray(history,dtype=float)
  if desired.shape!=(2,) or history.shape!=(10,2) or not np.isfinite(np.r_[desired,history.ravel(),dt]).all():raise ValueError('Contexte moteur invalide')
  if not 0<=desired[0]<=.15 or abs(desired[1])>.25:raise ValueError('Demande hors limites')
  if np.max(np.abs(desired))<1e-8:
   self.reset();self.last=dict(etat='ARRET');return np.zeros(2)
  y1=self.wheels(history[-1]);y2=self.wheels(history[-2]);target=self.wheels(desired)
  x=np.r_[y1,y2,target,self.previous,dt]
  d=self.inverse.d;tol=np.maximum(.01,(d['input_max']-d['input_min'])*.20)
  covered=bool(np.all(x>=d['input_min']-tol) and np.all(x<=d['input_max']+tol))
  if covered:
   predicted=self.body(self.inverse.predict(x))
   proposal=np.clip(desired+np.clip(predicted-desired,[-.03,-.05],[.03,.05]),[0,-.25],[.15,.25])
   # Verifier l'inverse avec le modele direct : inclure la demande originale
   # empeche de retenir une correction dont l'erreur predite est plus grande.
   dv,dw=np.meshgrid(np.linspace(-.03,.03,9),np.linspace(-.05,.05,9))
   candidates=np.clip(np.vstack([desired,proposal,desired+np.c_[dv.ravel(),dw.ravel()]]),[0,-.25],[.15,.25])
   candidate_wheels=np.c_[candidates[:,0]+self.track*candidates[:,1]/2,candidates[:,0]-self.track*candidates[:,1]/2]
   inputs=np.tile(np.r_[y1,y2,target,self.previous,dt],(len(candidates),1));inputs[:,4:6]=candidate_wheels
   fd=self.direct.d;pred=np.c_[(inputs-fd['mean'])/fd['std'],np.ones(len(inputs))]@fd['W']
   scores=np.sum((pred-target)**2,axis=1)+.01*np.sum((candidate_wheels-target)**2,axis=1)
   command=candidates[int(np.argmin(scores))]
  else:command=desired.copy()
  forward_x=np.r_[y1,y2,self.wheels(command),self.previous,dt]
  estimate=self.body(self.direct.predict(forward_x))
  self.last=dict(etat='COMPENSATION' if covered else 'HORS_DOMAINE_IDENTIFIE',demande=desired.tolist(),commande=command.tolist(),encodeurs_predits=estimate.tolist())
  self.previous=self.wheels(command)
  return command
