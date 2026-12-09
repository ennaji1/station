"""Professeur quadratique : geometrie connue uniquement pour produire les etiquettes."""
import numpy as np
from geometrie import CFG,GOAL,SIZE,TARGET,project,wrap

def quadratic(p0,p1,p2,count=81):
 t=np.linspace(0,1,count)[:,None];path=(1-t)**2*p0+2*t*(1-t)*p1+t*t*p2
 d=2*((1-t)*(p1-p0)+t*(p2-p1));dd=2*(p2-2*p1+p0);norm=np.linalg.norm(d,axis=1)
 if norm.min()<1e-5:return None
 k=(d[:,0]*dd[1]-d[:,1]*dd[0])/norm**3
 return np.c_[path,np.unwrap(np.arctan2(d[:,1],d[:,0])),k,np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]]

class Expert:
 def __init__(self,state):
  self.path=None;self.index=0;self.controls=None;choices=[]
  direction=np.array([np.cos(GOAL[2]),np.sin(GOAL[2])]);length=np.linalg.norm(state[:2]-GOAL[:2])
  for tail in [.10,.18,.28]:
   stage=GOAL[:2]-tail*direction
   for factor in [.06,.12,.22,.38,.60]:
    control=stage-factor*length*direction
    if control[0]>=state[0]-.025:continue
    p=quadratic(state[:2],control,stage)
    if p is None or abs(p[:,3]).max()>8:continue
    uv=project(p[::4,:3])
    if not np.isfinite(uv).all() or (uv<10).any() or (uv>SIZE-10).any():continue
    headings=state[2]+np.linspace(0,1,12)*wrap(p[0,2]-state[2]);rot=np.c_[np.tile(state[:2],(12,1)),headings]
    ruv=project(rot)
    if not np.isfinite(ruv).all() or (ruv<6).any() or (ruv>SIZE-6).any():continue
    t=np.linspace(0,1,16);xy=stage+t[:,None]*tail*direction
    end=np.c_[xy,np.full(len(t),GOAL[2]),np.zeros(len(t)),p[-1,4]+t*tail]
    p=np.vstack([p,end[1:]])
    cost=p[-1,4]+.07*abs(wrap(p[0,2]-state[2]))+.004*np.mean(p[:,3]**2)
    choices.append((cost,p,np.array([state[:2],control,stage]),tail))
  if choices:
   _,self.path,self.controls,self.tail=min(choices,key=lambda x:x[0])
  self.phase='ORIENTATION'
 def command(self,state,feedback):
  uv=project(state)[0]
  if np.sqrt(np.mean((uv-TARGET)**2))<5:return np.zeros(2)
  direction=np.array([np.cos(GOAL[2]),np.sin(GOAL[2])]);normal=np.array([-direction[1],direction[0]])
  delta=state[:2]-GOAL[:2];longitudinal=-float(delta@direction);lateral=float(delta@normal)
  if np.linalg.norm(delta)<.32:
   # Asservissement visuel terminal du professeur ; aucune pose en entree du reseau.
   h=state[2];eps=.0001;states=np.tile(state,(3,1));states[1,:2]+=eps*np.array([np.cos(h),np.sin(h)]);states[2,2]+=eps
   pixels=project(states);J=np.c_[((pixels[1]-pixels[0])/eps).ravel(),((pixels[2]-pixels[0])/eps).ravel()]
   cmd=np.linalg.lstsq(J,-.8*(uv-TARGET).ravel(),rcond=None)[0]
   cmd[0]=max(0.,cmd[0]);return np.clip(cmd,[0,-.22],[.08,.22])
  if self.path is None:return np.zeros(2)
  p=self.path
  if self.phase=='ORIENTATION':
   error=wrap(p[0,2]-state[2])
   if abs(error)<.03 and abs(feedback[1])<.05:self.phase='COURBE'
   else:return np.array([0.,np.clip(1.4*error-.15*feedback[1],-.22,.22)])
  low=max(0,self.index-3);high=min(len(p),self.index+16);self.index=low+int(np.argmin(np.linalg.norm(p[low:high,:2]-state[:2],axis=1)))
  ref=p[self.index];remaining=p[-1,4]-ref[4];dx,dy=ref[:2]-state[:2];h=state[2]
  ey=-np.sin(h)*dx+np.cos(h)*dy;ex=np.cos(h)*dx+np.sin(h)*dy;eh=wrap(ref[2]-h)
  vref=min(.15,np.sqrt(max(0,2*.07*remaining)),.18/max(abs(ref[3]),1e-4))
  v=np.clip(vref*np.cos(eh)+.5*ex,0,.15);w=np.clip(vref*ref[3]+1.5*eh+2.8*ey-.10*feedback[1],-.25,.25)
  return np.array([v,w])
