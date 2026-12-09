"""Etiquettes terminales du professeur et etiquettes visuelles reelles estimees.
Les labels reels ci-dessous sont calcules (IBVS), pas des actions optimales
mesurees. PnP fournit la profondeur au professeur hors ligne uniquement.
"""
import sys,json
from pathlib import Path
import cv2,numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from geometrie import *
from profil_terminal import profil_terminal

def label_image(c):
 ok,r,t=cv2.solvePnP(POINTS,np.asarray(c,float),K,None)
 if not ok:raise RuntimeError('PnP profondeur indisponible')
 points=POINTS@cv2.Rodrigues(r)[0].T+t.ravel()
 rot=OPTICAL@MOUNT.T
 linear=rot@np.array([1.,0,0]);yaw=rot@np.array([0.,0,1]);offset=rot@np.array([0.,CFG['camera_devant_essieu_m'],0.])
 columns=[]
 for dp in [-np.tile(linear,(4,1)),-offset-np.cross(yaw,points)]:
  derivative=np.c_[K[0,0]*(dp[:,0]*points[:,2]-points[:,0]*dp[:,2])/points[:,2]**2,K[1,1]*(dp[:,1]*points[:,2]-points[:,1]*dp[:,2])/points[:,2]**2]
  columns.append(derivative.ravel())
 J=np.array(columns).T;u=np.linalg.lstsq(J,-.8*(c-TARGET).ravel(),rcond=None)[0];u=np.clip(u,[0,-.22],[.08,.22])
 return profil_terminal(u,float(np.sqrt(np.mean((c-TARGET)**2))))

def main():
 data=np.load(ROOT/'donnees/agrege/apprentissage.npz');X=data['X'];Y=data['Y'].copy();groups=data['groups'];error=np.sqrt(np.mean((X[:,:8].reshape(-1,4,2)*SIZE)**2,axis=(1,2)))
 for i in np.flatnonzero(error<60):Y[i]=profil_terminal(Y[i],error[i])
 xx=[];yy=[];gg=[];sources=[]
 for index,folder in enumerate(sorted((ROOT/'donnees/reel').iterdir())):
  cfg=json.loads((folder/'configuration.json').read_text())
  if not cfg['arguments']['execute']:continue
  records=[json.loads(s) for s in (folder/'mesures.jsonl').read_text().splitlines()]
  for row in records:
   if row['type']!='modele' or row['coins_rectifies'] is None:continue
   c=np.array(row['coins_rectifies']);e=float(np.sqrt(np.mean((c-TARGET)**2)))
   if not 8<e<65:continue
   xx.append(features(c,row['historique_encodeurs']));yy.append(label_image(c));gg.append(90000000+index)
  sources.append(str(folder))
 if xx:
  X=np.concatenate([X]+[np.array(xx)]*30);Y=np.concatenate([Y]+[np.array(yy)]*30);groups=np.concatenate([groups]+[np.array(gg)]*30)
 out=ROOT/'donnees/terminal';out.mkdir(exist_ok=True);np.savez_compressed(out/'apprentissage.npz',X=X,Y=Y,groups=groups)
 (out/'sources.json').write_text(json.dumps(dict(source='Simulation analytique + labels IBVS calcules sur images reelles ; pas des trajectoires Gazebo',v_min=.012,omega_min=.03,seuil_image_px=8,activation_px=60,observations_reelles=len(xx),poids_reel=30,essais_reels=sources),indent=2));print('lignes',len(X),'photos terminales',len(xx),'labels debut',yy[:3],flush=True)
if __name__=='__main__':main()
