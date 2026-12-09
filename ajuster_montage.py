"""Ajustement hors ligne : nouvelle cible + vues des essais precedents.
Les hauteurs et poses obtenues sont estimees ; aucune commande moteur.
Execute depuis la racine du projet.
"""
import sys,json,pathlib,numpy as np,cv2
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
sys.path.insert(0,'Apprentissage_Bezier_Camera_20261209/src');from geometrie import *
capture=json.loads(pathlib.Path('Apprentissage_Bezier_Camera_Actualisee_20261209/donnees/nouvelle_cible.json').read_text());newtarget=cv2.undistortPoints(np.array(capture['raw_corners_px']).reshape(4,1,2),np.array(CFG['K_reel']),np.array(CFG['dist_reel']),P=K).reshape(4,2);obs=[newtarget];seeds=[GOAL.copy()]
for folder in sorted((ROOT/'donnees/reel').iterdir()):
 rows=[json.loads(s) for s in (folder/'mesures.jsonl').read_text().splitlines()];rows=[r for r in rows if r['type']=='modele' and r['coins_rectifies'] is not None]
 for r in rows[::max(1,len(rows)//4)]:
  c=np.array(r['coins_rectifies']);ok,rv,t=cv2.solvePnP(POINTS,c,K,None);rcw=cv2.Rodrigues(rv)[0];C=(-rcw.T@t).ravel();body=rcw.T@OPTICAL@MOUNT.T;yaw=np.arctan2(body[1,0],body[0,0]);seeds.append(np.r_[C[:2]-.24*np.array([np.cos(yaw),np.sin(yaw)]),yaw]);obs.append(c)
obs=np.array(obs);n=len(obs)
def projection(z):
 mount=Rotation.from_euler('xyz',z[:3]).as_matrix();states=np.r_[z[3:5],np.pi,z[5:-1]].reshape(-1,3);R=Rotation.from_euler('xyz',np.c_[np.zeros(n),np.zeros(n),states[:,2]]).as_matrix();C=np.c_[states[:,:2]+.24*np.c_[np.cos(states[:,2]),np.sin(states[:,2])],np.full(n,z[-1])];rcw=OPTICAL@mount.T@R.transpose(0,2,1);p=np.einsum('nij,nkj->nki',rcw,POINTS[None]-C[:,None]);uv=np.einsum('ij,nkj->nki',K,p);return uv[:,:,:2]/uv[:,:,2:3]
z=np.r_[CFG['montage_camera_rpy_rad'],seeds[0][:2],np.array(seeds[1:]).ravel(),.275]
fit=least_squares(lambda z:(projection(z)-obs).ravel(),z,max_nfev=250,loss='soft_l1',f_scale=1.)
print('n',n,'rms',np.sqrt(np.mean((projection(fit.x)-obs)**2)),'hauteur',fit.x[-1],'montage_deg',np.degrees(fit.x[:3]),'cible',fit.x[3:5]);print('perimage',np.sqrt(np.mean((projection(fit.x)-obs)**2,axis=(1,2))))
(pathlib.Path('Apprentissage_Bezier_Camera_Actualisee_20261209/donnees/ajustement.json')).write_text(json.dumps(dict(nombre_vues=n,rms_px=float(np.sqrt(np.mean((projection(fit.x)-obs)**2))),hauteur_camera_m=float(fit.x[-1]),montage_rpy_rad=fit.x[:3].tolist(),cible_xy=fit.x[3:5].tolist(),parametres=fit.x.tolist(),rms_par_vue=np.sqrt(np.mean((projection(fit.x)-obs)**2,axis=(1,2))).tolist()),indent=2))
