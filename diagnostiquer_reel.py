"""Comparer les coins reels au domaine geometrique du professeur, sans moteurs.

PnP sert uniquement au diagnostic hors ligne, jamais a commander la politique.
"""
import argparse, json, sys, os
from pathlib import Path
import cv2
import numpy as np
from scipy.optimize import least_squares
ROOT=Path(__file__).resolve().parent
os.environ.setdefault('MPLCONFIGDIR','/tmp/matplotlib-bezier-diagnostic')
sys.path.insert(0,str(ROOT/'src'))
from geometrie import CFG,K,MOUNT,OPTICAL,POINTS,TARGET,GOAL,project,features
from politique import Policy

def inspect(corners, history, policy):
    c=np.asarray(corners,dtype=float)
    ok,rv,t=cv2.solvePnP(POINTS,c,K,None,flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok: raise RuntimeError('PnP diagnostic impossible')
    R=cv2.Rodrigues(rv)[0]
    camera=(-R.T@t).ravel()
    body=R.T@OPTICAL@MOUNT.T
    yaw=np.arctan2(body[1,0],body[0,0])
    start=np.r_[camera[:2]-CFG['camera_devant_essieu_m']*np.array([np.cos(yaw),np.sin(yaw)]),yaw]
    def residual(s):
        return np.nan_to_num((project(s)[0]-c).ravel(),nan=1e4,posinf=1e4,neginf=-1e4)
    candidates=[least_squares(residual,start)]
    for y in [-1.,0.,1.]:
        candidates.append(least_squares(residual,[1.8,y,np.pi],max_nfev=200))
    fit=min(candidates,key=lambda r:np.linalg.norm(r.fun))
    x=(policy.d['basis']@features(c,history)-policy.d['mean'])/policy.d['std']*policy.d['input_scale']
    raw=policy.net('base',x,[0,2,4,6])
    if 'residual_0_weight' in policy.d: raw+=policy.net('residual',np.r_[x,raw],[0,2,4])
    return dict(pose_plane_ajustee=fit.x.tolist(),coins_projection=project(fit.x)[0].tolist(),
        rms_projection_plane_px=float(np.sqrt(np.mean(fit.fun**2))),
        camera_pnp_xyz_m=camera.tolist(),
        pitch_corps_pnp_deg=float(np.degrees(np.arctan2(-body[2,0],np.hypot(body[0,0],body[1,0])))),
        prediction_avant_limitation=(raw*[.15,.25]).tolist(),
        prediction_appliquee=policy.command(c,history).tolist())

def main():
    p=argparse.ArgumentParser();p.add_argument('--essai');p.add_argument('--modele',default='modeles/imitation_tangentes/modele.npz');a=p.parse_args()
    folder=Path(a.essai) if a.essai else sorted((ROOT/'donnees/reel').iterdir())[-1]
    policy=Policy(ROOT/a.modele)
    records=[json.loads(s) for s in (folder/'mesures.jsonl').read_text().splitlines()]
    records=[r for r in records if r['type']=='modele' and r['coins_rectifies'] is not None]
    if not records: raise RuntimeError('Aucune observation ArUco dans cet essai')
    result=dict(source='Diagnostic hors ligne des coins reels ; aucune commande moteur',
        cible=inspect(TARGET,np.zeros((10,2)),policy),
        observations=[dict(t=r['t'],**inspect(r['coins_rectifies'],r['historique_encodeurs'],policy)) for r in [records[0],records[-1]]])
    (folder/'diagnostic_geometrie.json').write_text(json.dumps(result,indent=2))
    for name,r in [('cible',result['cible']),('debut',result['observations'][0]),('fin',result['observations'][-1])]:
        print(name,'RMS geometrie plane:',round(r['rms_projection_plane_px'],3),'px ; sortie brute:',r['prediction_avant_limitation'])
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(8,5))
    c=np.array(records[-1]['coins_rectifies']);q=np.array(result['observations'][-1]['coins_projection'])
    for label,v in [('Observation reelle',c),('Meilleure projection du montage fixe',q),('Cible',TARGET)]:
        v=np.vstack([v,v[0]]);ax.plot(v[:,0],v[:,1],'o-',label=label)
    ax.set(xlim=(0,1280),ylim=(720,0),xlabel='u (px)',ylabel='v (px)',title='Camera canonique : observation et geometrie d’entraînement')
    ax.set_aspect('equal');ax.legend();fig.tight_layout();fig.savefig(folder/'comparaison_geometrie.png',dpi=160);plt.close(fig)
if __name__=='__main__':main()
