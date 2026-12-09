"""Appliquer une nouvelle cible et l'ajustement commun, avant entrainement.
Toute modification du JSON invalide volontairement les anciens poids.
"""
import json,math,shutil
from pathlib import Path
from datetime import datetime,timezone
import cv2,numpy as np
ROOT=Path(__file__).resolve().parent

def main():
 path=ROOT/'config/geometrie.json';cfg=json.loads(path.read_text());fit=json.loads((ROOT/'donnees/ajustement.json').read_text());capture=json.loads((ROOT/'donnees/nouvelle_cible.json').read_text())
 if capture['resolution']!=cfg['taille_image_reelle']:raise RuntimeError('Resolution de capture incompatible avec K')
 if not capture.get('orientation_chassis_connue'):raise RuntimeError('Orientation finale non indiquee')
 target=cv2.undistortPoints(np.array(capture['raw_corners_px']).reshape(4,1,2),np.array(cfg['K_reel']),np.array(cfg['dist_reel']),P=np.array(cfg['K_sim'])).reshape(4,2)
 yaw=capture['cap_chassis_monde_rad'];goal=fit['cible_xy']+[yaw];offset=cfg['camera_devant_essieu_m']*np.array([np.cos(yaw),np.sin(yaw)])
 cfg.update(montage_camera_rpy_rad=fit['montage_rpy_rad'],hauteur_camera_m=fit['hauteur_camera_m'],pose_cible_essieu_xy_yaw=goal,camera_cible_position_monde=[*(np.array(goal[:2])+offset),fit['hauteur_camera_m']],cible_pixels_rectifies=target.tolist(),source_nouvelle_cible=str((ROOT/'donnees/nouvelle_cible.json').resolve()),statut_orientation='Nouvelle cible alignee par utilisateur ; ajustement commun cible et 14 observations reelles',erreur_ajustement_rectifiee_sim_rms_px=fit['rms_px'],erreur_ajustement_capture_reelle_rms_px=None,objectif='Huit pixels de la nouvelle cible reelle ; montage ajuste sur plusieurs observations')
 for key in ['cible_geometrie_projettee_pixels','erreur_cible_pnp_rms_px']:cfg.pop(key,None)
 archive=ROOT/'config/archives';archive.mkdir(exist_ok=True);shutil.copy2(path,archive/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')+'.json'));path.write_text(json.dumps(cfg,indent=2))
if __name__=='__main__':main()
