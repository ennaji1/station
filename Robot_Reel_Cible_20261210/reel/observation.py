"""Entree du reseau reel : coins rectifies + vitesses issues des comptes encodeurs.
Ce module n'ouvre pas de port serie et n'envoie aucune consigne moteur.
"""
import json
from pathlib import Path
import numpy as np,cv2
ROOT=Path(__file__).resolve().parents[1]
class Observation:
 def __init__(self,geometry=None,encoder_signs=(1,1),omega_sign=1):
  self.cfg=json.loads((ROOT/'config/geometrie.json').read_text()) if geometry is None else geometry
  self.K=np.array(self.cfg['K_reel']);self.dist=np.array(self.cfg['dist_reel']);self.P=np.array(self.cfg['K_sim']);self.history=np.zeros((10,2));self.previous=None;self.signs=np.array(encoder_signs);self.omega_sign=float(omega_sign)
 def rectify(self,corners,image_size):
  reference=np.array(self.cfg['taille_image_reelle']);scale=np.array(image_size)/reference;K=self.K.copy();K[0,:]*=scale[0];K[1,:]*=scale[1]
  return cv2.undistortPoints(np.asarray(corners,dtype=float).reshape(4,1,2),K,self.dist,P=self.P).reshape(4,2)
 def reset(self):self.history[:]=0.;self.previous=None
 def encoder(self,left_count,right_count,timestamp):
  counts=np.array([left_count,right_count],float)
  if self.previous is None:self.previous=(counts,float(timestamp));return None
  previous,t0=self.previous;dt=float(timestamp)-t0
  if dt<self.cfg['periode_controle_s']-1e-6:return None
  if dt>.6:self.reset();self.previous=(counts,float(timestamp));raise ValueError('Mesure encodeur ancienne : historique reinitialise')
  wheel=(counts-previous)*self.signs*2*np.pi*self.cfg['rayon_roue_m']/np.array([self.cfg['encodeur_comptes_tour_g'],self.cfg['encodeur_comptes_tour_d']])/dt
  velocity=np.array([wheel.mean(),self.omega_sign*(wheel[1]-wheel[0])/self.cfg['entraxe_m']]);self.history=np.vstack([self.history[1:],velocity]);self.previous=(counts,float(timestamp));return velocity
