"""Comparer les references des professeurs, pas les trajectoires du reseau."""
import os,sys
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/matplotlib-bezier-diagnostic')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from geometrie import GOAL,CFG,wrap
from professeur import Expert
from professeur_avant_alignement_long import Expert as Ancien

def main():
 s=np.array([2.,.35,0.]);s[2]=wrap(np.arctan2(-s[1],-s[0])-CFG['montage_camera_rpy_rad'][2])
 fig,ax=plt.subplots(1,2,figsize=(11,4.5));out=ROOT/'donnees/comparaison_alignement';out.mkdir(exist_ok=True)
 for klass,label,color in [(Ancien,'Ancien : 15 cm droits','#bd5942'),(Expert,'Nouveau : jusqu’a 50 cm droits','#267aa5')]:
  e=klass(s)
  if e.path is None:raise RuntimeError('Exemple inadmissible')
  p=e.path;ax[0].plot(p[:,0],p[:,1],label=label,color=color,lw=2)
  remaining=p[-1,4]-p[:,4];angle=np.degrees(wrap(p[:,2]-GOAL[2]));ax[1].plot(remaining,angle,label=label,color=color,lw=2)
 ax[0].scatter([GOAL[0]],[GOAL[1]],c='black',label='Cible');ax[0].set(xlabel='X (m)',ylabel='Y (m)',title='Trajectoire de reference du professeur');ax[0].set_aspect('equal');ax[0].legend(fontsize=8)
 ax[1].set(xlabel='Distance restante sur la reference (m)',ylabel='Ecart a la direction finale (degres)',title='Le virage se termine plus tot');ax[1].invert_xaxis();ax[1].axvline(.5,color='#267aa5',ls='--',alpha=.5);ax[1].axvline(.15,color='#bd5942',ls='--',alpha=.5)
 for a in ax:a.grid(alpha=.2)
 fig.tight_layout();fig.savefig(out/'reference_15cm_50cm.png',dpi=170);plt.close(fig)
if __name__=='__main__':main()
