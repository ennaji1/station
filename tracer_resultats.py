"""Carte des departs et trajectoires d'une evaluation numerique en boucle fermee."""
import os,json,argparse
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR','/tmp/matplotlib-bezier-diagnostic')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
ROOT=Path(__file__).resolve().parent

def main():
 p=argparse.ArgumentParser();p.add_argument('evaluation');a=p.parse_args();folder=ROOT/'donnees'/a.evaluation;data=json.loads((folder/'resultats.json').read_text());fig,axes=plt.subplots(1,2,figsize=(11,5))
 for flag,color,label in [(None,'#999999','Courbe professeur inadmissible'),(True,'#16865c','Arrivee'),(False,'#c44040','Echec sur depart admissible')]:
  rows=[r for r in data['resultats'] if (not r['expert_admissible'] if flag is None else r['expert_admissible'] and r['success']==flag)]
  if rows:
   q=np.array([r['depart'][:2] for r in rows]);axes[0].scatter(q[:,0],q[:,1],s=22,c=color,label=label)
 for r in data['resultats'][::max(1,len(data['resultats'])//20)]:
  if not r['trace']:continue
  q=np.array([x['pose'][:2] for x in r['trace']]);axes[1].plot(q[:,0],q[:,1],color='#16865c' if r['success'] else '#c44040',alpha=.65,lw=1.)
 for ax in axes:
  ax.set(xlabel='X essieu (m)',ylabel='Y essieu (m)',xlim=(0,3.2),ylim=(-1.7,1.7));ax.set_aspect('equal');ax.grid(alpha=.2)
 axes[0].legend(fontsize=8);axes[0].set_title('Couverture des departs');axes[1].set_title('Extrait des trajectoires du reseau')
 fig.suptitle(f"Simulation numerique, seed {data['seed']} : {data['success']}/{data['episodes']} tous departs ; {data['success_admissible']}/{data['admissible']} admissibles")
 fig.tight_layout();fig.savefig(folder/'performance.png',dpi=160);plt.close(fig)
if __name__=='__main__':main()
