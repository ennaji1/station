"""Mesures d'evaluation uniquement, a partir des poses numeriques journalisees."""
import json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'src'))
from geometrie import GOAL,wrap

def measure(folder):
 d=json.loads((folder/'resultats.json').read_text());angles=[];lateral=[]
 for r in d['resultats']:
  if not r['expert_admissible'] or r['depart'][0]-GOAL[0]<=.5:continue
  for row in r['trace']:
   s=np.array(row['pose'])
   if s[0]-GOAL[0]<=.5:
    angles.append(abs(float(np.degrees(wrap(s[2]-GOAL[2])))));lateral.append(abs(float(s[1]-GOAL[1]))*100);break
 result=dict(source='Pose numerique uniquement pour evaluation ; pas une entree reseau',episodes_entree_zone_50cm=len(angles),angle_median_deg=float(np.median(angles)) if angles else None,angle_moyen_deg=float(np.mean(angles)) if angles else None,decalage_lateral_median_cm=float(np.median(lateral)) if lateral else None,arrivees_admissibles=d['success_admissible'],departs_admissibles=d['admissible'])
 (folder/'alignement_50cm.json').write_text(json.dumps(result,indent=2));print(folder.name,result)
for name in sys.argv[1:]:measure(ROOT/'donnees'/name)
