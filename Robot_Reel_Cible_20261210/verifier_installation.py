"""Verifier fichiers, poids et imports sans ouvrir camera ni port Arduino."""
import hashlib,json,sys
from pathlib import Path
import numpy as np,cv2,serial,scipy
ROOT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'reel'),str(ROOT/'moteurs')]
from geometrie import TARGET
from politique import Policy
from modele import Compensation
from lancer import Control
manifest=json.loads((ROOT/'manifest.json').read_text())
for name,digest in manifest['fichiers_sha256'].items():
 if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest:raise RuntimeError('Fichier modifie ou incomplet : '+name)
assert hasattr(cv2.aruco,'ArucoDetector'),'OpenCV contrib requis'
model=json.loads((ROOT/'selection.json').read_text())['modele']
command=Policy(ROOT/model).command(TARGET,np.zeros((10,2)))
assert command.shape==(2,) and np.isfinite(command).all()
assert 0<=command[0]<=.15 and abs(command[1])<=.25
np.testing.assert_allclose(Compensation(ROOT/'moteurs/modeles').command(np.zeros(2),np.zeros((10,2))),0)
print('Installation et empreintes OK ; camera et Arduino non ouverts.')
print('Modele :',model)
print('Versions : Python',sys.version.split()[0],'OpenCV',cv2.__version__,'NumPy',np.__version__,'SciPy',scipy.__version__,'pyserial',serial.__version__)
