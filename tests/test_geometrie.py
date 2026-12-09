import sys,unittest,json
from pathlib import Path
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from geometrie import CFG,GOAL,TARGET,SIZE,project,features,POINTS,K,MOUNT,OPTICAL
from politique import Policy
from professeur import Expert
class Geometrie(unittest.TestCase):
 def test_segment_final_long_et_droit(self):
  expert=Expert(np.array([2.,GOAL[1],GOAL[2]]))
  self.assertIsNotNone(expert.path)
  self.assertAlmostEqual(expert.longueur_droite_finale,.50)
  tail=expert.path[-35:]
  np.testing.assert_allclose(tail[:,1],GOAL[1],atol=1e-10)
  np.testing.assert_allclose(tail[:,2],GOAL[2],atol=1e-10)
  np.testing.assert_allclose(tail[:,3],0.,atol=1e-10)
  self.assertAlmostEqual(np.linalg.norm(tail[-1,:2]-tail[0,:2]),.50)
 def test_projection_vectorisee_contre_opencv(self):
  states=np.array([[1.4,.3,2.9],[2.,-.8,-2.8],GOAL])
  for state,observed in zip(states,project(states)):
   body=Rotation.from_euler('xyz',[0,0,state[2]]).as_matrix()
   rcw=OPTICAL@MOUNT.T@body.T
   centre=np.r_[state[:2]+CFG['camera_devant_essieu_m']*np.array([np.cos(state[2]),np.sin(state[2])]),CFG['hauteur_camera_m']]
   expected=cv2.projectPoints(POINTS,cv2.Rodrigues(rcw)[0],-rcw@centre,K,None)[0].reshape(4,2)
   np.testing.assert_allclose(observed,expected,atol=1e-8)
 def test_nouvelle_calibration(self):
  self.assertAlmostEqual(CFG['K_reel'][0][0],1409.2724361541118)
  self.assertLess(np.sqrt(np.mean((project(GOAL)[0]-TARGET)**2)),3.)
 def test_entrees_limitees_coins_et_encodeurs(self):
  history=np.arange(20).reshape(10,2)*.001;x=features(TARGET,history)
  self.assertEqual(x.shape,(28,));np.testing.assert_array_equal(x[:8],np.zeros(8))
  np.testing.assert_allclose(x[8:].reshape(10,2),history/[.15,.25],rtol=1e-6)
 def test_domaine_sorties(self):
  path=ROOT/'modeles/imitation_tangentes/modele.npz'
  if not path.exists():self.skipTest('Poids pas encore recuperes')
  policy=Policy(path);data=np.load(ROOT/'donnees/professeur_tangentes/apprentissage.npz')
  for x in data['X'][::max(1,len(data['X'])//60)]:
   c=x[:8].reshape(4,2)*SIZE+TARGET;h=x[8:].reshape(10,2)*[.15,.25]
   cmd=policy.command(c,h);self.assertTrue(np.isfinite(cmd).all());self.assertGreaterEqual(cmd[0],0.);self.assertLessEqual(cmd[0],.15);self.assertLessEqual(abs(cmd[1]),.25)
 def test_geometrie_poids_inchangeable(self):
  path=ROOT/'modeles/imitation_tangentes/modele.npz'
  if not path.exists():self.skipTest('Poids pas encore recuperes')
  p=Policy(path);self.assertIn('geometrie_sha256',p.d)
if __name__=='__main__':unittest.main()
