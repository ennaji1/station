"""Verifier l'armement sans aucun port serie ni camera physique."""
import sys,time,tempfile,unittest
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'reel'))
from lancer import Control
class Link:
 ready=True;failure=None
 def __init__(self):self.commands=[]
 def take(self):return [(time.monotonic(),np.zeros(2),np.zeros(2),.2)]
 def set_command(self,c):self.commands.append(np.array(c))
class Vision:
 failure=None
 def read(self):
  return (1,time.monotonic(),None,(1,time.monotonic(),np.array([[800.,400.],[900.,400.],[900.,500.],[800.,500.]]),[1920,1080]))
class Policy:
 def command(self,c,h):return np.array([.05,.1])
def until(condition):
 deadline=time.monotonic()+1.5
 while not condition() and time.monotonic()<deadline:time.sleep(.01)
 return condition()
class Manual(unittest.TestCase):
 def test_zero_avant_r_et_apres_pause(self):
  with tempfile.TemporaryDirectory() as folder:
   link=Link();control=Control(link,Vision(),Policy(),Path(folder),1.,True,manual=True)
   try:
    self.assertTrue(until(lambda:len(link.commands)>=6))
    self.assertTrue(all(np.allclose(c,0) for c in link.commands))
    control.start_requested.set()
    self.assertTrue(until(lambda:any(c[0]>.01 for c in link.commands)))
    control.armed.clear();control.pause_requested.set()
    self.assertTrue(until(lambda:np.allclose(link.commands[-1],0)))
    self.assertIsNone(control.failure)
   finally:control.close()
if __name__=='__main__':unittest.main()
