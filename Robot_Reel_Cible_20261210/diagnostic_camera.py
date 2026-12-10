"""Mesure du debit camera effectivement lu, sans Arduino ni moteurs."""
import argparse,json,os,sys,time
from pathlib import Path
os.environ['QT_QPA_FONTDIR']='/usr/share/fonts/truetype/dejavu'
import cv2
os.environ['QT_QPA_FONTDIR']='/usr/share/fonts/truetype/dejavu'
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'reel'))
from camera_fraiche import CameraFraiche

def main():
 p=argparse.ArgumentParser();p.add_argument('--camera',default='/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0');p.add_argument('--duree',type=float,default=20);a=p.parse_args()
 if a.duree<=0:p.error('Duree positive requise')
 camera=CameraFraiche(a.camera);last=0;seen=0;first_index=None;first_stamp=None;last_stamp=None;size=None;started=time.monotonic();result={}
 try:
  while time.monotonic()-started<a.duree:
   frame=camera.read(last)
   if frame is not None:
    last,stamp,image=frame;seen+=1;last_stamp=stamp;size=[image.shape[1],image.shape[0]]
    if first_index is None:first_index=last;first_stamp=stamp
    duration=stamp-first_stamp;fps=(last-first_index)/duration if duration>0 else 0
    cv2.putText(image,'Camera : %.1f images/s | Q quitter'%fps,(15,35),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,255,0),2)
    cv2.imshow('Diagnostic camera',image)
   if cv2.waitKey(1)&255 in (ord('q'),27):break
   time.sleep(.002)
 finally:
  camera.close();cv2.destroyAllWindows()
  duration=0 if first_stamp is None else last_stamp-first_stamp
  result=dict(camera=a.camera,taille_image=size,duree_flux_s=duration,images_lues_par_capture=0 if first_index is None else last-first_index+1,images_affichees=seen,fps_capture=(last-first_index)/duration if duration>0 else 0,erreur=camera.failure)
  out=ROOT/'donnees/diagnostic_camera';out.mkdir(parents=True,exist_ok=True);path=out/(time.strftime('%Y%m%d_%H%M%S')+'.json');path.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));print('Mesures :',path)
if __name__=='__main__':main()
