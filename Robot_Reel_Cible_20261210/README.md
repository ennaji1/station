# Essai du modele V2 sur un autre PC

Ce dossier est autonome : aucun ROS, Docker, Gazebo, PyTorch ni ancien dossier du projet n'est necessaire. Le calcul du reseau utilise NumPy. Il contient le candidat V2 avec son residuel, la nouvelle cible reelle, la calibration, la lecture Logitech, la liaison Arduino et la compensation moteur optionnelle.

Le candidat atteint 211/216 departs admissibles en simulation numerique sur trois jeux. Le jeu Gazebo de reference donne 2/6 arrivees, deux pertes du marqueur et deux arrets pour images anciennes. Le modele reste un candidat de comparaison. Les regressions moteur directes/inverses sont identifiees sur les anciens journaux reels ; leur compensation n'a pas encore ete validee par comparaison physique.

## Installation sur Ubuntu

Python 3.10 a 3.14. L'installation est verifiee dans des environnements neufs sous Python 3.10 et 3.14. Les dependances sont choisies selon la version de Python ; aucun changement de version du systeme n'est necessaire. Sur l'autre PC :

```bash
sudo apt update
sudo apt install python3-venv libgl1 libglib2.0-0 fonts-dejavu-core v4l-utils
git clone --depth 1 https://github.com/ennaji1/station.git
cd station/Robot_Reel_Cible_20261210
bash installer.sh
```

Si le depot est deja clone, faire `git pull` depuis ce depot puis entrer dans `Robot_Reel_Cible_20261210`. L'installation cree `.venv` et verifie les fichiers et les poids sans ouvrir les peripheriques. Elle ne lance pas les moteurs.

Si une ancienne version de l'installateur affiche `Utiliser Python 3.10, 3.11 ou 3.12`, recuperer la correction puis relancer :

```bash
cd ~/station_test
git pull --ff-only
cd Robot_Reel_Cible_20261210
bash installer.sh
```

## Camera et Arduino

Brancher la Logitech et l'Arduino sur ce PC ; fermer le moniteur serie. Les chemins par defaut sont :

```text
Camera : /dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920-video-index0
Arduino : /dev/ttyACM0, 57600 bauds
```

Verification des peripheriques :

```bash
v4l2-ctl --list-devices
ls -l /dev/serial/by-id/
```

On peut ajouter `--camera /dev/video2 --port /dev/ttyACM0` aux commandes ci-dessous en adaptant les chemins trouves. Utiliser le firmware Mega `reel/arduino_plateforme/arduino_plateforme.ino` si celui-ci n'est pas deja televerse. Il inclut la lecture encodeurs et le PI, sans bibliotheque externe. Le programme PC controle sa version et sa geometrie.

| Connexion | Gauche | Droite |
|---|---:|---:|
| DIR | 8 | 12 |
| PWM | 6 | 11 |
| Encodeurs | 19 / 18 | 2 / 3 |

Le rayon des roues est 0,11 m, l'entraxe 0,40 m et les comptes par tour 531 / 594. Les conventions et limites sont celles de la plateforme actuelle. Pour un acces serie refuse, ajouter l'utilisateur au groupe `dialout` puis rouvrir sa session : `sudo usermod -aG dialout "$USER"`.

## Comparer la fluidite camera sans Arduino

```bash
.venv/bin/python diagnostic_camera.py --duree 20
```

Cette fenetre mesure les images effectivement lues par seconde, sans commander de moteur. Le diagnostic JSON est enregistre dans `donnees/diagnostic_camera/`. Le flux demande est 1280 × 720 MJPG a 15 images/s ; la resolution effective est mesuree. Le reglages sont dans `config/flux_camera.json`. Garder la camera, sa focale/focus et son montage pour comparer les deux PC.

## Apercu du modele sans mouvement

```bash
bash lancer_reel.sh --duree 120
```

L'Arduino fournit alors les vrais encodeurs, mais aucune commande de mouvement n'est appliquee. La fenetre montre le marqueur, la cible magenta, les sorties du reseau, les valeurs appliquees et les vitesses mesurees.

## Essai V2 seul

```bash
bash lancer_reel.sh --execute --vitesse 0.15 --duree 120
```

Appuyer sur **R** dans la fenetre pour demarrer. **Espace** suspend ; **Q** arrete. **F** signale un echec ; **M** signale un repositionnement et suspend. R peut lancer un nouveau depart apres une arrivee.

## Essai V2 avec compensation moteur

Arreter le premier programme puis lancer :

```bash
bash lancer_reel.sh --execute --compensation-moteur --vitesse 0.15 --duree 120
```

La compensation modifie de maniere bornee la commande souhaitee, en utilisant les modeles moteur direct et inverse. L'entree historique du reseau visuel reste constituee des vraies mesures encodeurs, pas des predictions moteur. Pour une comparaison utile, reprendre les memes departs et la meme vitesse dans les deux modes.

## Enregistrements et cible

Chaque essai enregistre dans `donnees/reel/` : images brutes JPEG, horodatages, detections, pertes/retrouvailles, sorties du modele, commandes transmises, mesures encodeurs et annotations. Les pertes d'ecriture d'images sont comptees explicitement. Ces dossiers ne sont pas suivis par Git. Copier le dossier complet d'un essai pour analyser les differences entre PC.

La capture finale utilisee pour les poids est incluse. `bash capturer_cible.sh` permet de prendre une nouvelle capture sans Arduino (S enregistre, Q quitte), mais ne modifie pas automatiquement la cible apprise. Ne pas remplacer `config/geometrie.json` seul : son empreinte doit correspondre aux poids. La resolution native est adaptee avant l'entree du modele, dont les coordonnees canoniques restent en 1280 × 720.

`manifest.json` donne les empreintes SHA-256 du paquet. `candidat_reference.json` donne la provenance et les resultats. La compensation est inactive par defaut. Les anciens modeles du depot sont conserves.
