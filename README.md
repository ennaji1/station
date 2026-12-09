# Modèle Bézier — cible et montage actualisés

Version séparée de `Apprentissage_Bezier_Camera_20261209`. Les poids antérieurs restent conservés.

La cible est la capture du 9 décembre à 17:50 UTC. Les quatre coins proviennent de 15 images stables. La calibration intrinsèque K et la distorsion restent celles du damier du 9 décembre. Le montage est ajusté conjointement sur cette cible et 14 vues précédentes ; erreur moyenne 0,87 pixel. Les paramètres extrinsèques obtenus sont des estimations, pas de nouvelles mesures mécaniques.

## Entrées et commande

- Huit coordonnées des coins, rectifiées dans la caméra canonique, centrées sur les quatre coins de la cible.
- Dix couples `v, omega` **mesurés par les encodeurs**, pas les commandes précédentes.
- Prédiction toutes les 0,2 seconde ; renouvellement série à 20 Hz dans un fil indépendant.
- Sorties du réseau : `v` et `omega`. La convention Arduino est `v_wire=v`, `omega_wire=-omega`.
- Aucun PnP dans la commande neuronale réelle. PnP est utilisé hors ligne pour l'ajustement et certaines étiquettes du professeur.

L'option `--vitesse 0.15` conserve l'amplitude des sorties du modèle. Une valeur plus petite multiplie ensemble `v` et `omega` pour conserver leur rapport.

## Apprentissage

`donnees/professeur_tangentes` contient les trajectoires analytiques : Bézier quartique avec tangentes de départ et d'arrivée imposées, puis segment final droit. Ce sont des projections numériques avec K ; les images Gazebo se trouvent dans des jeux distincts. Les départs sont appariés par symétrie physique, X de 0,75 à 3 m et Y de −1,5 à +1,5 m.

Le MLP a la structure 28 → 128 → 128 → 64 → 2. La séparation de validation conserve chaque paire de départ dans le même ensemble. `modeles/corrige` ajoute l'imitation des états visités par la politique et un résiduel neuronal. Le professeur peut utiliser la pose géométrique ; le réseau reçoit uniquement les coins et les encodeurs.

La phase terminale est étudiée dans `src/profil_terminal.py`, `preparer_terminal.py` et `donnees/terminal/sources.json`. Les labels visuels réels sont calculés par IBVS, avec profondeur estimée par PnP ; ils ne sont pas des commandes expertes mesurées. Ce petit ensemble réel sert à l'ajustement, et ne constitue pas une validation matérielle indépendante. Le profil terminal n'est jamais appelé par le programme de commande réelle : ses valeurs doivent être apprises par le réseau.

## Résultats intermédiaires

| Version | Jeu numérique | Tous les départs | Admissibles au professeur |
|---|---|---:|---:|
| Imitation initiale actualisée | seed 2917 | 32/120 | 32/60 |
| Corrigée + résiduel | même seed 2917 | 62/120 | 58/60 |
| Corrigée + résiduel | seed indépendant 4917 | 113/200 | 111/116 |

La couverture de toute la zone reste limitée. Les départs sans courbe admissible sont comptés parmi les échecs dans la colonne « tous les départs ».

Sur le premier essai matériel corrigé, le robot a avancé sans perdre le marqueur, jusqu'à environ 15 pixels d'erreur, puis a fini vers 22 pixels avec des commandes trop petites ; l'arrivée à 8 pixels n'a pas été validée. Les mesures sont dans `donnees/reel/20261209T180105_212377Z`.

Les essais Gazebo utilisent des pas de physique suivis d'une attente d'image fraîche ; ils vérifient le suivi sur images rendues, pas les performances en temps réel.

## Exécution

Préciser le candidat à comparer, par exemple sans moteurs :

```bash
bash lancer_reel.sh --modele modeles/corrige/modele.npz --duree 60
```

Pour commander le robot surveillé :

```bash
bash lancer_reel.sh --modele modeles/corrige/modele.npz --execute --vitesse 0.15 --duree 30
```

Q ferme l'essai. `mesures.jsonl` contient les coins, prédictions, commandes et historiques encodeurs ; `serie.jsonl` contient les échanges Arduino.

## Alignement plus tôt — version demandée ensuite

Le professeur actif privilégie désormais un segment final rectiligne de 50 cm. Pour un départ trop proche ou une courbe non visible, il cherche successivement des longueurs plus petites jusqu’à 15 cm. Parmi les 600 épisodes générés, 408 utilisent les 50 cm complets ; les autres gardent un segment adapté au départ. Les courbes ont une tangente finale parallèle à la normale de station et une courbure finale nulle.

Les jeux sont `donnees/professeur_alignement_long` et `donnees/agrege_alignement_long` ; les nouveaux poids sont séparés dans `modeles/alignement_long`. `donnees/comparaison_alignement/reference_15cm_50cm.png` compare les références des deux professeurs, pas les trajectoires réelles du réseau.

### Départs manuels

L’option `--depart-manuel` affiche les prédictions à l’arrêt. R démarre un épisode ; Espace le met en pause avant de déplacer le robot ; Q quitte. Chaque départ, pause et arrivée est marqué dans le journal. L’arrivée détectée met en pause au lieu de fermer la fenêtre.

## Candidat actuel : alignement_long_v2

Le fichier `selection.json` designe ce candidat pour les prochains essais. Sur la comparaison seed 2917 : 57/60 arrivees admissibles (60/120 tous departs). A l'entree de la zone de 50 cm : angle median 3,36 degres contre 16,47 auparavant ; decalage lateral median 2,85 cm contre 7,05 cm. Les statistiques d'entree comptent les episodes ayant atteint cette zone ; elles ne remplacent pas le taux d'arrivee.

Sur le test numerique independant seed 7917 : 92/97 departs admissibles, 100/200 tous departs, 50 reussites de chaque cote. L'ensemble des departs de la zone n'est donc pas couvert.

Pour tester explicitement ce candidat, apres fermeture de l'ancienne fenetre :

```bash
bash lancer_reel.sh --modele modeles/alignement_long_v2/modele.npz --execute --depart-manuel --vitesse 0.15 --duree 30
```

Le journal et le nom de version affiche distinguent chaque ensemble de poids. Les versions anterieures restent accessibles par leur chemin explicite.
# station
# station
# station
# station
