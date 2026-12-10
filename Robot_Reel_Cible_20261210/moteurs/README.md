# Identification et compensation moteur, separees du modele visuel

Le reseau visuel produit une **vitesse souhaitee** `(v,omega)` et garde comme contexte les vraies mesures encodeurs. Ce dossier ne remplace pas ces mesures par une prediction.

1. `direct.npz` apprend la reponse : deux vitesses roues passees, commande courante, commande precedente, duree → vitesses roues mesurees sur le prochain intervalle.
2. `inverse.npz` apprend : deux vitesses roues passees, vitesses souhaitees, commande precedente, duree → commande a envoyer.

Ce sont des regressions dynamiques ARX ridge distinctes, choisies sur validation temporelle. Les 530 exemples sont reconstruits a partir des messages **M reellement transmis** et des increments **ENC** du firmware. La commande d'entree est la moyenne ponderee pendant chaque intervalle encodeur ; le delai USB residuel n'est pas identifie. Les blocs train/validation/test sont chronologiques avec purge de 1 s ; ils proviennent d'une seule session, avec interventions manuelles anciennes non annotees.

En test : modele direct RMSE roues 0,0083 et 0,0122 m/s, contre 0,0167 et 0,0191 pour la persistance. L'inverse a une erreur de reconstruction des commandes de 0,0154 et 0,0151 m/s. Ce dernier chiffre n'est pas une erreur de suivi apres compensation : les journaux ne contiennent pas la reponse physique aux nouvelles commandes calculees par l'inverse.

La compensation est optionnelle (`--compensation-moteur`) et **inactive par defaut**. Elle conserve le STOP nul, v entre 0 et 0,15 m/s, omega entre -0,25 et +0,25 rad/s, et limite la correction a 0,03 m/s et 0,05 rad/s. Hors du domaine observe elle conserve la demande originale. Les sorties, predictions moteur et mesures reelles sont journalisees separement.

L'inverse fournit une proposition initiale. Le modele direct compare ensuite cette proposition, la demande originale et une grille bornee de corrections ; il choisit la commande dont la reponse predite approche le mieux les vitesses demandees, avec penalisation de la correction. Sur 91 demandes reservees, cette simulation du modele moteur donne des RMSE de 0,0034 et 0,0020 m/s, contre 0,0087 et 0,0078 sans compensation. Il s'agit de predictions du modele direct, pas de nouvelles mesures physiques : cette comparaison ne demontre pas encore un meilleur suivi sur le robot.

Convention : les messages serie utilisent `omega_wire=-omega_modele` ; les roues firmware sont G=v-L*omega_wire/2 et D=v+L*omega_wire/2. Le modele travaille dans ces deux canaux roues puis reconvertit en convention visuelle. Le PI Arduino existant continue de reguler les roues.

Les deux regressions sont entrainees hors ligne par `entrainer.py`. Elles ne garantissent pas que les encodeurs atteindront exactement chaque demande ; la compensation doit encore etre comparee sur des essais physiques distincts. Aucun moteur n'est lance par ces scripts.
