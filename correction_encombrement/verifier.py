"""Encombrement corrige ; ne modifie ni la cible ni les poids retenus."""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))


def configuration():
    c = json.loads((ROOT / 'config/geometrie.json').read_text())
    front = c['camera_devant_essieu_m'] + .25
    c['centre_chassis_x_m'] = front - c['longueur_chassis_m'] / 2
    c['hypotheses_construction'] = 'Chassis 60 cm ; bord avant 25 cm devant camera ; camera centree lateralement, 24 cm devant essieu. Masse et inertie conservees, non reestimees.'
    return c


def analyse(c):
    front = c['centre_chassis_x_m'] + c['longueur_chassis_m'] / 2
    rear = c['centre_chassis_x_m'] - c['longueur_chassis_m'] / 2
    half_width = c['largeur_chassis_m'] / 2
    distance = c['pose_cible_essieu_xy_yaw'][0] - c['marqueur_xyz'][0]
    radius = math.hypot(front, half_width)
    return dict(
        bord_avant_depuis_essieu_m=front,
        bord_arriere_depuis_essieu_m=rear,
        centre_chassis_depuis_essieu_m=c['centre_chassis_x_m'],
        distance_essieu_plan_marqueur_cible_m=distance,
        marge_frontale_cible_si_obstacle_plan_marqueur_m=distance-front,
        rayon_coin_avant_m=radius,
        recul_cible_necessaire_pour_rotation_si_obstacle_plan_m=max(0, radius-distance),
        angle_encombrement_maximal_deg=math.degrees(math.atan2(half_width, front)),
        hypothese='Projection horizontale rectangulaire. Le plan du marqueur est une reference, pas une geometrie obstacle mesuree.',
        entrainement='Poids existants inchanges ; aucune prise en compte de cet encombrement dans leurs resultats precedents.',
    )


if __name__ == '__main__':
    from construire_monde import build
    c = configuration()
    result = analyse(c)
    (HERE / 'geometrie_corrigee.json').write_text(json.dumps(c, indent=2) + '\n')
    (HERE / 'encombrement.json').write_text(json.dumps(result, indent=2) + '\n')
    build(c, HERE / 'plateforme.world')
    print(json.dumps(result, indent=2))
