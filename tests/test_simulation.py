
import math
import pytest

from src.robot import Robot
from src.simulation import Simulation
from src.controller import Controleur


def creer_simulation(robots, dt=0.1):
    """
    Crée une simulation de test dans une arène
    de 2.5 m x 2.5 m.
    """
    return Simulation(
        largeur=2.5,
        hauteur=2.5,
        robots=robots,
        dt=dt
    )


def test_initialisation_simulation():
    """Vérifie l'initialisation de la simulation."""

    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.5, 1.5, 0.0, 0.24)

    simulation = creer_simulation([robot1, robot2])

    assert simulation.largeur == 2.5
    assert simulation.hauteur == 2.5
    assert len(simulation.robots) == 2
    assert simulation.dt == pytest.approx(0.1)
    assert simulation.temps == pytest.approx(0.0)

    assert simulation.nb_iterations_collisions == 20
    assert simulation.tolerance_collision == pytest.approx(0.0001)


def test_avancement_temps():
    """Vérifie que le temps avance correctement."""

    robot = Robot(1.0, 1.0, 0.0, 0.08)
    simulation = creer_simulation([robot])

    for _ in range(10):
        simulation.effectuer_pas()

    assert simulation.temps == pytest.approx(1.0)


def test_deplacement_pendant_simulation():
    """Vérifie le déplacement d'un robot pendant la simulation."""

    robot = Robot(1.0, 1.0, 0.0, 0.08)

    robot.vitesse_gauche = 0.1
    robot.vitesse_droite = 0.1

    simulation = creer_simulation([robot])

    for _ in range(5):
        simulation.effectuer_pas()

    assert robot.x == pytest.approx(1.05)
    assert robot.y == pytest.approx(1.0)
    assert simulation.temps == pytest.approx(0.5)


def test_limites_arene():
    """Vérifie qu'un robot reste dans les limites de l'arène."""

    robot = Robot(-0.3, 2.8, 0.0, 0.08)
    simulation = creer_simulation([robot])

    simulation.gerer_limites(robot)

    assert robot.x == pytest.approx(robot.rayon_physique)
    assert robot.y == pytest.approx(
        simulation.hauteur - robot.rayon_physique
    )


def test_limites_automatiques():
    """Vérifie la correction des limites pendant un déplacement."""

    robot = Robot(2.44, 1.0, 0.0, 0.08)

    robot.vitesse_gauche = 0.2
    robot.vitesse_droite = 0.2

    simulation = creer_simulation([robot])

    for _ in range(5):
        simulation.effectuer_pas()

    assert robot.x == pytest.approx(
        simulation.largeur - robot.rayon_physique
    )

    assert robot.y == pytest.approx(1.0)


def test_detection_collision():
    """Vérifie la détection des collisions."""

    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.05, 1.0, 0.0, 0.24)

    simulation = creer_simulation([robot1, robot2])

    # Distance de 5 cm : collision
    assert simulation.detecter_collision(robot1, robot2) is True

    # Distance de 20 cm : pas de collision
    robot2.x = 1.20

    assert simulation.detecter_collision(robot1, robot2) is False


def test_resolution_collision():
    """Vérifie la correction du chevauchement de deux robots."""

    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.05, 1.0, 0.0, 0.24)

    simulation = creer_simulation([robot1, robot2])

    simulation.resoudre_collision(robot1, robot2)

    distance = math.hypot(
        robot2.x - robot1.x,
        robot2.y - robot1.y
    )

    distance_min = (
        robot1.rayon_physique
        + robot2.rayon_physique
    )

    assert distance == pytest.approx(distance_min, abs=1e-9)
    assert simulation.detecter_collision(robot1, robot2) is False


def test_collision_automatique():
    """Vérifie la collision de deux robots qui se rapprochent."""

    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.20, 1.0, math.pi, 0.24)

    for robot in [robot1, robot2]:
        robot.vitesse_gauche = 0.1
        robot.vitesse_droite = 0.1

    simulation = creer_simulation([robot1, robot2])

    for _ in range(10):
        simulation.effectuer_pas()

    distance = math.hypot(
        robot2.x - robot1.x,
        robot2.y - robot1.y
    )

    distance_min = (
        robot1.rayon_physique
        + robot2.rayon_physique
    )

    assert distance >= distance_min - simulation.tolerance_collision


def test_collisions_trois_robots():
    """Vérifie la correction de plusieurs collisions simultanées."""

    robots = [
        Robot(1.0, 1.0, 0.0, 0.08),
        Robot(1.06, 1.0, 0.0, 0.08),
        Robot(1.12, 1.0, 0.0, 0.08)
    ]

    simulation = creer_simulation(robots)

    simulation.effectuer_pas()

    assert (
        simulation.calculer_chevauchement_max()
        <= simulation.tolerance_collision
    )


def test_collision_deux_robots_mur():
    """Vérifie la correction d'une collision près du mur gauche."""

    robot1 = Robot(0.035, 1.0, 0.0, 0.08)
    robot2 = Robot(0.085, 1.0, 0.0, 0.24)

    simulation = creer_simulation([robot1, robot2])

    simulation.effectuer_pas()

    assert robot1.x >= robot1.rayon_physique
    assert robot2.x >= robot2.rayon_physique

    assert (
        simulation.calculer_chevauchement_max()
        <= simulation.tolerance_collision
    )


def test_collision_trois_robots_mur():
    """Vérifie la correction de trois robots près du mur gauche."""

    robots = [
        Robot(0.035, 1.0, 0.0, 0.10),
        Robot(0.095, 1.0, 0.0, 0.10),
        Robot(0.155, 1.0, 0.0, 0.10)
    ]

    simulation = creer_simulation(robots)

    # Notre expérience a montré que 20 itérations suffisent ici.
    simulation.nb_iterations_collisions = 20

    simulation.effectuer_pas()

    # Vérifier les murs
    for robot in robots:
        assert robot.x >= robot.rayon_physique
        assert robot.x <= simulation.largeur - robot.rayon_physique

    # Vérifier la tolérance
    assert (
        simulation.calculer_chevauchement_max()
        <= simulation.tolerance_collision
    )


def test_calcul_chevauchement_max():
    """Vérifie le calcul du chevauchement maximal."""

    robots = [
        Robot(1.0, 1.0, 0.0, 0.08),
        Robot(1.05, 1.0, 0.0, 0.08),
        Robot(1.20, 1.0, 0.0, 0.08)
    ]

    simulation = creer_simulation(robots)

    # Les robots 1 et 2 se chevauchent de 2 cm.
    assert simulation.calculer_chevauchement_max() == pytest.approx(
        0.02
    )


def test_chevauchement_sans_collision():
    """Vérifie que le chevauchement vaut zéro sans collision."""

    robots = [
        Robot(1.0, 1.0, 0.0, 0.08),
        Robot(1.5, 1.0, 0.0, 0.08)
    ]

    simulation = creer_simulation(robots)

    assert simulation.calculer_chevauchement_max() == 0.0


def test_simulation_20_robots():
    """Vérifie une simulation avec 20 robots immobiles."""

    robots = []

    # Groupe A
    for _ in range(10):
        robots.append(Robot(0.0, 0.0, 0.0, 0.10))

    # Groupe B
    for _ in range(10):
        robots.append(Robot(0.0, 0.0, 0.0, 0.15))

    # Placement sur une grille de 4 lignes et 5 colonnes
    for i, robot in enumerate(robots):
        colonne = i % 5
        ligne = i // 5

        robot.x = 0.35 + colonne * 0.45
        robot.y = 0.40 + ligne * 0.55

    simulation = creer_simulation(robots)
    simulation.nb_iterations_collisions = 20

    positions_initiales = [
        (robot.x, robot.y) for robot in robots
    ]

    for _ in range(10):
        simulation.effectuer_pas()

    positions_finales = [
        (robot.x, robot.y) for robot in robots
    ]

    assert len(simulation.robots) == 20
    assert simulation.temps == pytest.approx(1.0)
    assert positions_initiales == positions_finales
    assert simulation.calculer_chevauchement_max() == 0.0

    assert sum(r.rayon_virtuel == 0.10 for r in robots) == 10
    assert sum(r.rayon_virtuel == 0.15 for r in robots) == 10

def test_direction_lumiere():
    """ 
    Vérifie la direction de la lumière centrale depuis 4 positions différentes.
    """
    robot = Robot(0.25, 1.25, 0.0, 0.10)
    simulation = creer_simulation([robot])
    
    # Lumière à droite.
    assert simulation.calculer_direction_lumiere(robot) == pytest.approx(0.0)
    
    # Lumière à gauche.
    robot.x = 2.25
    robot.y = 1.25
    
    assert simulation.calculer_direction_lumiere(robot) == pytest.approx(math.pi)
    
    # Lumière en haut.
    robot.x = 1.25
    robot.y = 0.25
    
    assert simulation.calculer_direction_lumiere(robot) == pytest.approx(math.pi / 2)
    
    # Lumière en bas.
    robot.x = 1.25
    robot.y = 2.25
    
    assert simulation.calculer_direction_lumiere(robot) == pytest.approx(-math.pi / 2)
    



def test_distance_lumiere():
    """ 
    Vérifie le calcul de la distance entre un robot et la lumière centrale.
    """
    robot = Robot(0.25, 1.25, 0.0, 0.10)
    simulation = creer_simulation([robot])
    
    # Cas 1 : robot à 1m de la lumière.
    assert simulation.calculer_distance_lumiere(robot) == pytest.approx(1.0)
    
    # Cas 2 : robot exactement au centre.
    robot.x = 1.25
    robot.y = 1.25
    
    assert simulation.calculer_distance_lumiere(robot) == pytest.approx(0.0)
    
    # Cas 3 : robot en diagonale.
    robot.x = 0.25
    robot.y = 0.25
    assert simulation.calculer_distance_lumiere(robot) == pytest.approx(math.sqrt(2))
    

def test_distance_robots():
    """ 
    Vérifie le calcul de la distance entre 2 robots
    """
    robot1 = Robot(0.5, 1.0, 0.0, 0.10)
    robot2 = Robot(0.8, 1.4, 0.0, 0.15)
    simulation = creer_simulation([robot1, robot2])
    
    # Cas 1 : distance en diagonale.
    assert simulation.calculer_distance_robots(robot1, robot2) == pytest.approx(0.5)
    
    # Cas 2 : robots au même endroit.
    robot2.x = 0.5
    robot2.y = 1.0
    
    assert simulation.calculer_distance_robots(robot1, robot2) == pytest.approx(0.0)
    
    # Cas 3 : distance horizontale.
    robot2.x = 1.5
    robot2.y = 1.0
    
    assert simulation.calculer_distance_robots(robot1, robot2) == pytest.approx(1.0)


def test_detecter_voisins():
    """ 
    Vérifie que seuls les robots situés dans la zone de détection sont retournés.
    """
    robot_a = Robot(0.5, 0.5, 0.0, 0.10)
    robot_b = Robot(0.7, 0.5, 0.0, 0.10)
    robot_c = Robot(0.5, 0.9, 0.0, 0.15)
    robot_d = Robot(1.3, 0.5, 0.0, 0.15)
    simulation = creer_simulation([robot_a, robot_b, robot_c, robot_d])
    
    voisins = simulation.detecter_voisins(robot_a, 0.5)
    
    # Les deux robots proches sont détectés.
    assert robot_b in voisins
    assert robot_c in voisins
    
    # Le robot éloigné n'est pas détecté.
    assert robot_d not in voisins
    
    # Un robot ne se détecte pas lui-même.
    assert robot_a not in voisins
    
    # Exactement 2 voisins.
    assert len(voisins) == 2

def test_chevauchement_virtuel():
    """ 
    Vérifie que le chevauchement virtuel dépend du rayon du robot qui effectue l'observation.
    """
    
    robot_a = Robot(0.5, 0.5, 0.0, 0.10)
    robot_b = Robot(0.68, 0.5, 0.0, 0.15)

    simulation = creer_simulation([robot_a, robot_b])
    
    # Cas 1 : du point de vue du robot A.
    chevauchement_a = simulation.calculer_chevauchement_virtuel(robot_a, robot_b)
    
    assert chevauchement_a == pytest.approx(0.02)
    
    # Cas 2 : du point de vue du robot B.
    chevauchement_b = simulation.calculer_chevauchement_virtuel(robot_b, robot_a)
    
    assert chevauchement_b == pytest.approx(0.12)
    
    # Cas 3 : aucun chevauchement virtuel
    robot_b.x = 1.0
    
    assert simulation.calculer_chevauchement_virtuel(robot_a, robot_b) == pytest.approx(0.0)
    
def test_direction_repulsion():
    """ 
    Vérifie que le vecteur de répulsion pointe dans la direction opposée du voisin
    """
    robot_a = Robot(0.5, 0.5, 0.0, 0.10)
    robot_b = Robot(0.8, 0.5, 0.0, 0.15)

    simulation = creer_simulation([robot_a, robot_b])
    
    # Cas 1 : voisin à droite -> répulsion à gauche.
    ux, uy = simulation.calculer_direction_repulsion(robot_a, robot_b)
    
    assert ux == pytest.approx(-1.0)
    assert uy == pytest.approx(0.0)
    
    # Cas 2 : voisin à gauche -> répulsion à droite.
    robot_b.x = 0.2
    ux, uy = simulation.calculer_direction_repulsion(robot_a, robot_b)
    
    assert ux == pytest.approx(1.0)
    assert uy == pytest.approx(0.0)
    
    # Cas 3 : voisin au-dessus -> répulsion vers le bas.
    robot_b.x = 0.5
    robot_b.y = 0.8
    ux, uy = simulation.calculer_direction_repulsion(robot_a, robot_b)
    
    assert ux == pytest.approx(0.0)
    assert uy == pytest.approx(-1.0)
    
    # Cas 4 : robot exactement au même endroit.
    robot_b.x = 0.5
    robot_b.y = 0.5
    ux, uy = simulation.calculer_direction_repulsion(robot_a, robot_b)
    
    assert ux == pytest.approx(0.0)
    assert uy == pytest.approx(0.0)

def test_repulsion_totale():
    """ 
    Vérifie que les contributions de répulsion de plusieurs voisins s'additionnent.
    """
    robot_a = Robot(1.0, 1.0, 0.0, 0.10)
    robot_b = Robot(1.15, 1.0, 0.0, 0.15)
    robot_c = Robot(1.0, 1.15, 0.0, 0.15)

    simulation = creer_simulation([robot_a, robot_b, robot_c])
    
    # Cas 1 : deux voisins exercent une répulsion.
    rx, ry = simulation.calculer_repulsion_totale(robot_a)
    
    assert rx == pytest.approx(-0.05)
    assert ry == pytest.approx(-0.05)
    
    # Cas 2 : les voisins sont trop éloignés.
    robot_b.x = 2.0
    robot_c.y = 2.0
    rx, ry = simulation.calculer_repulsion_totale(robot_a)
    
    assert rx == pytest.approx(0.0)
    assert ry == pytest.approx(0.0)
    

def test_effectuer_pas_avec_controleur(monkeypatch):
    """ 
    Vérifie que la simulation utilise le contrôleur pour mettre à jour les vitesses et déplacer un robot.
    """
    # Créer un robot initialement immobile.
    robot = Robot(1.0, 1.0, 0.0, 0.10)

    # Créer la simulation et le contrôleur.
    simulation = Simulation(2.5, 2.5, [robot], 0.1)
    controleur = Controleur(simulation)

    # Associer le contrôleur à la simulation.
    simulation.controleur = controleur

    # Imposer des vitesses identiques aux deux roues.
    monkeypatch.setattr(controleur, "calculer_vitesses_roues", lambda robot: (0.05, 0.05))
    
    # Effectuer un pas de simulation.
    simulation.effectuer_pas()
    
    assert robot.vitesse_gauche == pytest.approx(0.05)
    assert robot.vitesse_droite == pytest.approx(0.05)
    
    assert robot.x == pytest.approx(1.005)
    assert robot.y == pytest.approx(1.0)
    
    assert robot.theta == pytest.approx(0.0)
    
    assert simulation.temps == pytest.approx(0.1)

def test_calculer_distance_centre():
    """ 
    Vérifie que la distance entre un robot et le centre de l'arène est correctement calculée.
    """
    
    # Créer un robot situé à 0.5 m du centre.
    robot = Robot(1.55, 1.65, 0.0, 0.10)
    
    # Créer une simulation de 2.5m sur 2.5m.
    simulation = Simulation(2.5, 2.5, [robot], 0.1)
    
    # Calculer la distance du robot au centre.
    distance = simulation.calculer_distance_centre(robot)
    
    # Vérifier que la distance obtenue est de 0.5m.
    assert distance == pytest.approx(0.5)

    
def test_calculer_distance_moyenne_groupe() :
    """
    Vérifir le calcul de la distance moyenne au centre pour des robots appartenant à différents groupes.
    """
    # Créer trois robots ayant le même rayon virtuel.
    robot1 = Robot(1.45, 1.25, 0.0, 0.10, groupe=1)
    robot2 = Robot(1.65, 1.25, 0.0, 0.10, groupe=1)
    robot3 = Robot(1.85, 1.25, 0.0, 0.10, groupe=2)

    # Créer la simulation.
    simulation = Simulation(2.5,2.5,[robot1, robot2, robot3], 0.1)
    
    # Calculer les distances moyennes des deux groupes.
    distance_g1 = simulation.calculer_distance_moyenne_groupe(1)
    distance_g2 = simulation.calculer_distance_moyenne_groupe(2)
    
    assert math.isclose(distance_g1, 0.30)
    assert math.isclose(distance_g2, 0.60)


def test_calculer_distance_moyenne_groupe_cas_particuliers():
    """
    Vérifie que la distance moyenne au centre est correctementcalculée pour chaque groupe, y compris un groupe inexistant.
    """
    
    # Créer deux robots du groupe 1.
    robot1 = Robot(1.25, 1.25, 0.0, 0.10, groupe=1)
    robot2 = Robot(1.55, 1.65, 0.0, 0.10, groupe=1)

    # Créer un robot du groupe 2.
    robot3 = Robot(1.25, 1.65, 0.0, 0.15, groupe=2)

    # Créer la simulation.
    simulation = Simulation(2.5, 2.5, [robot1, robot2, robot3], 0.1)

    # Calculer les distances moyennes des groupes.
    distance_g1 = simulation.calculer_distance_moyenne_groupe(1)
    distance_g2 = simulation.calculer_distance_moyenne_groupe(2)

    assert distance_g1 == pytest.approx(0.25)
    assert distance_g2 == pytest.approx(0.40)

    # Vérifier le cas d'un groupe inexistant.
    distance_absente = simulation.calculer_distance_moyenne_groupe(3)

    assert distance_absente == pytest.approx(0.0)


def test_initialisation_simulation_parametres_personnalises():
    """ 
    Vérifie que la simulation utilise les paramètres de collision transmis lors de sa création.
    """
    
    robot = Robot(1.0, 1.0, 0.0, 0.10)
    
    simulation = Simulation(2.5, 2.5, [robot], 0.1, nb_iterations_collisions=30, tolerance_collision=0.00001)
    
    assert simulation.nb_iterations_collisions == 30
    assert simulation.tolerance_collision == pytest.approx(0.00001)
    
    assert simulation.largeur == pytest.approx(2.5)
    assert simulation.hauteur == pytest.approx(2.5)
    assert simulation.dt == pytest.approx(0.1)
    assert len(simulation.robots) == 1

def test_franchissement_frontieres_periodiques() :
    """
    Vérifie qu'un robot franchissant une frontière réapparaît du côté opposé de l'arène.
    """
    
    robot = Robot(1.25, 1.25, 0.0, 0.10)
    simulation = Simulation(2.5, 2.5, [robot], 0.1, mode_limites="periodique")
    
    # Franchissement de la frontière droite.
    robot.x = 2.60
    simulation.gerer_limites(robot)
    
    assert math.isclose(robot.x, 0.10)
    assert math.isclose(robot.y, 1.25)
    
    # Franchissement de la frontière gauche.
    robot.x = -0.10
    simulation.gerer_limites(robot)
    
    assert math.isclose(robot.x, 2.40)
    assert math.isclose(robot.y, 1.25)
    
    # Franchissement de la frontière supérieure.
    robot.x = 1.25
    robot.y = 2.60
    simulation.gerer_limites(robot)
    
    assert math.isclose(robot.x, 1.25)
    assert math.isclose(robot.y, 0.10)
    
    # Franchissement de la frontière inférieure.
    robot.y = -0.10
    simulation.gerer_limites(robot)
    
    assert math.isclose(robot.x, 1.25)
    assert math.isclose(robot.y, 2.40)


def test_franchissement_coins_periodiques():
    """
    Vérifie le franchissement simultané de deux frontières ainsi que la conservation de l'orientation et des vitesses.
    """
    robot = Robot(2.60, 2.60, math.pi / 4, 0.10)
    
    robot.vitesse_gauche = 0.05
    robot.vitesse_droite = 0.08

    simulation = Simulation( 2.5, 2.5, [robot], 0.1, mode_limites="periodique" )

    # Franchissement du coin supérieur droit.
    simulation.gerer_limites(robot)

    assert math.isclose(robot.x, 0.10)
    assert math.isclose(robot.y, 0.10)

    # Franchissement du coin inférieur gauche.
    robot.x = -0.10
    robot.y = -0.10

    simulation.gerer_limites(robot)

    assert math.isclose(robot.x, 2.40)
    assert math.isclose(robot.y, 2.40)

    # Vérifier la conservation de l'orientation.
    assert math.isclose(robot.theta, math.pi / 4)

    # Vérifier la conservation des vitesses des roues.
    assert math.isclose(robot.vitesse_gauche, 0.05)
    assert math.isclose(robot.vitesse_droite, 0.08)


def test_deplacements_relatifs_periodiques():
    """
    Vérifie les déplacements relatifs et les distances entre deux robots en mode périodique.
    """
    robot1 = Robot(0.10, 1.25, 0.0, 0.10)
    robot2 = Robot(2.40, 1.25, 0.0, 0.15)

    simulation = Simulation(2.5, 2.5, [robot1, robot2], 0.1, mode_limites="periodique")

    # Vérifier le déplacement horizontal.
    dx, dy = simulation.calculer_deplacement_relatif(robot1, robot2)

    assert math.isclose(dx, -0.20)
    assert math.isclose(dy, 0.0)

    # Vérifier la distance entre les robots.
    assert math.isclose(simulation.calculer_distance_robots(robot1, robot2), 0.20)

    # Vérifier le déplacement dans le sens inverse.
    dx, dy = simulation.calculer_deplacement_relatif(robot2, robot1)

    assert math.isclose(dx, 0.20)
    assert math.isclose(dy, 0.0)

    # Placer les robots dans deux coins opposés.
    robot1.x = 0.10
    robot1.y = 0.10

    robot2.x = 2.40
    robot2.y = 2.40

    # Vérifier le déplacement sur les deux axes.
    dx, dy = simulation.calculer_deplacement_relatif(robot1, robot2)

    assert math.isclose(dx, -0.20)
    assert math.isclose(dy, -0.20)

    # Vérifier la distance diagonale.
    assert math.isclose(simulation.calculer_distance_robots(robot1, robot2), math.sqrt(0.20**2 + 0.20**2))

    # Vérifier que le mode fermé fonctionne toujours.
    simulation.mode_limites = "ferme"

    dx, dy = simulation.calculer_deplacement_relatif(robot1, robot2)

    assert math.isclose(dx, 2.30)
    assert math.isclose(dy, 2.30)


def test_detection_voisins_periodiques():
    """
    Vérifie qu'un robot peut détecter un voisin situé de l'autre côté d'une frontière périodique.
    """
    robot1 = Robot(0.10, 1.25, 0.0, 0.10)
    robot2 = Robot(2.40, 1.25, 0.0, 0.15)
    robot3 = Robot(1.25, 1.25, 0.0, 0.10)

    simulation = Simulation(2.5, 2.5, [robot1, robot2, robot3], 0.1, mode_limites="periodique")

    # Détecter les voisins dans un rayon de 0,30 m.
    voisins = simulation.detecter_voisins(robot1, 0.30)

    # Vérifier que le robot 2 est détecté.
    assert robot2 in voisins

    # Vérifier que le robot 3 est trop éloigné.
    assert robot3 not in voisins

    # Vérifier que le robot ne se détecte pas lui-même.
    assert robot1 not in voisins

    # Vérifier qu'un seul voisin est détecté.
    assert len(voisins) == 1

    # Vérifier que la détection fonctionne dans les deux sens.
    voisins_robot2 = simulation.detecter_voisins(robot2, 0.30)

    assert robot1 in voisins_robot2

    # Vérifier le comportement en mode fermé.
    simulation.mode_limites = "ferme"

    voisins = simulation.detecter_voisins(robot1, 0.30)

    assert len(voisins) == 0


def test_repulsion_periodique():
    """
    Vérifie la direction et l'intensité de la répulsion entre deux robots séparés par une frontière périodique.
    """
    robot1 = Robot(0.10, 1.25, 0.0, 0.15)
    robot2 = Robot(2.40, 1.25, 0.0, 0.15)

    simulation = Simulation(2.5, 2.5, [robot1, robot2], 0.1, mode_limites="periodique")

    # Vérifier le chevauchement virtuel.
    chevauchement = simulation.calculer_chevauchement_virtuel(robot1, robot2)

    assert math.isclose(chevauchement, 0.10)
    
    # Vérifier la direction de répulsion du robot 1.
    ux, uy = simulation.calculer_direction_repulsion(robot1, robot2)

    assert math.isclose(ux, 1.0)
    assert math.isclose(uy, 0.0)

    # Vérifier la répulsion totale du robot 1.
    rx, ry = simulation.calculer_repulsion_totale(robot1)

    assert math.isclose(rx, 0.10)
    assert math.isclose(ry, 0.0)

    # Vérifier la répulsion totale du robot 2.
    rx, ry = simulation.calculer_repulsion_totale(robot2)

    assert math.isclose(rx, -0.10)
    assert math.isclose(ry, 0.0)

    # Vérifier le comportement en mode fermé.
    simulation.mode_limites = "ferme"

    rx, ry = simulation.calculer_repulsion_totale(robot1)

    assert math.isclose(rx, 0.0)
    assert math.isclose(ry, 0.0)


def test_collision_periodique():
    """
    Vérifie la détection et la résolution d'une collision physique à travers une frontière périodique.
    """
    robot1 = Robot(0.02, 1.25, 0.0, 0.15)
    robot2 = Robot(2.48, 1.25, 0.0, 0.15)

    simulation = Simulation(2.5, 2.5, [robot1, robot2], 0.1, mode_limites="periodique")

    # Vérifier la distance initiale entre les robots.
    assert math.isclose(simulation.calculer_distance_robots(robot1, robot2), 0.04)

    # Vérifier que la collision est détectée.
    assert simulation.detecter_collision(robot1, robot2)

    # Vérifier le chevauchement physique maximal.
    assert math.isclose(simulation.calculer_chevauchement_max(), 0.03)

    # Résoudre la collision.
    simulation.resoudre_collision(robot1, robot2)

    # Vérifier les nouvelles positions.
    assert math.isclose(robot1.x, 0.035)
    assert math.isclose(robot2.x, 2.465)

    # Vérifier que les positions verticales sont conservées.
    assert math.isclose(robot1.y, 1.25)
    assert math.isclose(robot2.y, 1.25)

    # Vérifier la distance finale entre les robots.
    assert math.isclose(simulation.calculer_distance_robots(robot1, robot2), 0.07)

    # Vérifier la disparition du chevauchement physique.
    assert simulation.calculer_chevauchement_max() <= 1e-9

    # Replacer les robots dans leur position initiale.
    robot1.x = 0.02
    robot2.x = 2.48

    # Vérifier l'absence de collision en mode fermé.
    simulation.mode_limites = "ferme"

    assert not simulation.detecter_collision(robot1, robot2)


def test_perception_lumiere_periodique():
    """
    Vérifie la direction et la distance vers une source lumineuse située de l'autre côté d'une frontière périodique.
    """
    robot = Robot(0.10, 1.25, 0.0, 0.15)

    simulation = Simulation(2.5, 2.5, [robot], 0.1, mode_limites="periodique")

    # Déplacer la source lumineuse près de la frontière droite.
    simulation.lumiere_x = 2.40
    simulation.lumiere_y = 1.25

    # Vérifier la distance périodique vers la lumière.
    distance = simulation.calculer_distance_lumiere(robot)

    assert math.isclose(distance, 0.20)

    # Vérifier la direction périodique vers la lumière.
    direction = simulation.calculer_direction_lumiere(robot)

    assert math.isclose(abs(direction), math.pi)

    # Passer en mode fermé.
    simulation.mode_limites = "ferme"

    # Vérifier la distance directe vers la lumière.
    distance = simulation.calculer_distance_lumiere(robot)

    assert math.isclose(distance, 2.30)

    # Vérifier la direction directe vers la lumière.
    direction = simulation.calculer_direction_lumiere(robot)

    assert math.isclose(direction, 0.0)


def test_distance_centre_periodique():
    """
    Vérifie le calcul de la distance au centre de l'arène en mode périodique et son indépendance vis-à-vis de la position de la source lumineuse.
    """
    robot = Robot(1.55, 1.65, 0.0, 0.15)

    simulation = Simulation(2.5, 2.5, [robot], 0.1, mode_limites="periodique")

    # Vérifier la distance au centre en mode périodique.
    assert math.isclose(simulation.calculer_distance_centre(robot), 0.50)

    # Déplacer la source lumineuse.
    simulation.lumiere_x = 2.20
    simulation.lumiere_y = 2.25

    # Vérifier que la distance au centre reste identique.
    assert math.isclose(simulation.calculer_distance_centre(robot), 0.50)

    # Placer temporairement le robot hors de l'arène.
    robot.x = 4.05

    # Vérifier que la géométrie périodique est respectée.
    assert math.isclose(simulation.calculer_distance_centre(robot), 0.50)

    # Replacer le robot dans l'arène.
    robot.x = 1.55

    # Vérifier le comportement en mode fermé.
    simulation.mode_limites = "ferme"

    assert math.isclose(simulation.calculer_distance_centre(robot), 0.50)


def test_effectuer_pas_periodique():
    """
    Vérifie qu'un robot franchit correctement une frontièrepériodique lors d'un pas complet de simulation.
    """
    robot = Robot(2.49, 1.25, 0.0, 0.15)

    simulation = Simulation(2.5, 2.5, [robot], 0.1, mode_limites="periodique")

    # Donner une vitesse linéaire au robot.
    robot.vitesse_gauche = 0.20
    robot.vitesse_droite = 0.20

    # Effectuer un pas complet de simulation.
    simulation.effectuer_pas()

    # Vérifier la réapparition du robot.
    assert math.isclose(robot.x, 0.01)

    # Vérifier la conservation de la position verticale.
    assert math.isclose(robot.y, 1.25)

    # Vérifier la conservation de l'orientation.
    assert math.isclose(robot.theta, 0.0)

    # Vérifier la conservation des vitesses.
    assert math.isclose(robot.vitesse_gauche, 0.20)
    assert math.isclose(robot.vitesse_droite, 0.20)

    # Vérifier l'avancement du temps de simulation.
    assert math.isclose(simulation.temps, 0.1)


def test_effectuer_pas_collision_periodique():
    """
    Vérifie qu'une collision physique à travers une
    frontière périodique est automatiquement résolue
    lors d'un pas complet de simulation.
    """
    robot1 = Robot(0.05, 1.25, math.pi, 0.15)
    robot2 = Robot(2.45, 1.25, 0.0, 0.15)

    simulation = Simulation(2.5, 2.5, [robot1, robot2], 0.1, mode_limites="periodique")

    # Donner une vitesse aux deux robots.
    robot1.vitesse_gauche = 0.20
    robot1.vitesse_droite = 0.20

    robot2.vitesse_gauche = 0.20
    robot2.vitesse_droite = 0.20

    # Vérifier l'absence de collision initiale.
    assert not simulation.detecter_collision(robot1, robot2)

    # Effectuer un pas complet de simulation.
    simulation.effectuer_pas()

    # Vérifier les positions après résolution.
    assert math.isclose(robot1.x, 0.035)
    assert math.isclose(robot2.x, 2.465)

    # Vérifier les positions verticales.
    assert math.isclose(robot1.y, 1.25)
    assert math.isclose(robot2.y, 1.25)

    # Vérifier la distance physique finale.
    assert math.isclose(simulation.calculer_distance_robots(robot1, robot2), 0.07)

    # Vérifier la disparition du chevauchement.
    assert simulation.calculer_chevauchement_max() <= 1e-9

    # Vérifier l'avancement du temps.
    assert math.isclose(simulation.temps, 0.1)


def test_deplacement_periodique_arene_rectangulaire():
    """
    Vérifie que le calcul du déplacement périodique utilise la largeur pour l'axe X et la hauteur pour l'axe Y dans une arène rectangulaire.
    """
    robot1 = Robot(0.1, 0.1, 0.0, 0.08)
    robot2 = Robot(3.9, 1.9, 0.0, 0.08)

    sim = Simulation(4.0, 2.0, [robot1, robot2], 0.1, mode_limites="periodique")

    # Vérifier le déplacement relatif minimal.
    dx, dy = sim.calculer_deplacement_relatif(robot1, robot2)

    assert (dx, dy) == pytest.approx((-0.2, -0.2))

    # Vérifier la distance minimale entre les robots.
    distance = sim.calculer_distance_robots(robot1, robot2)

    assert distance == pytest.approx(math.sqrt(0.08))