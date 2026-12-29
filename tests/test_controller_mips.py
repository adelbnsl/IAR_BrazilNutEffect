import pytest

from src.config import Parametres, ParametresMIPS, appliquer_surcharges
from src.controller import ControleurMIPS
from src.robot import Robot
from src.simulation import Simulation


def creer(robots, **parametres):
    """Crée une simulation avec un contrôleur MIPS."""
    simulation = Simulation(2.5, 2.5, robots, 0.1)

    controleur = ControleurMIPS(simulation, ParametresMIPS(**parametres))

    simulation.controleur = controleur

    return simulation, controleur


def test_reorientation_collision_desactivee():
    """Une collision ne déclenche pas de rotation si l'option est désactivée."""

    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.05, 1.0, 0.0, 0.08)

    simulation, controleur = creer([robot1, robot2], reorientation_collision=False)

    controleur.gerer_collisions({robot1, robot2})

    assert not controleur.recuperer_etat(robot1)["en_rotation"]
    assert not controleur.recuperer_etat(robot2)["en_rotation"]


def test_reorientation_collision_activee():
    """Une nouvelle collision déclenche une rotation si l'option est activée."""

    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.05, 1.0, 0.0, 0.08)
    robot3 = Robot(2.0, 2.0, 0.0, 0.08)

    simulation, controleur = creer([robot1, robot2, robot3], reorientation_collision=True)

    controleur.gerer_collisions({robot1, robot2})

    assert controleur.recuperer_etat(robot1)["en_rotation"]
    assert controleur.recuperer_etat(robot2)["en_rotation"]
    assert not controleur.recuperer_etat(robot3)["en_rotation"]

def test_collision_ne_modifie_pas_rotation_en_cours():
    """Une collision ne doit pas interrompre une rotation déjà engagée."""
    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.05, 1.0, 0.0, 0.08)

    simulation, controleur = creer([robot1, robot2], reorientation_collision=True)

    # Placer le premier robot dans un état de rotation.
    etat = controleur.recuperer_etat(robot1)
    etat["en_rotation"] = True
    etat["orientation_cible"] = 1.5

    # Simuler une nouvelle collision.
    controleur.gerer_collisions({robot1, robot2})

    # Vérifier que la rotation initiale est conservée.
    assert etat["en_rotation"]
    assert etat["orientation_cible"] == pytest.approx(1.5)

    # Le deuxième robot doit commencer une rotation.
    assert controleur.recuperer_etat(robot2)["en_rotation"]

def test_contact_persistant_ne_declenche_pas_reorientation():
    """Un contact persistant ne doit pas déclencher une nouvelle rotation."""
    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.05, 1.0, 0.0, 0.08)

    simulation, controleur = creer([robot1, robot2], reorientation_collision=True)

    # Première collision.
    controleur.gerer_collisions({robot1, robot2})

    etat = controleur.recuperer_etat(robot1)

    assert etat["en_rotation"]

    # Simuler la fin de la rotation du premier robot.
    robot1.theta = etat["orientation_cible"]
    etat["en_rotation"] = False

    orientation_precedente = etat["orientation_cible"]

    # Les deux robots sont toujours en collision.
    controleur.gerer_collisions({robot1, robot2})

    # Vérifier qu'aucune nouvelle rotation n'est déclenchée.
    assert not etat["en_rotation"]
    assert etat["orientation_cible"] == orientation_precedente


def test_reorientation_apres_nouvelle_collision():
    """Un robot peut se réorienter après une séparation suivie d'une nouvelle collision."""

    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.05, 1.0, 0.0, 0.08)

    simulation, controleur = creer([robot1, robot2], reorientation_collision=True)

    # Première collision.
    controleur.gerer_collisions({robot1, robot2})

    etat = controleur.recuperer_etat(robot1)

    assert etat["en_rotation"]

    # Simuler la fin de la rotation.
    robot1.theta = etat["orientation_cible"]
    etat["en_rotation"] = False

    # Les robots ne sont plus en collision.
    controleur.gerer_collisions(set())

    assert not etat["en_rotation"]
    assert controleur.collisions_precedentes == set()

    # Nouvelle collision entre les deux robots.
    controleur.gerer_collisions({robot1, robot2})

    # Une nouvelle rotation doit être déclenchée.
    assert etat["en_rotation"]

def test_transmission_collision_depuis_simulation():
    """Une collision physique déclenche automatiquement une réorientation."""

    robot1 = Robot(1.0, 1.0, 0.0, 0.08)
    robot2 = Robot(1.05, 1.0, 0.0, 0.08)

    simulation, controleur = creer([robot1, robot2], reorientation_collision=True, vitesse_lineaire=0.0)

    # Initialiser les états pour éviter une réorientation
    # spontanée liée à la durée de persistance.
    for robot in simulation.robots:
        etat = controleur.recuperer_etat(robot)
        etat["temps_restant"] = 5.0

    # Vérifier la présence initiale d'une collision.
    assert simulation.detecter_collision(robot1, robot2)

    # Exécuter un pas complet de simulation.
    simulation.effectuer_pas()

    # Vérifier que les deux robots ont été enregistrés.
    assert robot1 in simulation.robots_en_collision
    assert robot2 in simulation.robots_en_collision

    # Vérifier que le contrôleur a déclenché les rotations.
    assert controleur.recuperer_etat(robot1)["en_rotation"]
    assert controleur.recuperer_etat(robot2)["en_rotation"]

    # Vérifier que le chevauchement physique a été corrigé.
    assert simulation.calculer_chevauchement_max() <= simulation.tolerance_collision


def test_reorientation_collision_par_defaut():
    """La réorientation après collision est désactivée par défaut."""
    p = Parametres()

    assert p.mips.reorientation_collision is False

@pytest.mark.parametrize("valeur, attendu", [("true", True), ("false", False)])
def test_surcharge_reorientation_collision(valeur, attendu):
    """Vérifie la conversion des paramètres booléens."""
    p = appliquer_surcharges(Parametres(), [f"mips.reorientation_collision={valeur}"])

    assert p.mips.reorientation_collision is attendu

@pytest.mark.parametrize("valeur", ["0", "1", "5", "bonjour", "null"])
def test_reorientation_collision_invalide(valeur):
    """Les valeurs non booléennes doivent être refusées."""
    with pytest.raises(ValueError):
        appliquer_surcharges(Parametres(), [f"mips.reorientation_collision={valeur}"])