import math
import pytest

from src.simulation import Simulation
from src.robot import Robot
from src.config import Parametres
from src.experience import creer_simulation
"""
Tests unitaires de l'arène en losange.

Vérifie :
- La conservation de la surface.
- La géométrie du losange.
- La détection des dépassements.
- La correction des positions.
- Le placement initial des robots.
- Le respect des limites pendant la simulation.
"""

def creer_losange():
    """Crée une arène en losange pour les tests."""
    return Simulation(2.5, 2.5, [], 0.1, mode_limites="ferme", forme="losange")


def test_surface_losange():
    """Le losange conserve la surface du carré."""
    simulation = creer_losange()

    surface = simulation.largeur * simulation.hauteur / 2

    assert surface == pytest.approx(6.25)


def test_proportions_losange():
    """La grande diagonale vaut racine de 3 fois la petite."""
    simulation = creer_losange()

    assert simulation.hauteur == pytest.approx(simulation.largeur * math.sqrt(3))


def test_robot_au_centre():
    """Un robot au centre respecte les limites."""
    simulation = creer_losange()

    robot = Robot(simulation.largeur / 2, simulation.hauteur / 2, 0.0, 0.08)

    assert simulation.est_dans_losange(robot)


def test_robot_exterieur():
    """Un robot hors du losange est détecté."""
    simulation = creer_losange()

    robot = Robot(0, 0, 0.0, 0.08)

    assert not simulation.est_dans_losange(robot)


def test_correction_position():
    """Un robot extérieur est replacé dans le losange."""
    simulation = creer_losange()

    robot = Robot(0, 0, 0.0, 0.08)

    simulation.gerer_limites(robot)

    assert simulation.est_dans_losange(robot)


def test_position_interieure_inchangee():
    """Un robot déjà à l'intérieur n'est pas déplacé."""
    simulation = creer_losange()

    x = simulation.largeur / 2
    y = simulation.hauteur / 2

    robot = Robot(x, y, 0.0, 0.08)

    simulation.gerer_limites(robot)

    assert robot.x == pytest.approx(x)
    assert robot.y == pytest.approx(y)


def test_placement_initial():
    """Tous les robots sont initialement dans le losange."""
    p = Parametres()
    p.arene.forme = "losange"
    p.arene.mode_limites = "ferme"

    simulation = creer_simulation(3, 0, p)

    assert len(simulation.robots) == p.groupes.n_robots

    assert all(simulation.est_dans_losange(robot) for robot in simulation.robots)


def test_limites_pendant_simulation():
    """Les robots restent dans le losange pendant la simulation."""
    p = Parametres()
    p.arene.forme = "losange"
    p.arene.mode_limites = "ferme"

    simulation = creer_simulation(3, 0, p)

    for _ in range(100):
        simulation.effectuer_pas()

        assert all(simulation.est_dans_losange(robot) for robot in simulation.robots)