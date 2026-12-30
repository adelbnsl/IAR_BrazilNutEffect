import pytest

from src.robot import Robot
from src.simulation import Simulation


def creer_robot(x, y):
    """Crée un robot pour les tests d'agrégation."""
    return Robot(x, y, 0.0, 0.08, rayon_physique=0.035)


def creer_simulation(robots, mode_limites="ferme"):
    """Crée une simulation pour les tests d'agrégation."""
    return Simulation(2.5, 2.5, robots, 0.1, mode_limites=mode_limites)


def test_voisins_physiques():
    """Deux robots suffisamment proches sont voisins."""
    r1 = creer_robot(1.0, 1.0)
    r2 = creer_robot(1.08, 1.0)

    simulation = creer_simulation([r1, r2])

    assert simulation.sont_voisins_physiques(r1, r2)


def test_robots_non_voisins():
    """Deux robots éloignés ne sont pas voisins."""
    r1 = creer_robot(1.0, 1.0)
    r2 = creer_robot(1.20, 1.0)

    simulation = creer_simulation([r1, r2])

    assert not simulation.sont_voisins_physiques(r1, r2)


def test_coefficient_proximite():
    """Le coefficient modifie la distance maximale de proximité."""
    r1 = creer_robot(1.0, 1.0)
    r2 = creer_robot(1.09, 1.0)

    simulation = creer_simulation([r1, r2])

    assert not simulation.sont_voisins_physiques(r1, r2, 1.2)
    assert simulation.sont_voisins_physiques(r1, r2, 1.5)


def test_graphe_proximite():
    """Les relations sont symétriques et les robots isolés conservés."""
    r1 = creer_robot(1.0, 1.0)
    r2 = creer_robot(1.08, 1.0)
    r3 = creer_robot(2.0, 2.0)

    simulation = creer_simulation([r1, r2, r3])

    graphe = simulation.construire_graphe_proximite()

    assert graphe[r1] == [r2]
    assert graphe[r2] == [r1]
    assert graphe[r3] == []


def test_composante_connexe_indirecte():
    """Trois robots reliés indirectement forment une composante."""
    r1 = creer_robot(1.0, 1.0)
    r2 = creer_robot(1.08, 1.0)
    r3 = creer_robot(1.16, 1.0)

    simulation = creer_simulation([r1, r2, r3])

    composantes = simulation.calculer_composantes_connexes()

    assert not simulation.sont_voisins_physiques(r1, r3)
    assert len(composantes) == 1
    assert set(composantes[0]) == {r1, r2, r3}


def test_plusieurs_agregats():
    """Vérifie les métriques avec deux agrégats et un robot isolé."""
    robots = [creer_robot(0.5, 0.5),creer_robot(0.58, 0.5), creer_robot(0.66, 0.5), creer_robot(1.5, 1.5), creer_robot(1.58, 1.5), creer_robot(2.0, 2.0)]

    simulation = creer_simulation(robots)

    metriques = simulation.calculer_metriques_agregation()

    assert metriques["nombre_agregats"] == 2
    assert metriques["taille_max"] == 3
    assert metriques["proportion_agreges"] == pytest.approx(5 / 6)


def test_aucun_agregat():
    """Les robots isolés ne constituent pas des agrégats."""
    robots = [
        creer_robot(0.5, 0.5),
        creer_robot(1.0, 1.0),
        creer_robot(2.0, 2.0)
    ]

    simulation = creer_simulation(robots)

    metriques = simulation.calculer_metriques_agregation()

    assert metriques["nombre_agregats"] == 0
    assert metriques["taille_max"] == 0
    assert metriques["proportion_agreges"] == 0.0


def test_agregat_bords_periodiques():
    """Deux robots peuvent former un agrégat à travers un bord."""
    r1 = creer_robot(0.04, 1.0)
    r2 = creer_robot(2.46, 1.0)

    simulation = creer_simulation([r1, r2], mode_limites="periodique")

    metriques = simulation.calculer_metriques_agregation()

    assert metriques["nombre_agregats"] == 1
    assert metriques["taille_max"] == 2
    assert metriques["proportion_agreges"] == 1.0


def test_simulation_vide():
    """Une simulation vide ne provoque pas de division par zéro."""
    simulation = creer_simulation([])

    metriques = simulation.calculer_metriques_agregation()

    assert metriques["nombre_agregats"] == 0
    assert metriques["taille_max"] == 0
    assert metriques["proportion_agreges"] == 0.0