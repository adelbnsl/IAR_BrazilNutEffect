import math
from src.robot import Robot
from src.simulation import Simulation


def test_segregation_multiple_parfaite():
    """
    Vérifie que deux structures correctement organisées autour de deux sources donnent une erreur nulle.
    """
    robots = [Robot(0.90, 1.25, 0, 0.08, groupe=1), Robot(0.50, 1.25, 0, 0.24, groupe=2), Robot(1.70, 1.25, 0, 0.08, groupe=1), Robot(2.00, 1.25, 0, 0.24, groupe=2)]

    simulation = Simulation(2.5, 2.5, robots, 0.1, nombres_sources=2)

    assert math.isclose(simulation.calculer_erreur_segregation(), 0.0)


def test_segregation_multiple_partielle():
    """
    Vérifie qu'une structure correcte et une structure inversée donnent une erreur de 50 %.
    """
    robots = [Robot(0.90, 1.25, 0, 0.08, groupe=1), Robot(0.50, 1.25, 0, 0.24, groupe=2), Robot(2.00, 1.25, 0, 0.08, groupe=1), Robot(1.70, 1.25, 0, 0.24, groupe=2)]

    simulation = Simulation(2.5, 2.5, robots, 0.1, nombres_sources=2)

    assert math.isclose( simulation.calculer_erreur_segregation(), 0.5)


def test_segregation_multiple_sans_paires():
    """
    Vérifie que l'erreur est indéfinie lorsque les deux groupes occupent des sources différentes.
    """
    robots = [Robot(0.90, 1.25, 0, 0.08, groupe=1), Robot(0.70, 1.25, 0, 0.08, groupe=1), Robot(1.70, 1.25, 0, 0.24, groupe=2), Robot(1.90, 1.25, 0, 0.24, groupe=2)]

    simulation = Simulation(2.5, 2.5, robots, 0.1, nombres_sources=2)

    assert math.isnan(simulation.calculer_erreur_segregation())
    

def test_proportion_paires_une_source() :
    robots = [Robot(0.90, 1.25, 0, 0.08, groupe=1), Robot(1.70, 1.25, 0, 0.24, groupe=2)]

    simulation = Simulation(2.5, 2.5, robots, 0.1, nombres_sources=1)

    assert simulation.calculer_proportion_paires_comparables() == 1.0

def test_proportion_paires_deux_sources() :
    robots = [Robot(0.90, 1.25, 0, 0.08, groupe=1), Robot(0.50, 1.25, 0, 0.24, groupe=2), Robot(1.70, 1.25, 0, 0.08, groupe=1), Robot(2.00, 1.25, 0, 0.24, groupe=2)]
    
    simulation = Simulation(2.5, 2.5, robots, 0.1, nombres_sources=2)

    assert simulation.calculer_proportion_paires_comparables() == 0.5


def test_proportion_paires_groupes_separes() :
    robots = [Robot(0.90, 1.25, 0, 0.08, groupe=1), Robot(0.70, 1.25, 0, 0.08, groupe=1), Robot(1.70, 1.25, 0, 0.24, groupe=2), Robot(1.90, 1.25, 0, 0.24, groupe=2)]

    simulation = Simulation(2.5, 2.5, robots, 0.1, nombres_sources=2)

    assert simulation.calculer_proportion_paires_comparables() == 0.0

def test_proportion_paires_un_seul_groupe() :
    robots = [Robot(0.90, 1.25, 0, 0.08, groupe=1), Robot(1.70, 1.25, 0, 0.08, groupe=1)]

    simulation = Simulation(2.5, 2.5, robots, 0.1, nombres_sources=2)

    assert math.isnan(simulation.calculer_proportion_paires_comparables())