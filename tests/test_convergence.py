import math
from experiments.run_experiments import calculer_temps_convergence_stable


def test_convergence_stable():
    """La ségrégation est atteinte et maintenue."""
    serie = [(0, 0.5, 1), (10, 0.2, 1), (20, 0.0, 1), (30, 0.0, 1), (40, 0.0, 1), (50, 0.0, 1)]

    assert calculer_temps_convergence_stable(serie, 0.01, 30) == 20


def test_convergence_temporaire():
    """Une convergence temporaire ne doit pas être retenue."""
    serie = [(0, 0.5, 1), (20, 0.0, 1), (40, 0.1, 1), (60, 0.0, 1), (80, 0.0, 1), (100, 0.0, 1)]

    assert calculer_temps_convergence_stable(serie, 0.01, 30) == 60


def test_absence_convergence():
    """Le seuil de convergence n'est jamais atteint."""
    serie = [(0, 0.5, 1), (20, 0.2, 1), (40, 0.1, 1)]

    assert math.isnan(calculer_temps_convergence_stable(serie, 0.01, 30))


def test_duree_stabilite_insuffisante():
    """La convergence est atteinte trop tard."""
    serie = [(0, 0.5, 1), (20, 0.2, 1), (40, 0.0, 1), (50, 0.0, 1)]

    assert math.isnan(calculer_temps_convergence_stable(serie, 0.01, 30))


def test_convergence_avec_tolerance():
    """Une petite erreur résiduelle est acceptée."""
    serie = [(0, 0.5, 1), (10, 0.01, 1), (20, 0.005, 1), (30, 0.01, 1), (40, 0.0, 1)]

    assert calculer_temps_convergence_stable(serie, 0.01, 30) == 10


def test_convergence_interrompue_par_nan():
    """Une SE non définie interrompt la stabilité."""
    serie = [(0, 0.0, 0.5), (20, math.nan, 0.0), (40, 0.0, 0.5), (60, 0.0, 0.5), (80, 0.0, 0.5)]

    assert calculer_temps_convergence_stable(serie, 0.01, 30) == 40


def test_serie_vide():
    """Une série vide ne permet pas de mesurer la convergence."""
    assert math.isnan(calculer_temps_convergence_stable([], 0.01, 30))