
# IAR — Brazil Nut Effect

## Présentation

Projet réalisé dans le cadre de l'UE IAR (Intelligence Artificielle et Robotique) du Master AI2D à Sorbonne Université.

L'objectif est de reproduire en simulation le phénomène de ségrégation collective décrit dans l'article :

**Segregation in Swarms of e-puck Robots Based on the Brazil Nut Effect**

J. Chen, M. Gauci, M. J. Price et R. Groß — AAMAS 2012.

Article : http://www.ifaamas.org/Proceedings/aamas2012/papers/4A_4.pdf

## Objectif

Simuler un essaim de robots mobiles qui s'organisent collectivement selon leur rayon virtuel.

Les robots utilisent des interactions locales, sans contrôle centralisé, afin de faire émerger une séparation spatiale entre deux groupes :

- Petits rayons virtuels : davantage vers le centre.
- Grands rayons virtuels : davantage vers la périphérie.

## Organisation du projet

- `src/` : code des robots, du contrôleur et de la simulation.
- `experiments/` : scripts des expériences.
- `results/` : données et graphiques obtenus.
- `tests/` : tests du simulateur.
- `main.py` : point d'entrée du programme.

## Installation

### 1. Créer un environnement virtuel

```powershell
python -m venv .venv
```

### 2. Activer l'environnement (PowerShell)

```powershell
.\.venv\Scripts\Activate.ps1
```

### 3. Installer les dépendances

```powershell
python -m pip install -r requirements.txt
```

## Exécution

Une fois la simulation implémentée :

```powershell
python main.py
```

## État du projet

En cours de développement.

## Référence scientifique

Chen, J., Gauci, M., Price, M. J., & Groß, R. (2012).
*Segregation in Swarms of e-puck Robots Based on the Brazil Nut Effect.*
Proceedings of AAMAS 2012.

## Configuration

Tous les paramètres de l'expérience sont regroupés dans `src/config.py` (valeurs par défaut, avec unité et description) et dans `config.json` à la racine, chargé automatiquement. Ce fichier peut être partiel : les paramètres absents gardent leur valeur par défaut. Les clés qui commencent par `_` sont ignorées (pour ajouter des commentaires).

| Section | Contenu |
|---|---|
| `arene` | côté de l'arène |
| `robot` | rayon physique, entraxe des roues |
| `controleur` | poids attraction / répulsion / bruit, gain et vitesses |
| `simulation` | pas de temps `dt`, itérations et tolérance de collision |
| `groupes` | nombre de robots, rayon de base, effectifs (null : équation 4 de l'article) |
| `placement` | grille de départ |
| `experience` | valeurs de b, nombre d'essais, durée, graine |
| `visualisation` | b, vitesse de l'animation pour `main.py` |

```bash
python main.py --afficher-config                          # tous les paramètres, valeurs, unités, descriptions
python main.py --config configs/ancien_main.json          # autre fichier de configuration
python main.py --set controleur.poids_aleatoire=0.6 --set visualisation.b=2
python experiments/run_experiments.py --b 2 3 --essais 5 --duree 300
python experiments/run_experiments.py --set groupes.effectifs=[10,10] --sortie results/essai_10_10
```

Priorité : valeurs par défaut < `config.json` (ou `--config`) < options `--b/--essais/--duree/--graine` < `--set`.
Les fautes de frappe et les valeurs incohérentes sont refusées avec un message explicite. Chaque exécution de `run_experiments.py` copie les paramètres utilisés dans `results/parametres.json`.

Configurations d'exemple dans `configs/` : `ancien_main.json` (10 + 10 robots, rayons 0,10 m et 0,15 m) et `bruit_fort.json`.

## Gestion des frontières de l'arène

Le simulateur propose deux modes de gestion des frontières, configurables avec le paramètre `arene.mode_limites`.

### Mode fermé (`ferme`)

Les robots évoluent dans une arène délimitée par des murs.

Lorsqu'un robot atteint une frontière, sa position est corrigée afin de maintenir l'intégralité de son corps physique à l'intérieur de l'arène.

Ce mode est utilisé par défaut et correspond à la configuration de l'expérience originale.

```bash
python main.py --config configs/article.json --set arene.mode_limites=ferme
```

### Mode périodique (`periodique`)

L'arène ne possède pas de murs physiques. Lorsqu'un robot traverse une frontière, il réapparaît du côté opposé en conservant son orientation.

Les interactions entre robots prennent également en compte cette périodicité. Deux robots situés près de frontières opposées peuvent ainsi être considérés comme voisins.

Le calcul des déplacements relatifs, des distances, des répulsions et des collisions utilise le déplacement minimal tenant compte des frontières périodiques.

Ce mode est compatible avec les arènes carrées et rectangulaires au niveau du moteur de simulation.

```bash
python main.py --config configs/ancien_main.json --set arene.mode_limites=periodique
```

Pour désactiver l'attraction lumineuse avec le contrôleur simple :

```bash
python main.py --config configs/ancien_main.json --set arene.mode_limites=periodique --set controleur.poids_attraction=0
```

Les frontières périodiques permettent notamment d'étudier les comportements collectifs sans accumulation des robots contre les murs, dans le cadre des futures expériences sur l'agrégation spontanée et le phénomène de MIPS.

## Contrôleur fidèle à l'article

Deux contrôleurs sont disponibles, au choix avec `controleur.mode` :

- `"simple"` (défaut) : le contrôleur du projet, continu, avec les paramètres de la section `[controleur]`.
- `"article"` : `ControleurArticle` (`src/controller.py`), qui suit la section 2.2 de l'article, avec les paramètres de la section `[article]`.

Le contrôleur `"article"` répète un cycle de 5 s, synchrone pour tous les robots : scan de 2,4 s (le robot est immobile), rotation de 1,3 s vers la direction choisie, puis avance de 1,3 s. La direction est choisie une fois par cycle : attraction (unitaire) + bruit pondéré par 0,6 (conservé tout le cycle) + répulsion `k (2r - d)` avec k = 0,2, plafonnée à 6,4. La vitesse est proportionnelle à la norme du vecteur (12,8 cm/s au maximum).

### Exécution du contrôleur Article

Lancer la visualisation :

```bash
python main.py --config configs/article.json
```

Afficher les paramètres utilisés :

```bash
python main.py --config configs/article.json --afficher-config
```

Lancer une expérience courte pour vérifier le fonctionnement du protocole :

```bash
python experiments/run_experiments.py --config configs/article.json --b 3 --essais 2 --duree 120 --sortie results/article_test
```

Lancer la campagne expérimentale complète de reproduction de l'article :

```bash
python experiments/run_experiments.py --config configs/article.json --b 1 2 3 4 5 --essais 20 --duree 1200 --sortie results/article_reproduction
```

La campagne complète comporte 100 essais indépendants, soit 20 essais pour chacune des cinq valeurs de b.

Les données expérimentales, les graphiques et les paramètres utilisés sont enregistrés dans le dossier de résultats spécifié.


## Fidélité à l'article et limites de la simulation

La simulation vise à reproduire les mécanismes de ségrégation collective présentés dans l'article de Chen et al. (2012). Certains aspects du comportement des robots réels sont cependant simplifiés afin de faciliter leur simulation et l'étude des phénomènes collectifs.

### Paramètres de reproduction

La configuration `configs/article.json` permet de reproduire les principaux paramètres de l'expérience originale.

| Paramètre | Valeur |
|---|---|
| Dimensions de l'arène | 2,5 × 2,5 m |
| Nombre de robots | 20 |
| Rayon physique | 0,0375 m |
| Distance entre les roues | 0,051 m |
| Rayon virtuel de base | 0,08 m |
| Valeurs de b | 1, 2, 3, 4, 5 |
| Coefficient de répulsion | 0,2 |
| Poids du mouvement aléatoire | 0,6 |
| Plafond de répulsion | 6,4 |
| Vitesse maximale | 0,128 m/s |
| Durée du cycle comportemental | 5 s |
| Durée d'une expérience | 1 200 s |
| Nombre d'essais par valeur de b | 20 |

### Perception des robots et de la lumière

Dans l'expérience originale, les robots e-puck utilisent une caméra embarquée pour détecter leurs voisins et des capteurs infrarouges pour estimer la direction de la source lumineuse.

Dans notre simulation, ces informations sont obtenues directement à partir des coordonnées des robots et de la source lumineuse.

Cette approximation ne reproduit donc pas les erreurs de perception, les occultations ou la fusion visuelle de plusieurs robots.

### Phase d'observation

Dans l'article, chaque robot effectue une rotation sur lui-même pendant la phase d'observation de 2,4 secondes.

Dans notre simulation, le robot reste immobile pendant cette phase, puisque les informations nécessaires sont accessibles directement.

La durée totale du cycle comportemental reste néanmoins identique à celle de l'article.

### Modélisation des collisions

Les collisions sont gérées par une correction géométrique des chevauchements physiques entre les robots.

Les robots concernés sont déplacés dans des directions opposées afin de respecter leur distance physique minimale.

Cette approche ne reproduit pas précisément les forces de contact, les frottements, les glissements ou les imperfections mécaniques des robots réels.

### Unité du calcul de répulsion

Les distances sont exprimées en mètres dans le simulateur.

Pour le contrôleur Article, les chevauchements virtuels sont convertis en centimètres avant l'application du coefficient de répulsion k = 0,2.

Cette conversion constitue une hypothèse d'implémentation, car l'unité utilisée dans l'équation 2 n'est pas explicitement précisée dans l'article.

### Cas particulier des rayons virtuels identiques

Lorsque b = 1, les deux groupes possèdent le même rayon virtuel.

L'application littérale de l'équation 5 donnerait alors une erreur de ségrégation nulle, indépendamment de la disposition des robots.

Afin de permettre une comparaison avec les résultats expérimentaux de l'article, notre implémentation utilise les numéros des groupes pour définir l'ordre attendu lorsque les rayons virtuels sont identiques.

Cette convention concerne uniquement le calcul de l'erreur de ségrégation et n'intervient pas dans le comportement des robots.

### Validation de l'implémentation

Des tests automatisés permettent de vérifier les principaux mécanismes du simulateur :

- Cinématique des robots.
- Détection et résolution des collisions.
- Gestion des frontières fermées et périodiques.
- Combinaison des comportements (équation 1).
- Calcul de la répulsion virtuelle (équation 2).
- Répartition des effectifs (équation 4).
- Calcul de l'erreur de ségrégation (équation 5).
- Transmission et validation des paramètres.
- Reproductibilité des expériences.

Ces tests permettent de vérifier le fonctionnement de l'implémentation. La validation scientifique de la reproduction nécessite également une comparaison quantitative avec les résultats expérimentaux de l'article.

## Tests automatisés

Le projet utilise `pytest` pour vérifier le bon fonctionnement des différents composants du simulateur.

### Exécuter l'ensemble des tests

Depuis la racine du projet :

```powershell
python -m pytest
```

### Afficher les résultats détaillés

```powershell
python -m pytest -v
```

### Tester uniquement le moteur de simulation

```powershell
python -m pytest tests/test_simulation.py -v
```

### Arrêter l'exécution au premier échec

```powershell
python -m pytest -x
```

Les tests sont regroupés dans le dossier `tests/`.

Ils permettent notamment de détecter les régressions introduites lors de l'ajout de nouvelles fonctionnalités.

Il est recommandé d'exécuter l'ensemble des tests après chaque modification importante du simulateur et avant de lancer une campagne expérimentale.


## Résultats de la reproduction

Nous avons réalisé 100 essais de 20 minutes simulées, avec 20 essais pour chaque valeur de b.

| b | SE moyen (article) | SE moyen (simulation) | Essais sans erreur |
|---:|---:|---:|---:|
| 1 | 47,30 % | 54,07 % | 0/20 |
| 2 | 1,31 % | 0 % | 20/20 |
| 3 | 0,07 % | 0 % | 20/20 |
| 4 | 0,49 % | 0 % | 20/20 |
| 5 | 0,28 % | 0 % | 20/20 |

On retrouve le comportement décrit dans l'article : les petits robots se regroupent autour de la lumière tandis que les grands s'éloignent du centre. Lorsque les rayons virtuels sont identiques (b = 1), les deux groupes restent mélangés.

Les différences avec l'article peuvent notamment s'expliquer par les simplifications de notre simulation.

Les données et les graphiques sont disponibles dans `results/article_reproduction/`.