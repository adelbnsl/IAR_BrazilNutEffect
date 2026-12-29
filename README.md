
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

## Contrôleur fidèle à l'article

Deux contrôleurs sont disponibles, au choix avec `controleur.mode` :

- `"simple"` (défaut) : le contrôleur du projet, continu, avec les paramètres de la section `[controleur]`.
- `"article"` : `ControleurArticle` (`src/controller.py`), qui suit la section 2.2 de l'article, avec les paramètres de la section `[article]`.

Le contrôleur `"article"` répète un cycle de 5 s, synchrone pour tous les robots : scan de 2,4 s (le robot est immobile), rotation de 1,3 s vers la direction choisie, puis avance de 1,3 s. La direction est choisie une fois par cycle : attraction (unitaire) + bruit pondéré par 0,6 (conservé tout le cycle) + répulsion `k (2r - d)` avec k = 0,2, plafonnée à 6,4. La vitesse est proportionnelle à la norme du vecteur (12,8 cm/s au maximum).

```bash
python main.py --config configs/article.json                       # animation
python experiments/run_experiments.py --set controleur.mode=article  # protocole de l'article
```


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