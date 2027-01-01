import math
from src.config import ParametresSimulation, ParametresArene
class Simulation:
    """ 
    Représente l'environnement de simulation.
    
    Responsabilités :
        - Définir les dimensions de l'arène.
        - Conserver la liste des robots.
        - Suivre le temps écoulé.
        - Gérer ultérieurement les déplacements et les interactions entre robots.
    """
    def __init__(self, largeur, hauteur, robots, dt, nb_iterations_collisions =None, tolerance_collision=None, mode_limites=None, forme=None, nombres_sources=None):
        
        # Récupérer les paramètres de simulation par défaut.
        parametres = ParametresSimulation()
        
        # Récupérer les paramètres de l'arène par défaut.
        parametres_arene = ParametresArene()
        
        # Dimensions de l'arène (en mètres).
        self.largeur = largeur
        self.hauteur = hauteur
        
        # Forme de l'arène : carré ou losange.
        self.forme = (parametres_arene.forme if forme is None else forme)
        
        # Adapter les dimensions si l'arène est un losange.
        if self.forme == "losange" :
            # Conserver la surgace de l'arène de référence.
            surface = largeur * hauteur
            
            # Calculer la petite diagonale du losange.
            self.largeur = math.sqrt(2 * surface / math.sqrt(3))
            
            # Grande diagonale.
            self.hauteur = self.largeur * math.sqrt(3)
        
        # Récupérer le nombre de sources lumineuses.
        self.nombres_sources = (parametres_arene.nombre_sources if nombres_sources is None else nombres_sources)
        
        # Liste des positions des sources lumineuses.
        self.sources_lumineuses = []
        
        # Type de limites de l'arène : ferme ou périodique.
        self.mode_limites = (parametres_arene.mode_limites if mode_limites is None else mode_limites)
        
        # Répartir les sources sur l'axe horizontal de l'arène.
        for i in range(1, self.nombres_sources + 1) :
            if self.mode_limites == "periodique" :
                
                # Espacement uniforme en tenant compte des bords périodiques.
                x = (i - 0.5) * self.largeur / self.nombres_sources
            else :
                
                # Espacement uniforme entre les murs de l'arène fermée.
                x = i * self.largeur / (self.nombres_sources + 1)
            
            y = self.hauteur / 2
            self.sources_lumineuses.append((x, y))
        
    
        
        # Liste des robots présents dans l'arène.
        self.robots = robots
        
        # Durée d'un pas de simulation (en secondes).
        self.dt = dt
        
        # Temps écoulé depuis le début.
        self.temps = 0.0
        
        # Position de la source lumineuse au centre de l'arène.
        self.lumiere_x = self.largeur / 2
        self.lumiere_y = self.hauteur / 2
        
        # Nombre de passages pour corriger les collisions.
        self.nb_iterations_collisions = (parametres.nb_iterations_collisions if nb_iterations_collisions is None else nb_iterations_collisions)
        
        # Chevauchement maximal toléré entre deux robots (en mètres).
        self.tolerance_collision = (parametres.tolerance_collision if tolerance_collision is None else tolerance_collision)
        
        # Contrôleur autonome associé à la simulation.
        self.controleur = None
        
        # Ensemble des robots impliqués dans une collision pendant le pas de simulation courant.
        self.robots_en_collision = set()
    
    def effectuer_pas(self):
        """ 
        Effectue un pas de simulation.
        
        Fonctionnement :
        1. Déplace chaque robot pendant dt secondes.
        2. Vérifie que chaque robot reste dans l'arène.
        3. Met à jour le temps écoulé dans la simulation.
        """
        # Réinitialiser les collisions du pas précédent.
        self.robots_en_collision.clear()
        
        # Mettre à jour les commandes des robots si un contrôleur autonome est associé.
        if self.controleur is not None :
            for robot in self.robots :
                self.controleur.appliquer_vitesses_roues(robot)
        # Déplacer tous les robots.
        for robot in self.robots :
            robot.deplacer(self.dt)
            # Empêcher le robot de sortir de l'arène.
            self.gerer_limites(robot)
        
        # Résoudre les collisions entre robots sur plusieurs itération.
        for iteration in range(self.nb_iterations_collisions) :
            for i in range(len(self.robots)) :
                for j in range(i + 1, len(self.robots)) :
                    robot1 = self.robots[i]
                    robot2 = self.robots[j]
                    
                    if self.detecter_collision(robot1, robot2) : 
                        self.resoudre_collision(robot1, robot2)
        
            # Nouvellle vérification des limites.
            for robot in self.robots :
                self.gerer_limites(robot)
            
            # Vérifier si la précision demandée est atteinte.
            chevauchement_max = self.calculer_chevauchement_max()
            
            if chevauchement_max <= self.tolerance_collision :
                break
            
        # Informer le contrôleur des collisions du pas courant.
        if self.controleur is not None :
            self.controleur.gerer_collisions(self.robots_en_collision)
        # Avancer le temps de simulation.
        self.temps += self.dt
        
        
    def est_dans_losange(self, robot) :
        """
        Vérifie si le robot se trouve entièrement à l'intérieur de l'arène en losange. Le rayon physique est pris en compte afin d'empêcher le corps du robot de dépasser les murs.
        
        Retourne True si le robot est entièrement dans le losange. False sinon.
        """
        
        # Demi-diagonales du losange.
        a = self.largeur / 2
        b = self.hauteur / 2
        
        # Position du robot relativement au centre.
        dx = robot.x - a
        dy = robot.y - b
        
        # Marge nécessaire pour respecter le rayon physique.
        r = robot.rayon_physique
        marge = r * math.sqrt(1 / a**2 + 1 / b**2)
        
        # Vérifier que le robot respecte les limites.
        valeur = abs(dx) / a + abs(dy) / b
        
        return valeur <= 1 - marge
    
    def corriger_position_losange(self, robot) :
        """
        Replace un robot à l'intérieur du losange lorsqu'il dépasse les limites de l'arène. La correction correspond à la projection du centre du robot sur le segment autorisé le plus proche.
        """
        # Aucune correction si le robot est déjà dans l'arène.
        if self.est_dans_losange(robot) :
            return
        
        # Demi-diagonales et coordonnées du centre.
        a = self.largeur / 2
        b = self.hauteur / 2
        
        # Prendre en compte le rayon physique du robot.
        r = robot.rayon_physique
        marge = r * math.sqrt(1 / a**2 + 1 / b**2)
        facteur = 1 - marge
        
        if facteur < 0 :
            raise ValueError("Le robot est trop grand pour le losange.")
        
        # Sommet du losange accessible au centre du robot.
        sommets = [(a + a * facteur, b), (a, b + b * facteur), (a - a * facteur, b), (a, b - b * facteur)]
        distance_min = math.inf
        meilleure_position = (a,b)
        
        # Parcourir les 4 sergments du losange.
        for i in range(4) :
            x1, y1 = sommets[i]
            x2, y2 = sommets[(i + 1) % 4]
            
            # Vecteur représentant le segment.
            vx = x2 - x1
            vy = y2 - y1
            
            longueur_carre = vx**2 + vy**2
            
            if longueur_carre == 0 :
                continue
            
            # Projection du robot sur le segment.
            t = ((robot.x - x1) * vx + (robot.y - y1) * vy) /longueur_carre
            
            # Maintenir la projection sur le segment.
            t = max(0.0, min(1.0, t))
            px = x1 + t * vx
            py = y1 + t * vy
            
            # Distance entre le robot et sa projection.
            distance = math.hypot(robot.x - px, robot.y - py)
            
            # Conserver la projection la plus proche.
            if distance < distance_min :
                distance_min = distance
                meilleure_position = (px, py)
        
        # Corriger la position du robot.
        robot.x, robot.y = meilleure_position
    
    
    def gerer_limites(self, robot):
        """ 
            Gère les limites de l'arène selon le mode sélectionné. 
            Mode ferme : empêche le robot de traverser les murs.
            Mode periodique : fait réapparaître le robot du côté opposé.
            
            Paramètre :
            robot : robot dont on vérifie la position.
        """
        if self.forme == "losange" :
            
            # Corriger la position selon les murs inclinés.
            self.corriger_position_losange(robot)
        
        elif self.mode_limites == "periodique":
            
            # Replacer le robot du coté opposé s'il traverse une frontière.
            robot.x = robot.x % self.largeur
            robot.y = robot.y % self.hauteur
        else : 
            # Récupérer le rayon physique du robot.
            r = robot.rayon_physique
            
            # Empêcher le robot de traverser les murs.
            robot.x = max(r, min(self.largeur - r, robot.x))
            robot.y = max(r, min(self.hauteur - r, robot.y))
    
    
    def trouver_source_lumineuse_proche(self, robot) :
        """
        Détermine la source lumineuse la plus proche du robot. Le calcul prend en compte le mode de limites de l'arène, notamment les conditios aux limites périodiques.
        
        Retourne :
        Un tuple (x, y) correspondant à la source la plus proche.
        """
        distance_min = math.inf
        source_proche = None
        
        # Préserver le comportement historique avec une seule source.
        if self.nombres_sources == 1 :
            return (self.lumiere_x, self.lumiere_y)
        
        # Parcourir toutes les sources lumineuses.
        for x, y in self.sources_lumineuses :
            
            # Calculer le déplacement relatif vers la source.
            dx, dy = self.calculer_deplacement_points(robot.x, robot.y, x, y)
            
            # Calculer la distance à la source.
            distance = math.hypot(dx, dy)
            # Conserver la source la plus proche.
            if distance < distance_min :
                distance_min = distance
                source_proche = (x, y)
        
        return source_proche
    
    def calculer_direction_lumiere(self, robot):
        """ 
        Calcule l'angle absolu entre la position du robot et la source lumineur centrale. En tenant compte du mode de limite de l'arène.
        
        Retourne :
        Angle en radians, compris entre -pi et pi.
        """
        
        # Identifier la source lumineuse la plus proche.
        x_lumiere, y_lumiere = self.trouver_source_lumineuse_proche(robot)
        # Calculer le déplacement du robot vers la lumière.
        dx, dy = self.calculer_deplacement_points(robot.x, robot.y, x_lumiere, y_lumiere)
        
        # Calculer l'angle de la direction obtenue.
        return math.atan2(dy, dx)
    
    
    
    def calculer_distance_lumiere(self, robot):
        """ 
        Calcule la distance euclidienne entre le robot et la source lumineuse centrale. En tenant compte du mode de limites de l'arène.
        
        Retourne :
        Distance en mètres.
        """
        # Identifier la source lumineuse la plus proche.
        x_lumiere, y_lumiere = self.trouver_source_lumineuse_proche(robot)  
        # Calculer le déplacement du robot vers la lumière.
        dx, dy = self.calculer_deplacement_points(robot.x, robot.y, x_lumiere, y_lumiere)
        
        # Calculer la norme du vecteur de déplacement.
        return math.hypot(dx, dy)
    
    
    def calculer_deplacement_points(self, x1, y1, x2, y2):
        """
        Calcule le vecteur de déplacement entre 2 point de l'arène. 
        Mode ferme : utilise le déplacement direct.
        Mode périodique : utilise le déplacement le plus court en tenant compte des frontières périodiques.
        

        Paramètres :
            x1, y1 : Coordonnéees du point de référence.
            x2, y2 : Coordonnéees du point cible.
        
        Retourne :
        Un tuple (dx, dy) représentant le déplacement en m.
        """
        # Calculer les différences de coordonnées.
        dx = x2 - x1
        dy = y2 - y1
        
        # Rechercher le déplacement le plus court en mode périodique.
        if self.mode_limites == "periodique" :
            dx -= self.largeur * round(dx / self.largeur)
            dy -= self.hauteur * round(dy / self.hauteur)
        return dx, dy
        
    def calculer_deplacement_relatif(self, robot1, robot2):
        """ 
        Calcule le vecteur de déplacement relatif du robot1 vers le robot2 en tenant compte du mode de limites de l'arène.
        Paramètres :
        robot1 : robot de référence.
        robot2: robot cible.
        
        Retourne :
        Un tuple (dx, dy) représentant les différences de coordonnées en mètres.
        
        """
        return self.calculer_deplacement_points(robot1.x, robot1.y, robot2.x, robot2.y) 
    
    
    def calculer_distance_robots(self, robot1, robot2):
        """ 
        Calcule la distance entre les centres de 2 robots.
        
        Retourne :
        Distance en mètres.
        """
        
        # Récupérer le vecteur de déplacement relatif.
        dx, dy = self.calculer_deplacement_relatif(robot1, robot2)
        
        # Calculer la distance euclidienne.
        return math.hypot(dx ,dy)
    
    def detecter_voisins(self, robot, distance_max):
        """ 
        Retourne les robots situé à une distance inférieure ou égale à distance_max.
        
        Paramètres : 
        robot : robot qui effectue la détection.
        distance_max : seuil de détection en mètres.
        
        Retourne :
        Liste des robots voisins détectés.
        """
        
        voisins = []
        for autre_robot in self.robots :
            
            # Un robot ne doit pas se détecter lui-même.
            if autre_robot is robot :
                continue
            
            distance = self.calculer_distance_robots(robot, autre_robot)
            
            if distance <= distance_max : 
                voisins.append(autre_robot)
        return voisins
    
    def sont_voisins_physiques(self, robot1, robot2, coefficient_proximite=1.2) :
        """
        Détermine si 2 robots sont suffisament proches pour être considérées comme voisins dans un agrégat.
        La distance maximale dépend des rayons physiques des 2 robots et du coefficient de proximité.
        """
        distance = self.calculer_distance_robots(robot1, robot2)
        
        distance_max = coefficient_proximite * (robot1.rayon_physique + robot2.rayon_physique)
        return distance <= distance_max
    
    def construire_graphe_proximite(self, coefficient_proximite=1.2) :
        """
        Construit un graphe non orienté représentant les relations de proximité physique entre les robots.
        Chaque robot est associé à la liste de ses voisins. Les robots isolés sont également présents dans le graphe.
        """
        # Initialiser le graphe avec tout les robots.
        graphe = {robot: [] for robot in self.robots}
        
        # Parcourir chaque paire de robots 1 seule fois.
        for i in range(len(self.robots)) :
            for j in range(i + 1, len(self.robots)) :
                robot1 = self.robots[i]
                robot2 = self.robots[j]
                
                # Vérifier si les 2 robots sont suffisamment proches.
                if self.sont_voisins_physiques(robot1, robot2, coefficient_proximite) :
                    
                    # Ajouter la relation dans les 2 sens.
                    graphe[robot1].append(robot2)
                    graphe[robot2].append(robot1)
        return graphe
    
    def calculer_composantes_connexes(self, coefficient_proximite=1.2) :
        """
        Identifie les composantes connexes du graphe de proximité. 
        Chaque composante contient les robots reliés directement ou indirectement par des relations de proximité.
        Les robots isolé constituent des composantes de taille 1.
        """
        graphe = self.construire_graphe_proximite(coefficient_proximite)
        
        visites = set()
        composantes = []
        
        # Parcourir tous les robots du graphe.
        for robot in graphe :
            # Ignorer les robots déjà associé à une composante.
            if robot in visites :
                continue
            
            composante = []
            pile = [robot]
            visites.add(robot)
            
            # Parcours en profondeur.
            while pile :
                robot_courant = pile.pop()
                composante.append(robot_courant)
                
                # Explorer les voisins non visités.
                for voisin in graphe[robot_courant] :
                    if voisin not in visites :
                        visites.add(voisin)
                        pile.append(voisin)
            # Enrengistrer la composante complète.
            composantes.append(composante)
        return composantes
    
    def calculer_metriques_agregation(self, coefficient_proximite=1.2) :
        """
        Calcule les principales métriques d'agrégation des robots. Un agrégat est une composante connexe contenant au moins 2 robots.
        Retourne :
            - Le nombre d'agrégats.
            - La taille du plus grand agrégat.
            - La proportion de robots agrégés (entre 0 et 1).
        """
        composantes = self.calculer_composantes_connexes(coefficient_proximite)
        
        # Exclure les robots isolés.
        agregats = [composante for composante in composantes if len(composante) >= 2]
        
        # Calculer le nombre d'agrégats.
        nombre_agregats = len(agregats)
        
        # Calculer la taille du plus grand agrégat.
        taille_max = max((len(agregat) for agregat in agregats), default=0)
        
        # Calculer le nombre total de robots agrégés.
        nombre_robots_agreges = sum(len(agregat) for agregat in agregats)
        
        # Eviter une division par 0 si la simulation est vide.
        proportion_agreges = (nombre_robots_agreges / len(self.robots) if self.robots else 0.0)
        
        return {"nombre_agregats": nombre_agregats, "taille_max": taille_max, "proportion_agreges": proportion_agreges}
                          
    def calculer_chevauchement_virtuel(self, robot, voisin): 
        """ 
        Calcule le chevauchement virtuel entre un robot et un voisin. 
        
        Le robot suppose que son voisin possède le même rayon virtuel que lui.
        
        Retourne :
        Chevauchement en mètres. 0 si aucune interaction virtuelle.
        """
        distance = self.calculer_distance_robots(robot, voisin)
        
        distance_interaction = 2 * robot.rayon_virtuel
        
        return max(0.0, (distance_interaction - distance))    
    
    def calculer_direction_repulsion(self, robot, voisin):
        """ 
        Calcule un vecteur unitaire dirigé du voisin vers le robot étudié.
        
        Retourne :
        (ux, uy) : direction de répulsion. Si les deux robots occupent exactement la même position, retourne (0.0, 0.0).
        """
        # Calculer le vecteur allant du voisin vers le robot.
        dx, dy = self.calculer_deplacement_relatif(voisin, robot)

        # Calculer la norme du vecteur.
        distance = math.hypot(dx, dy)
        
        if distance == 0 :
            return (0.0, 0.0)
        
        ux = dx / distance
        uy = dy / distance
        
        return (ux, uy)
    
    def calculer_repulsion_totale(self, robot):
        """ 
        Calcule la somme des contributions de répulsion virtuelle exercées par les voisins d'un robot.
        
        Retourne :
        (rx, ry) : composant du vecteur résultant.
        """
        rx = 0.0
        ry = 0.0
        
        distance_max = 2 * robot.rayon_virtuel
        
        voisins = self.detecter_voisins(robot, distance_max)
        for voisin in voisins :
            chevauchement = self.calculer_chevauchement_virtuel(robot, voisin)
            
            ux, uy = self.calculer_direction_repulsion(robot, voisin)
            
            rx += chevauchement * ux
            ry += chevauchement * uy
        return (rx, ry)
    
    
    
    def detecter_collision(self, robot1, robot2):
        """ 
        Vérifie si deux robot se chevauchent.
        
        Paramètres :
        robot1 : premier robot.
        robot2 : deuxième robot.
        
        Retourne :
        bool : True si les robots se chevauchent. false sinon.
        """
        
        # Distance entre les centres.
        distance = self.calculer_distance_robots(robot1, robot2)
        
        # Distance minimale autorisée. 
        distance_min = (robot1.rayon_physique + robot2.rayon_physique)
        
        return distance < distance_min
    
    def resoudre_collision(self, robot1, robot2):
        """ 
        Corrige le chevauchement entre deux robots. Les deux robots sont déplacés équitablement dans des directions opposées.
        """
        
        # Calculer le vecteur relatif entre les deux robots.
        dx, dy = self.calculer_deplacement_relatif(robot1, robot2)

        # Calculer la distance entre les centres.
        distance = math.hypot(dx, dy)

        # Calculer la distance minimale autorisée.
        distance_min = robot1.rayon_physique + robot2.rayon_physique
        
        # Aucun chevauchement. 
        if distance >= distance_min :
            return
        
        # Enrengistrer les 2 robots impliqués dans la collision.
        self.robots_en_collision.add(robot1)
        self.robots_en_collision.add(robot2)
        
        # Cas particulier : centres exactement superposées.
        if distance == 0 :
            ux = 1.0
            uy = 0.0
        else :
            # Direction normalisée.
            ux = dx / distance
            uy = dy / distance
        
        # Quantité de chevauchement à corriger.
        chevauchement = distance_min - distance
        correction = chevauchement / 2
        
        # Eloigner les deux robots.
        robot1.x -= ux * correction
        robot1.y -= uy * correction
        
        robot2.x += ux * correction
        robot2.y += uy * correction
    
    
    def calculer_chevauchement_max(self):
        """ 
        Calcule le chevauchement maximal entre tous les robots.
        
        Retourne :
        Le chevauchement maximal en mètres. Retourne 0 si aucun robot ne se chevauche.
        """
        chevauchement_max = 0.0
        
        for i in range(len(self.robots)) :
            for j in range(i + 1, len(self.robots)) :
                robot1 = self.robots[i]
                robot2 = self.robots[j]
                
                # Calculer la distance entre les deux robots.
                distance = self.calculer_distance_robots(robot1, robot2)
                
                # Distance minimale pour éviter un chevauchement.
                distance_min = (robot1.rayon_physique + robot2.rayon_physique)
                
                # Calculer le chevauchement de cette paire.
                chevauchement = max(0.0, distance_min - distance)
                
                # Conserver le plus grand chevauchement.
                chevauchement_max = max(chevauchement_max, chevauchement)
                
        return chevauchement_max
    
    def calculer_distance_centre(self, robot):
        """ 
        Calcule la distance entre un robot et le centre de l'arène. En tenant compte du mode de limites.
        
        Paramètre :
        robot : robot dont on souhaite mesurer la distance.
        
        Retourne :
        Distance euclidienne au centre, en mètres.
        """
        # Coordonnées du centre de l'arène.
        centre_x = self.largeur / 2 
        centre_y = self.hauteur / 2
        
        # Calculer le déplacement du robot vers le centre.
        dx, dy = self.calculer_deplacement_points(robot.x, robot.y, centre_x, centre_y)
        
        # Calculer la norme du vecteur de déplacement.
        return math.hypot(dx, dy)
    
    
    def calculer_distance_moyenne_groupe(self, groupe):
        """ 
        Calcule la distance moyenne au centre de l'arène pour les robots appartenant à un même groupe.
        
        Paramètres :
        groupe : identifiant du groupe étudié.
        
        Retourne :
        Distance moyenne au centre en mètres. Retourne 0.0 si le groupe est vide.
        """
        # Calculer les distances au centre des robots du groupe.
        distances = [self.calculer_distance_lumiere(robot) for robot in self.robots if robot.groupe == groupe]
        
        # Eviter une division par 0.
        if not distances :
            return 0.0
        
        # Calcule la distance moyenne.
        return sum(distances) / len(distances)

    def calculer_erreur_segregation(self):
        """
        Calcule l'erreur de ségrégation (SE) définie dans l'article (équation 5).

        Une paire ordonnée (i, j) de robots de groupes différents compte comme une erreur
        si le robot du groupe au plus petit rayon n'est pas strictement plus proche
        de la lumière que celui du groupe au plus grand rayon.
        La somme est normalisée par le nombre de paires possibles : n^2 - somme(n_k^2).

        Retourne :
        float dans [0, 1]. 0 : ségrégation parfaite. 0.5 : placement aléatoire.
        1 : configuration "Brazil nut inversée". 0.0 s'il n'y a qu'un seul groupe.

        Lève ValueError si un robot n'a pas de groupe.
        """
        if any(robot.groupe is None for robot in self.robots):
            raise ValueError("Tous les robots doivent avoir un groupe pour calculer l'erreur de ségrégation.")

        # Identifier la source lumineuse associée à chaque robot.
        sources = [self.trouver_source_lumineuse_proche(robot) for robot in self.robots]
        # Distance de chaque robot à la lumière.
        distances = [self.calculer_distance_lumiere(robot) for robot in self.robots]

        
        n = len(self.robots)
        nb_paires = 0
        erreurs = 0
        for i in range(n) :
            for j in range(n) :
                # Ignorer les robots du même groupe.
                if self.robots[i].groupe == self.robots[j].groupe :
                    continue
                
                # Ignorer les robots associées à des sources différentes.
                if sources[i] != sources[j] :
                    continue
                
                # Comptabiliser la paire comparable.
                nb_paires += 1
                
                ri = self.robots[i].rayon_virtuel
                rj = self.robots[j].rayon_virtuel
                
                # Avec b = 1, utiliser les numéros de groupe.
                if ri == rj :
                    ri = self.robots[i].groupe
                    rj = self.robots[j].groupe
                
                # Vérifier l'ordre des robots autour de la lumière.
                if ri < rj and distances[i] >= distances[j] :
                    erreurs += 1
                elif ri > rj and distances[i] <= distances[j] :
                    erreurs +=1
        
        # Gérer l'absence de paires comparables
        if nb_paires == 0 :
            if self.nombres_sources == 1 :
                return 0.0
            return math.nan
        
        return erreurs / nb_paires
    
    def calculer_proportion_paires_comparables(self) :
        """
        Calcule la proportion de paires de robots de groupes différents associées à une même source lumineuse.
        Retourne une valeur entre 0 et 1. Retourne NaN si aucune paire n'existe.
        """
        
        # Récupérer la source la plus proche de chaque robot.
        sources = [self.trouver_source_lumineuse_proche(robot) for robot in self.robots]
        nb_paires_total = 0
        nb_paires_comparables = 0
        
        # Parcourir toutes les paires de robots sans doublons.
        for i in range(len(self.robots)) :
            for j in range(i + 1, len(self.robots)) :
                
                # Ignorer les robots appartenant au même groupe.
                if self.robots[i].groupe == self.robots[j].groupe :
                    continue
                nb_paires_total += 1
                
                # Vérifier si les robots partagent la même source.
                if sources[i] == sources[j] : 
                    nb_paires_comparables += 1
        
        # Eviter une division par 0.
        if nb_paires_total == 0 :
            return math.nan
        
        return nb_paires_comparables / nb_paires_total
