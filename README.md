# VA56 - Introduction à la robotique mobile

TP réalisés sur un TurtleBot3 Burger avec ROS 2.

Les TP suivent une progression : on commence par piloter le robot à la main depuis le terminal, puis on écrit des nœuds réactifs, ensuite du contrôle en boucle fermée avec de la perception, puis la cartographie, et enfin la navigation avec planification de chemin.

## TP1 - Prise en main de ROS 2 (`tp1/`)

Découverte du robot et de la ligne de commande ROS 2 : nœuds, topics, services, rqt et RViz.

- `topic.sh` : commandes de base (topic `/chat`, publication sur `/cmd_vel`, service `/sound`).
- `forward.sh` : avance de 1 m puis s'arrête.
- `left_or_right.sh` : tourne de 90° à gauche ou à droite (`./left_or_right.sh right`).
- `square.sh` : parcourt un carré de 1 m de côté.

Le robot ne revient pas exactement à sa position de départ : il n'y a aucun retour capteur (commande en boucle ouverte), donc les erreurs s'accumulent.

Topics utilisés : `/cmd_vel`.

## TP2 - Véhicules de Braitenberg (`tp2/`)

Package Python `tp2`, nœud `braitenberg_vehicle`.

- Filtrage du LiDAR et extraction de la distance minimale dans 3 secteurs (gauche, avant, droite), publiés sur `/filtered` pour RViz.
- 4 comportements élémentaires : love, explore, fear, aggressive.
- Comportements composés à partir de ces 4 comportements (sélection, priorité, mélange) : exploration prudente, suivi de mur, couloir, approche d'un obstacle, interaction, comportement libre.

Lancement :

```
ros2 run tp2 braitenberg_vehicle --ros-args -p mode:=explore
```

Valeurs possibles de `mode` : `love`, `explore`, `fear`, `aggressive`, `cautious`, `wall`, `corridor`, `approach`, `interaction`, `custom`.

Topics utilisés : `/scan`, `/filtered`, `/cmd_vel`.

## TP3 - Franchissement de porte (`tp3_ws/`)

Le robot détecte une porte avec le LiDAR et la traverse tout seul.

- `tp3_mini_move_base` : va à une pose cible grâce à TF et à un contrôle proportionnel, en 3 phases (rotation, translation, rotation). Il reçoit le but sur `/goal_pose` et publie l'état sur `/goal_status`.
- `tp3_doorway_localizer` : service `/localize_doorway`. Il passe les points du scan dans le repère `odom`, trouve le mur avec RANSAC, puis cherche le plus grand trou dans le mur, qui correspond à la porte.
- `tp3_doorway_crossing` : action `/cross_doorway`. Il appelle le service, place un point avant la porte (-0,30 m) et un point après (+0,40 m), puis les envoie à mini move_base.
- `tp3_interfaces` : message `GoalStatus`, service `LocalizeDoorway` et action `CrossDoorway`.

```
ros2 launch tp3_doorway_crossing tp3.launch.py
ros2 action send_goal /cross_doorway tp3_interfaces/action/CrossDoorway "{}" --feedback
```

## TP4 - SLAM et navigation (`turtlebot3_cartographer/`, `turtlebot3_navigation2/`)

Construction d'une carte de la salle avec Cartographer, en pilotant le robot avec teleop. On utilise ensuite la carte avec Nav2 : localisation AMCL (2D Pose Estimate) et envoi de buts de navigation.

La carte enregistrée se trouve dans `turtlebot3_navigation2/map/`.

## TP5 - Navigation locale avec A* (`tp5_ws/`)

- `local_mapper.py` : à chaque scan, construit une grille d'occupation locale centrée sur le robot, avec inflation des obstacles et flou gaussien. Elle est publiée sur `/map`.
- `astar.py` : algorithme A* sur cette grille, avec une heuristique euclidienne. Si le but n'est pas atteignable, il renvoie un chemin partiel vers la cellule la plus proche.
- Le planner simplifie le chemin, le publie sur `/path` et envoie les points de passage à `mini_move_base`. Il replanifie si le chemin est bloqué.

```
ros2 launch tp5_navigation tp5.launch.py
```

Le but s'envoie depuis RViz avec 2D Goal Pose.
