# suivi_aruco

Suivi automatique d'une cible par un robot mobile guidé par caméra.

Le robot (simulé sous Gazebo) filme devant lui. Le programme détecte un marqueur ArUco dans l'image, estime sa position en 3D avec OpenCV, et commande les vitesses du robot pour qu'il reste face à la cible, à 1 m. Si la cible bouge, le robot la suit. S'il la perd, il s'arrête, puis tourne du côté où il l'a vue en dernier pour la retrouver.

Écrit en C++17 avec ROS 2 (Lyrical) et Gazebo.

L'architecture (schémas des nœuds et des topics, détection, loi de commande, états, classes C++, résultats) est expliquée dans [architecture/architecture.pdf](architecture/architecture.pdf).

## Fonctionnement

Le programme `suivi_aruco` lance trois nœuds ROS 2 dans le même processus :

- `detection_aruco` reçoit l'image de la caméra, trouve le marqueur et publie sa position sur `/cible/pose` ;
- `suivi_cible` transforme cette position en vitesses pour le robot, publiées sur `/cmd_vel` ;
- `cible_mobile` fait bouger la cible pour tester le suivi (gauche/droite, avant/arrière, ou en cercle autour du robot).

Le pont `ros_gz_bridge` fait passer les messages entre Gazebo et ROS 2 (configuration dans `config/pont.yaml`).

**Détection.** `cv::aruco::ArucoDetector` trouve les 4 coins du marqueur. La pose est calculée avec `cv::solvePnP` en mode `SOLVEPNP_IPPE_SQUARE` (fait pour un carré plan), à partir de la taille réelle du marqueur et de la matrice de la caméra reçue sur `camera_info`. On obtient la position de la cible dans le repère caméra : `z` = distance devant, `x` = décalage à droite.

**Commande.** Deux correcteurs proportionnels :

- rotation : `w = -k_ang * atan2(x, z)` pour garder la cible au centre de l'image ;
- avance : `v = k_lin * (z - distance_voulue) * cos(angle)` pour rester à la bonne distance (on avance moins vite quand la cible n'est pas en face).

Avec en plus : saturation des vitesses, rampe d'accélération (pas d'à-coups), zone morte, filtre passe-bas sur la mesure, et gestion de la perte de la cible (attente puis recherche). La commande tourne à 20 Hz sur un timer, pas à chaque image : si les images n'arrivent plus, le robot s'arrête quand même.

## Organisation du code

Les déclarations sont dans `src/suivi_aruco/include/suivi_aruco/` (un `.hpp` par classe), les implémentations dans `src/suivi_aruco/src/`, et le `main.cpp` lance les trois nœuds. Les tests GoogleTest sont dans `test/`, les paramètres et la configuration du pont dans `config/`, le fichier de lancement dans `launch/`, le monde et les modèles Gazebo dans `worlds/` et `models/`.

`DetecteurAruco` (vision) et `Suiveur` (loi de commande) ne dépendent pas de ROS : ce sont les nœuds qui les utilisent. Ça permet de les tester seuls et de les réutiliser sur un vrai robot.

Les nœuds tournent dans un `MultiThreadedExecutor` : le traitement d'image ne bloque pas la boucle de commande.

## Installation

ROS 2 Lyrical, OpenCV et `cv_bridge` doivent déjà être installés. Il faut ajouter Gazebo et le pont :

```bash
sudo apt install ros-lyrical-ros-gz
```

Après l'installation, ouvrir un nouveau terminal (ou sourcer à nouveau ROS 2). Sinon la commande `gz` n'est pas dans le `PATH` et le lancement plante avec `'NoneType' object has no attribute 'lower'`.

## Compiler et tester

Le dépôt est un workspace colcon (le paquet est dans `src/suivi_aruco`) :

```bash
git clone https://github.com/Majestueux-dj/Suivi-robot-aruco.git suivi_aruco
cd suivi_aruco
source /opt/ros/lyrical/setup.bash
colcon build
colcon test && colcon test-result --verbose
```

19 tests GoogleTest : précision de la détection sur des images de synthèse (marqueur en face, décalé, tourné, absent, mauvais id), et loi de commande (signes, saturation, rampe, perte de cible, et une simulation en boucle fermée où le robot doit finir face à la cible à 1 m).

## Lancer la simulation

Dans chaque nouveau terminal, depuis le dossier `suivi_aruco` :

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
```

Puis :

```bash
ros2 launch suivi_aruco simulation.launch.py
```

S'ouvrent Gazebo et une fenêtre avec l'image de la caméra annotée (contour du marqueur, axes, distance). Options :

```bash
ros2 launch suivi_aruco simulation.launch.py mode_cible:=cercle      # immobile, avant_arriere, lateral, cercle
ros2 launch suivi_aruco simulation.launch.py gui:=false vue:=false   # sans fenêtres
```

Pendant que ça tourne, dans un autre terminal sourcé :

```bash
ros2 topic echo /suivi/etat                       # suivi, attente ou recherche
ros2 topic echo /cible/pose                       # position de la cible vue par la caméra
ros2 param set /cible_mobile mode avant_arriere   # changer le mouvement de la cible
ros2 param set /cible_mobile vitesse 0.5          # cible plus rapide
```

Seuls les paramètres de `cible_mobile` (`mode`, `vitesse`, `periode`, `rayon`) se changent en direct. Ceux de `suivi_cible` et `detection_aruco` sont lus au démarrage : il faut modifier `config/parametres.yaml`, recompiler et relancer.

On peut aussi prendre la main sur la cible au clavier (lancer avec `mode_cible:=immobile`) :

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/cible/cmd_vel
```

Pour lancer les nœuds seuls, sans Gazebo, il faut désactiver le temps simulé, sinon le timer de commande ne démarre jamais :

```bash
ros2 run suivi_aruco suivi_aruco --ros-args --params-file install/suivi_aruco/share/suivi_aruco/config/parametres.yaml -p use_sim_time:=false
```

## Paramètres principaux

Dans `config/parametres.yaml` :

| Paramètre | Défaut | Rôle |
|---|---|---|
| `taille_marqueur` | 0.24 | côté du carré noir du marqueur (m) |
| `distance_voulue` | 1.0 | distance à garder avec la cible (m) |
| `k_lin`, `k_ang` | 0.8, 1.5 | gains des correcteurs |
| `v_max`, `w_max` | 0.5, 1.2 | vitesses max (m/s, rad/s) |
| `filtre` | 0.5 | lissage de la mesure (0 = aucun) |
| `delai_perte`, `delai_recherche` | 0.5, 2.0 | temps avant arrêt / avant recherche (s) |
