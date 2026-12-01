// Programme principal : lance les trois noeuds dans le meme processus.
//
//   detection_aruco  camera -> pose de la cible
//   suivi_cible      pose de la cible -> /cmd_vel
//   cible_mobile     fait bouger la cible dans Gazebo
//
// J'utilise un executeur multi-thread : la detection (traitement d'image, le
// plus lourd) ne bloque pas la boucle de commande. Les callbacks d'un meme
// noeud restent executes un par un (groupe par defaut), donc pas de mutex
// a mettre dans les noeuds.

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "suivi_aruco/noeud_cible.hpp"
#include "suivi_aruco/noeud_detection.hpp"
#include "suivi_aruco/noeud_suivi.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code_retour = 0;

  try {
    // les noeuds sont crees dans ce bloc : ils sont detruits a la sortie du
    // bloc, avant rclcpp::shutdown()
    auto detection = std::make_shared<suivi_aruco::NoeudDetection>();
    auto suivi = std::make_shared<suivi_aruco::NoeudSuivi>();
    auto cible = std::make_shared<suivi_aruco::NoeudCible>();

    rclcpp::executors::MultiThreadedExecutor executeur;
    executeur.add_node(detection);
    executeur.add_node(suivi);
    executeur.add_node(cible);
    executeur.spin();  // jusqu'a Ctrl+C
  } catch (const std::exception & e) {
    // par exemple un parametre faux (dictionnaire inconnu, taille negative...)
    RCLCPP_FATAL(rclcpp::get_logger("suivi_aruco"), "Erreur : %s", e.what());
    code_retour = 1;
  }

  rclcpp::shutdown();
  return code_retour;
}
