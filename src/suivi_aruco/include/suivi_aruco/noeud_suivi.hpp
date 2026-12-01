// Noeud de suivi : il lit la pose de la cible sur /cible/pose et publie les
// vitesses du robot sur /cmd_vel, et l'etat (suivi, attente, recherche) sur
// /suivi/etat.
//
// La commande est calculee a frequence fixe (timer) et pas a chaque image,
// comme ca le robot s'arrete meme si plus aucune image n'arrive.

#ifndef SUIVI_ARUCO__NOEUD_SUIVI_HPP_
#define SUIVI_ARUCO__NOEUD_SUIVI_HPP_

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "suivi_aruco/suiveur.hpp"

namespace suivi_aruco
{

class NoeudSuivi : public rclcpp::Node
{
public:
  explicit NoeudSuivi(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~NoeudSuivi() override;

  NoeudSuivi(const NoeudSuivi &) = delete;
  NoeudSuivi & operator=(const NoeudSuivi &) = delete;
  NoeudSuivi(NoeudSuivi &&) = delete;
  NoeudSuivi & operator=(NoeudSuivi &&) = delete;

  // Envoie des vitesses nulles
  void arreter_robot();

private:
  Parametres lire_parametres();
  void recevoir_pose(const geometry_msgs::msg::PoseStamped & msg);
  void boucle();

  Suiveur suiveur_;
  bool premier_tour_{true};
  double t_precedent_{0.0};
  bool etat_connu_{false};
  Etat dernier_etat_{Etat::Attente};

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_etat_;
  rclcpp::TimerBase::SharedPtr timer_;
  // fonction appelee juste avant l'arret de ROS (Ctrl+C) pour stopper le robot
  rclcpp::PreShutdownCallbackHandle handle_arret_;
};

}  // namespace suivi_aruco

#endif  // SUIVI_ARUCO__NOEUD_SUIVI_HPP_
