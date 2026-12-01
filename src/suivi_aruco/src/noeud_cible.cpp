#include "suivi_aruco/noeud_cible.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <string>

namespace suivi_aruco
{

NoeudCible::NoeudCible(const rclcpp::NodeOptions & options)
: Node("cible_mobile", options),
  pub_(create_publisher<geometry_msgs::msg::Twist>("/cible/cmd_vel", 10))
{
  declare_parameter<std::string>("mode", "lateral");
  declare_parameter<double>("vitesse", 0.25);  // m/s max
  declare_parameter<double>("periode", 12.0);  // s pour un aller-retour
  declare_parameter<double>("rayon", 1.5);     // m, pour le mode cercle

  timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::milliseconds(50), std::bind(&NoeudCible::boucle, this));

  RCLCPP_INFO(get_logger(), "Cible en mode %s", get_parameter("mode").as_string().c_str());
}

NoeudCible::~NoeudCible() { RCLCPP_INFO(get_logger(), "Arret du noeud de la cible"); }

void NoeudCible::boucle()
{
  double t = now().seconds();
  if (!demarre_) {
    t0_ = t;
    demarre_ = true;
  }
  t -= t0_;

  // lus a chaque tour pour pouvoir les changer en direct avec ros2 param set
  const std::string mode = get_parameter("mode").as_string();
  const double vitesse = get_parameter("vitesse").as_double();
  const double periode = get_parameter("periode").as_double();
  const double rayon = get_parameter("rayon").as_double();
  const double phase = 2.0 * M_PI * t / periode;

  // VelocityControl prend les vitesses dans le repere de la cible.
  // En aller-retour et lateral, elle ne tourne pas sur elle-meme.
  geometry_msgs::msg::Twist cmd;
  if (mode == "avant_arriere") {
    cmd.linear.x = vitesse * std::sin(phase);
  } else if (mode == "lateral") {
    cmd.linear.y = vitesse * std::sin(phase);
  } else if (mode == "cercle") {
    // Au debut je faisais juste un cercle sans tourner la cible : elle finissait
    // a cote du robot, le marqueur vu par la tranche, et le robot la perdait.
    // Maintenant elle tourne autour d'un point a `rayon` devant elle, en gardant
    // le marqueur tourne vers ce point (donc vers le robot, a peu pres).
    if (rayon > 0.0) {
      cmd.linear.y = vitesse;
      cmd.angular.z = vitesse / rayon;
    }
  }
  // "immobile" ou mode inconnu : Twist a zero
  pub_->publish(cmd);
}

}  // namespace suivi_aruco
