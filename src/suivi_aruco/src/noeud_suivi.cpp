#include "suivi_aruco/noeud_suivi.hpp"

#include <chrono>
#include <cstdio>
#include <functional>

namespace suivi_aruco
{

using std::placeholders::_1;

NoeudSuivi::NoeudSuivi(const rclcpp::NodeOptions & options)
: Node("suivi_cible", options), suiveur_(lire_parametres())
{
  const double frequence = declare_parameter<double>("frequence", 20.0);

  sub_pose_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/cible/pose", 10, std::bind(&NoeudSuivi::recevoir_pose, this, _1));
  pub_cmd_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  pub_etat_ = create_publisher<std_msgs::msg::String>("/suivi/etat", 10);

  // le timer suit l'horloge du noeud : avec use_sim_time c'est le temps de Gazebo
  timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::duration<double>(1.0 / frequence),
    std::bind(&NoeudSuivi::boucle, this));

  // Ctrl+C : ROS appelle cette fonction AVANT de tout couper, c'est le dernier
  // moment ou on peut encore publier pour arreter le robot
  handle_arret_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [this]() { arreter_robot(); });

  RCLCPP_INFO(get_logger(), "Suivi a %.2f m de la cible", suiveur_.distance_voulue());
}

NoeudSuivi::~NoeudSuivi()
{
  // un destructeur ne doit jamais laisser sortir d'exception (sinon std::terminate),
  // donc tout est dans un try
  try {
    // on retire la fonction d'arret : apres la destruction elle pointerait sur un
    // objet qui n'existe plus
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(handle_arret_);
    // si ROS tourne encore (noeud detruit avant la fin), j'arrete le robot moi-meme
    if (rclcpp::ok()) {
      arreter_robot();
    }
  } catch (...) {
    // trop tard pour corriger quoi que ce soit, je le signale juste
    // (fputs ne lance pas d'exception, contrairement aux logs ROS)
    std::fputs("NoeudSuivi : erreur pendant l'arret du robot\n", stderr);
  }
}

Parametres NoeudSuivi::lire_parametres()
{
  // toutes les valeurs par defaut viennent de la structure Parametres
  const Parametres d;
  Parametres p;
  p.distance_voulue = declare_parameter<double>("distance_voulue", d.distance_voulue);
  p.k_lin = declare_parameter<double>("k_lin", d.k_lin);
  p.k_ang = declare_parameter<double>("k_ang", d.k_ang);
  p.v_max = declare_parameter<double>("v_max", d.v_max);
  p.w_max = declare_parameter<double>("w_max", d.w_max);
  p.acc_lin_max = declare_parameter<double>("acc_lin_max", d.acc_lin_max);
  p.acc_ang_max = declare_parameter<double>("acc_ang_max", d.acc_ang_max);
  p.zone_morte_distance = declare_parameter<double>("zone_morte_distance", d.zone_morte_distance);
  p.zone_morte_angle = declare_parameter<double>("zone_morte_angle", d.zone_morte_angle);
  p.filtre = declare_parameter<double>("filtre", d.filtre);
  p.delai_perte = declare_parameter<double>("delai_perte", d.delai_perte);
  p.delai_recherche = declare_parameter<double>("delai_recherche", d.delai_recherche);
  p.w_recherche = declare_parameter<double>("w_recherche", d.w_recherche);
  return p;
}

void NoeudSuivi::arreter_robot()
{
  pub_cmd_->publish(geometry_msgs::msg::Twist());  // Twist vide = vitesses a zero
}

void NoeudSuivi::recevoir_pose(const geometry_msgs::msg::PoseStamped & msg)
{
  suiveur_.mesure(msg.pose.position.x, msg.pose.position.z, now().seconds());
}

void NoeudSuivi::boucle()
{
  const double t = now().seconds();
  const double dt = premier_tour_ ? 0.0 : t - t_precedent_;
  premier_tour_ = false;
  t_precedent_ = t;

  const Commande c = suiveur_.commande(t, dt);
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = c.v;
  cmd.angular.z = c.w;
  pub_cmd_->publish(cmd);

  if (!etat_connu_ || c.etat != dernier_etat_) {
    RCLCPP_INFO(get_logger(), "Etat : %s", nom_etat(c.etat));
    dernier_etat_ = c.etat;
    etat_connu_ = true;
  }
  std_msgs::msg::String etat;
  etat.data = nom_etat(c.etat);
  pub_etat_->publish(etat);
}

}  // namespace suivi_aruco
