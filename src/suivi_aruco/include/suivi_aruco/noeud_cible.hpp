// Fait bouger la cible dans Gazebo pour tester le suivi, en publiant sur
// /cible/cmd_vel (le pont ros_gz le renvoie vers Gazebo).
// Le parametre "mode" vaut immobile, avant_arriere, lateral ou cercle, et on
// peut le changer en direct : ros2 param set /cible_mobile mode cercle

#ifndef SUIVI_ARUCO__NOEUD_CIBLE_HPP_
#define SUIVI_ARUCO__NOEUD_CIBLE_HPP_

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

namespace suivi_aruco
{

class NoeudCible : public rclcpp::Node
{
public:
  explicit NoeudCible(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~NoeudCible() override;

  NoeudCible(const NoeudCible &) = delete;
  NoeudCible & operator=(const NoeudCible &) = delete;
  NoeudCible(NoeudCible &&) = delete;
  NoeudCible & operator=(NoeudCible &&) = delete;

private:
  void boucle();

  bool demarre_{false};
  double t0_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace suivi_aruco

#endif  // SUIVI_ARUCO__NOEUD_CIBLE_HPP_
