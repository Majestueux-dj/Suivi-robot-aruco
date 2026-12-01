// Noeud de detection : il recoit les images de la camera (/camera/image_raw et
// /camera/camera_info) et publie la pose de la cible sur /cible/pose, dans le
// repere camera. Il publie aussi l'image annotee sur /cible/image_debug, mais
// seulement si quelqu'un l'ecoute.

#ifndef SUIVI_ARUCO__NOEUD_DETECTION_HPP_
#define SUIVI_ARUCO__NOEUD_DETECTION_HPP_

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "suivi_aruco/detecteur_aruco.hpp"

namespace suivi_aruco
{

class NoeudDetection : public rclcpp::Node
{
public:
  explicit NoeudDetection(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~NoeudDetection() override;

  // Un noeud ne se copie pas et ne se deplace pas : on le partage avec un shared_ptr
  NoeudDetection(const NoeudDetection &) = delete;
  NoeudDetection & operator=(const NoeudDetection &) = delete;
  NoeudDetection(NoeudDetection &&) = delete;
  NoeudDetection & operator=(NoeudDetection &&) = delete;

private:
  void recevoir_info(const sensor_msgs::msg::CameraInfo & msg);
  void recevoir_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg);
  void afficher_stats();

  DetecteurAruco detecteur_;
  int nb_images_{0};
  int nb_detections_{0};

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_;
  rclcpp::TimerBase::SharedPtr timer_stats_;
};

}  // namespace suivi_aruco

#endif  // SUIVI_ARUCO__NOEUD_DETECTION_HPP_
