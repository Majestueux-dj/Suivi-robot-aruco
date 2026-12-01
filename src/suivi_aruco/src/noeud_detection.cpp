#include "suivi_aruco/noeud_detection.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <string>

#include <cv_bridge/cv_bridge.hpp>

namespace suivi_aruco
{

using std::placeholders::_1;

NoeudDetection::NoeudDetection(const rclcpp::NodeOptions & options)
: Node("detection_aruco", options),
  // les parametres sont lus directement ici : le detecteur est construit une
  // seule fois avec les bonnes valeurs (pas de pointeur ni d'objet a moitie pret)
  detecteur_(
    declare_parameter<std::string>("dictionnaire", "DICT_4X4_50"),
    static_cast<int>(declare_parameter<int64_t>("id_cible", 0)),
    declare_parameter<double>("taille_marqueur", 0.24))
{
  sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera/camera_info", 10, std::bind(&NoeudDetection::recevoir_info, this, _1));

  // QoS "capteur" (best effort) : si une image se perd on prend la suivante,
  // on ne veut surtout pas attendre une vieille image
  sub_image_ = create_subscription<sensor_msgs::msg::Image>(
    "/camera/image_raw", rclcpp::SensorDataQoS(),
    std::bind(&NoeudDetection::recevoir_image, this, _1));

  pub_pose_ = create_publisher<geometry_msgs::msg::PoseStamped>("/cible/pose", 10);
  pub_debug_ = create_publisher<sensor_msgs::msg::Image>("/cible/image_debug", 10);

  timer_stats_ =
    create_wall_timer(std::chrono::seconds(5), std::bind(&NoeudDetection::afficher_stats, this));

  RCLCPP_INFO(
    get_logger(), "Detection ArUco : id %d, marqueur de %.2f m", detecteur_.id_cible(),
    detecteur_.taille());
}

// Les abonnements, publishers et timers sont des shared_ptr : ils se liberent
// tout seuls. Je laisse juste un message pour voir l'arret dans les logs.
NoeudDetection::~NoeudDetection() { RCLCPP_INFO(get_logger(), "Arret du noeud de detection"); }

void NoeudDetection::recevoir_info(const sensor_msgs::msg::CameraInfo & msg)
{
  if (detecteur_.camera_prete()) {
    return;  // la camera ne change pas, une fois suffit
  }

  // msg.k est un tableau de 9 doubles (ligne par ligne), je le recopie dans une 3x3
  cv::Mat K(3, 3, CV_64F);
  std::ranges::copy(msg.k, K.begin<double>());
  if (K.at<double>(0, 0) == 0.0) {
    // camera_info vide : je recalcule K avec le champ de vision mis dans le SDF
    K = DetecteurAruco::matrice_camera(
      static_cast<int>(msg.width), static_cast<int>(msg.height), 1.047);
    RCLCPP_WARN(get_logger(), "camera_info sans matrice K, j'utilise fov = 1.047 rad");
  }
  cv::Mat dist;
  if (!msg.d.empty()) {
    dist = cv::Mat(msg.d, true).reshape(1, 1);
  }
  detecteur_.set_camera(K, dist);
  RCLCPP_INFO(get_logger(), "Camera %ux%u, fx = %.1f", msg.width, msg.height, K.at<double>(0, 0));
}

void NoeudDetection::recevoir_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  if (!detecteur_.camera_prete()) {
    return;  // on attend camera_info
  }
  ++nb_images_;

  cv_bridge::CvImagePtr image;
  try {
    image = cv_bridge::toCvCopy(msg, "bgr8");
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_WARN(get_logger(), "Image illisible : %s", e.what());
    return;
  }

  const auto resultat = detecteur_.detecter(image->image);

  if (resultat) {
    ++nb_detections_;
    geometry_msgs::msg::PoseStamped pose;
    pose.header = msg->header;  // meme horodatage et meme repere que l'image
    pose.pose.position.x = resultat->x;
    pose.pose.position.y = resultat->y;
    pose.pose.position.z = resultat->z;
    const auto q = DetecteurAruco::rvec_vers_quaternion(resultat->rvec);
    pose.pose.orientation.x = q[0];
    pose.pose.orientation.y = q[1];
    pose.pose.orientation.z = q[2];
    pose.pose.orientation.w = q[3];
    pub_pose_->publish(pose);
  }

  // je ne dessine que si quelqu'un regarde (rqt_image_view), sinon ca coute du CPU pour rien
  if (pub_debug_->get_subscription_count() > 0) {
    detecteur_.dessiner(image->image, resultat);
    pub_debug_->publish(*image->toImageMsg());
  }
}

void NoeudDetection::afficher_stats()
{
  if (nb_images_ > 0) {
    RCLCPP_INFO(
      get_logger(), "%d images, cible vue dans %d (%.0f %%)", nb_images_, nb_detections_,
      100.0 * nb_detections_ / nb_images_);
  }
  nb_images_ = 0;
  nb_detections_ = 0;
}

}  // namespace suivi_aruco
