// Classe DetecteurAruco : trouve un marqueur ArUco dans une image et estime sa pose.
// C'est l'algorithme de vision, utilise par le noeud ROS 2 NoeudDetection.
// Je l'ai garde independant de ROS (que de l'OpenCV) pour pouvoir le tester
// tout seul avec GoogleTest, et le reutiliser tel quel sur un vrai robot.
//
// Repere camera (convention OpenCV) : x vers la droite, y vers le bas, z devant.
// Pour la cible : z = distance devant le robot, x = decalage a droite.

#ifndef SUIVI_ARUCO__DETECTEUR_ARUCO_HPP_
#define SUIVI_ARUCO__DETECTEUR_ARUCO_HPP_

#include <array>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

namespace suivi_aruco
{

// Resultat d'une detection (simple structure de donnees, tout est public)
struct Detection
{
  double x = 0.0;  // position du centre du marqueur dans le repere camera (m)
  double y = 0.0;
  double z = 0.0;
  double distance = 0.0;  // distance camera -> marqueur (m)
  double angle = 0.0;     // angle horizontal (rad), positif = cible a droite
  cv::Vec3d rvec;         // orientation (vecteur de Rodrigues)
  cv::Vec3d tvec;         // position
  std::vector<cv::Point2f> coins;
};

class DetecteurAruco
{
public:
  // Constructeur. nom_dictionnaire : "DICT_4X4_50", "DICT_5X5_100", "DICT_6X6_250"
  // ou "DICT_ARUCO_ORIGINAL". taille : cote du carre noir en metres.
  // Lance std::invalid_argument si le dictionnaire ou la taille ne vont pas.
  DetecteurAruco(const std::string & nom_dictionnaire, int id_cible, double taille);

  // Destructeur
  ~DetecteurAruco();

  // Regle des cinq : comme le destructeur est declare, je dis explicitement
  // que la copie et le deplacement par defaut conviennent (cv::Mat gere sa memoire)
  DetecteurAruco(const DetecteurAruco &) = default;
  DetecteurAruco & operator=(const DetecteurAruco &) = default;
  DetecteurAruco(DetecteurAruco &&) noexcept = default;
  DetecteurAruco & operator=(DetecteurAruco &&) noexcept = default;

  // accesseurs
  [[nodiscard]] int id_cible() const;
  void set_id_cible(int id);
  [[nodiscard]] double taille() const;
  void set_taille(double taille);
  [[nodiscard]] bool camera_prete() const;

  // Parametres de la camera (matrice K et distorsion), a donner avant detecter()
  void set_camera(const cv::Mat & K, const cv::Mat & dist);
  [[nodiscard]] const cv::Mat & K() const;

  // Cherche le marqueur id_cible. std::nullopt s'il n'est pas dans l'image
  // (ou si la camera n'est pas encore configuree).
  [[nodiscard]] std::optional<Detection> detecter(const cv::Mat & image) const;

  // Dessine le contour, les axes et la distance sur l'image (debug)
  void dessiner(cv::Mat & image, const std::optional<Detection> & resultat) const;

  // fonctions utilitaires (static : pas besoin d'objet)
  // Coins du marqueur dans son repere, dans l'ordre de SOLVEPNP_IPPE_SQUARE
  static std::vector<cv::Point3f> points_marqueur(double taille);
  // Matrice K d'une camera parfaite (comme celle de Gazebo)
  static cv::Mat matrice_camera(int largeur, int hauteur, double fov_horizontal);
  // Vecteur de Rodrigues -> quaternion {x, y, z, w} pour ROS
  static std::array<double, 4> rvec_vers_quaternion(const cv::Vec3d & rvec);

private:
  cv::aruco::ArucoDetector detecteur_;
  int id_cible_;
  double taille_;
  cv::Mat K_;
  cv::Mat dist_;
  bool camera_prete_{false};
};

}  // namespace suivi_aruco

#endif  // SUIVI_ARUCO__DETECTEUR_ARUCO_HPP_
