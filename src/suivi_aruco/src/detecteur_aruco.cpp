#include "suivi_aruco/detecteur_aruco.hpp"

#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>

namespace suivi_aruco
{

namespace
{

// je ne mets que les dictionnaires dont j'ai besoin, on pourra en ajouter
cv::aruco::PredefinedDictionaryType dictionnaire_depuis_nom(const std::string & nom)
{
  static const std::map<std::string, cv::aruco::PredefinedDictionaryType> table = {
    {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
    {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
    {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
    {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
  };
  const auto it = table.find(nom);
  if (it == table.end()) {
    throw std::invalid_argument("dictionnaire ArUco inconnu : " + nom);
  }
  return it->second;
}

cv::aruco::DetectorParameters parametres_detection()
{
  cv::aruco::DetectorParameters p;
  // affinage des coins au sous-pixel : la pose tremble beaucoup moins
  p.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  return p;
}

}  // namespace

DetecteurAruco::DetecteurAruco(const std::string & nom_dictionnaire, int id_cible, double taille)
: detecteur_(
    cv::aruco::getPredefinedDictionary(dictionnaire_depuis_nom(nom_dictionnaire)),
    parametres_detection()),
  id_cible_(id_cible),
  taille_(taille)
{
  // je passe par les setters pour que les verifications soient au meme endroit
  set_id_cible(id_cible);
  set_taille(taille);
}

// Rien a liberer a la main : cv::Mat et ArucoDetector liberent leur memoire
// tout seuls (RAII). Le destructeur est quand meme ecrit pour etre explicite.
DetecteurAruco::~DetecteurAruco() = default;

int DetecteurAruco::id_cible() const { return id_cible_; }

void DetecteurAruco::set_id_cible(int id)
{
  if (id < 0) {
    throw std::invalid_argument("l'id du marqueur doit etre positif");
  }
  id_cible_ = id;
}

double DetecteurAruco::taille() const { return taille_; }

void DetecteurAruco::set_taille(double taille)
{
  if (taille <= 0.0) {
    throw std::invalid_argument("la taille du marqueur doit etre > 0");
  }
  taille_ = taille;
}

bool DetecteurAruco::camera_prete() const { return camera_prete_; }

void DetecteurAruco::set_camera(const cv::Mat & K, const cv::Mat & dist)
{
  if (K.rows != 3 || K.cols != 3) {
    throw std::invalid_argument("la matrice K doit etre 3x3");
  }
  // clone() : je garde ma propre copie, sinon cv::Mat partage les donnees
  K_ = K.clone();
  dist_ = dist.empty() ? cv::Mat::zeros(1, 5, CV_64F) : dist.clone();
  camera_prete_ = true;
}

const cv::Mat & DetecteurAruco::K() const { return K_; }

std::optional<Detection> DetecteurAruco::detecter(const cv::Mat & image) const
{
  if (!camera_prete_ || image.empty()) {
    return std::nullopt;
  }

  cv::Mat gris;
  if (image.channels() == 3) {
    cv::cvtColor(image, gris, cv::COLOR_BGR2GRAY);
  } else {
    gris = image;
  }

  std::vector<std::vector<cv::Point2f>> coins;
  std::vector<int> ids;
  detecteur_.detectMarkers(gris, coins, ids);

  for (std::size_t i = 0; i < ids.size(); ++i) {
    if (ids[i] != id_cible_) {
      continue;
    }
    // estimatePoseSingleMarkers n'existe plus depuis OpenCV 4.7, donc solvePnP.
    // IPPE_SQUARE est fait pour un carre plan, c'est le plus precis ici.
    cv::Vec3d rvec;
    cv::Vec3d tvec;
    const bool ok = cv::solvePnP(
      points_marqueur(taille_), coins[i], K_, dist_, rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE);
    if (!ok) {
      return std::nullopt;
    }

    Detection d;
    d.x = tvec[0];
    d.y = tvec[1];
    d.z = tvec[2];
    d.distance = cv::norm(tvec);
    d.angle = std::atan2(d.x, d.z);
    d.rvec = rvec;
    d.tvec = tvec;
    d.coins = coins[i];
    return d;
  }
  return std::nullopt;
}

void DetecteurAruco::dessiner(cv::Mat & image, const std::optional<Detection> & resultat) const
{
  if (!resultat) {
    cv::putText(
      image, "cible perdue", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
      cv::Scalar(0, 0, 255), 2);
    return;
  }
  const std::vector<std::vector<cv::Point2f>> contour{resultat->coins};
  cv::aruco::drawDetectedMarkers(image, contour);
  cv::drawFrameAxes(
    image, K_, dist_, resultat->rvec, resultat->tvec, static_cast<float>(taille_ / 2));

  const double degres = resultat->angle * 180.0 / CV_PI;
  std::ostringstream texte_flux;
  texte_flux << std::fixed << std::setprecision(2) << "d=" << resultat->z
             << " m  angle=" << std::setprecision(1) << degres << " deg";
  const std::string texte = texte_flux.str();
  // texte noir epais puis blanc fin par dessus, lisible sur tous les fonds
  cv::putText(
    image, texte, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 0), 3);
  cv::putText(
    image, texte, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 1);
}

std::vector<cv::Point3f> DetecteurAruco::points_marqueur(double taille)
{
  // ordre impose par IPPE_SQUARE, le meme que les coins de detectMarkers :
  // haut-gauche, haut-droite, bas-droite, bas-gauche (y vers le haut)
  const auto m = static_cast<float>(taille / 2.0);
  return {{-m, m, 0.0F}, {m, m, 0.0F}, {m, -m, 0.0F}, {-m, -m, 0.0F}};
}

cv::Mat DetecteurAruco::matrice_camera(int largeur, int hauteur, double fov_horizontal)
{
  const double f = (largeur / 2.0) / std::tan(fov_horizontal / 2.0);
  // K = [f 0 cx ; 0 f cy ; 0 0 1], centre optique au milieu de l'image
  // (pas appelee K pour ne pas cacher l'accesseur K())
  cv::Mat matrice = cv::Mat::eye(3, 3, CV_64F);
  matrice.at<double>(0, 0) = f;
  matrice.at<double>(1, 1) = f;
  matrice.at<double>(0, 2) = largeur / 2.0;
  matrice.at<double>(1, 2) = hauteur / 2.0;
  return matrice;
}

std::array<double, 4> DetecteurAruco::rvec_vers_quaternion(const cv::Vec3d & rvec)
{
  cv::Matx33d R;
  cv::Rodrigues(rvec, R);

  // methode classique matrice -> quaternion, on prend la branche la plus stable
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 0.0;
  const double trace = R(0, 0) + R(1, 1) + R(2, 2);
  if (trace > 0.0) {
    const double s = 0.5 / std::sqrt(trace + 1.0);
    w = 0.25 / s;
    x = (R(2, 1) - R(1, 2)) * s;
    y = (R(0, 2) - R(2, 0)) * s;
    z = (R(1, 0) - R(0, 1)) * s;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double s = 2.0 * std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2));
    w = (R(2, 1) - R(1, 2)) / s;
    x = 0.25 * s;
    y = (R(0, 1) + R(1, 0)) / s;
    z = (R(0, 2) + R(2, 0)) / s;
  } else if (R(1, 1) > R(2, 2)) {
    const double s = 2.0 * std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2));
    w = (R(0, 2) - R(2, 0)) / s;
    x = (R(0, 1) + R(1, 0)) / s;
    y = 0.25 * s;
    z = (R(1, 2) + R(2, 1)) / s;
  } else {
    const double s = 2.0 * std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1));
    w = (R(1, 0) - R(0, 1)) / s;
    x = (R(0, 2) + R(2, 0)) / s;
    y = (R(1, 2) + R(2, 1)) / s;
    z = 0.25 * s;
  }
  return {x, y, z, w};
}

}  // namespace suivi_aruco
