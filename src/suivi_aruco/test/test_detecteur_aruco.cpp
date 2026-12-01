// Tests du DetecteurAruco sans Gazebo : je fabrique une image ou le marqueur est
// place a une position connue (projection avec la matrice de la camera), puis
// je verifie que la pose estimee est la bonne.

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>

#include "suivi_aruco/detecteur_aruco.hpp"

using suivi_aruco::DetecteurAruco;
using suivi_aruco::Detection;

namespace
{

constexpr int kLargeur = 640;
constexpr int kHauteur = 480;
constexpr double kFov = 1.047;  // meme camera que dans le SDF
constexpr double kTaille = 0.24;

double radians(double degres) { return degres * CV_PI / 180.0; }

// Image 640x480 avec le marqueur a la position tvec (repere camera)
cv::Mat image_synthetique(const cv::Vec3d & tvec, double lacet = 0.0, int id = 0)
{
  const auto dico = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  cv::Mat marqueur;
  dico.generateImageMarker(id, 200, marqueur);
  const int marge = 40;  // zone blanche autour, obligatoire pour la detection
  cv::Mat planche;
  cv::copyMakeBorder(
    marqueur, planche, marge, marge, marge, marge, cv::BORDER_CONSTANT, cv::Scalar(255));
  const int n = planche.rows;

  // coins de la planche entiere en 3D (repere du marqueur, y vers le haut)
  const double h = kTaille / 2.0 * n / 200.0;
  const std::vector<cv::Point3d> coins_3d{{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};

  // marqueur face a la camera = rotation de 180 deg autour de x, plus un lacet eventuel
  cv::Matx33d R_face;
  cv::Matx33d R_lacet;
  cv::Rodrigues(cv::Vec3d(CV_PI, 0, 0), R_face);
  cv::Rodrigues(cv::Vec3d(0, lacet, 0), R_lacet);
  cv::Vec3d rvec;
  cv::Rodrigues(R_face * R_lacet, rvec);

  const cv::Mat K = DetecteurAruco::matrice_camera(kLargeur, kHauteur, kFov);
  std::vector<cv::Point2d> coins_2d;
  cv::projectPoints(coins_3d, rvec, tvec, K, cv::noArray(), coins_2d);

  const std::vector<cv::Point2f> src{
    {0, 0},
    {static_cast<float>(n - 1), 0},
    {static_cast<float>(n - 1), static_cast<float>(n - 1)},
    {0, static_cast<float>(n - 1)}};
  std::vector<cv::Point2f> dst(coins_2d.begin(), coins_2d.end());
  const cv::Mat H = cv::getPerspectiveTransform(src, dst);

  cv::Mat image;
  cv::warpPerspective(
    planche, image, H, cv::Size(kLargeur, kHauteur), cv::INTER_LINEAR, cv::BORDER_CONSTANT,
    cv::Scalar(128));
  return image;
}

DetecteurAruco detecteur_pret()
{
  DetecteurAruco d("DICT_4X4_50", 0, kTaille);
  d.set_camera(DetecteurAruco::matrice_camera(kLargeur, kHauteur, kFov), cv::Mat());
  return d;
}

// Detecte le marqueur et fait echouer le test s'il n'est pas trouve
Detection doit_detecter(const cv::Mat & image)
{
  const auto res = detecteur_pret().detecter(image);
  if (!res.has_value()) {
    ADD_FAILURE() << "marqueur non detecte";
    return Detection{};
  }
  return *res;
}

}  // namespace

TEST(DetecteurAruco, MarqueurEnFace)
{
  const Detection d = doit_detecter(image_synthetique({0.0, 0.0, 1.5}));
  EXPECT_NEAR(d.z, 1.5, 0.03);  // moins de 2 % d'erreur
  EXPECT_NEAR(d.x, 0.0, 0.02);
  EXPECT_NEAR(d.angle, 0.0, radians(1));
}

TEST(DetecteurAruco, MarqueurADroite)
{
  const Detection d = doit_detecter(image_synthetique({0.3, 0.0, 2.0}));
  EXPECT_NEAR(d.z, 2.0, 0.04);
  EXPECT_NEAR(d.x, 0.3, 0.03);
  EXPECT_GT(d.angle, 0.0);  // a droite = angle positif
}

TEST(DetecteurAruco, MarqueurTourne)
{
  // panneau tourne de 30 deg : la position doit rester bonne
  const Detection d = doit_detecter(image_synthetique({-0.2, 0.05, 1.2}, radians(30)));
  EXPECT_NEAR(d.z, 1.2, 0.03);
  EXPECT_NEAR(d.x, -0.2, 0.02);
}

TEST(DetecteurAruco, PasDeMarqueur)
{
  const cv::Mat vide(kHauteur, kLargeur, CV_8UC1, cv::Scalar(128));
  EXPECT_FALSE(detecteur_pret().detecter(vide).has_value());
}

TEST(DetecteurAruco, MauvaisId)
{
  // un autre marqueur dans l'image ne doit pas etre pris pour la cible
  EXPECT_FALSE(detecteur_pret().detecter(image_synthetique({0.0, 0.0, 1.5}, 0.0, 7)).has_value());
}

TEST(DetecteurAruco, RienSansCamera)
{
  const DetecteurAruco d("DICT_4X4_50", 0, kTaille);
  EXPECT_FALSE(d.camera_prete());
  EXPECT_FALSE(d.detecter(image_synthetique({0.0, 0.0, 1.5})).has_value());
}

TEST(DetecteurAruco, ParametresInvalides)
{
  EXPECT_THROW(DetecteurAruco("DICT_PAS_BON", 0, kTaille), std::invalid_argument);
  EXPECT_THROW(DetecteurAruco("DICT_4X4_50", 0, -1.0), std::invalid_argument);
  EXPECT_THROW(DetecteurAruco("DICT_4X4_50", -3, kTaille), std::invalid_argument);
}

TEST(DetecteurAruco, CopieIndependante)
{
  // la copie doit avoir sa propre camera (set_camera fait un clone)
  DetecteurAruco a = detecteur_pret();
  const DetecteurAruco b = a;
  a.set_camera(DetecteurAruco::matrice_camera(320, 240, kFov), cv::Mat());
  EXPECT_DOUBLE_EQ(b.K().at<double>(0, 2), kLargeur / 2.0);
}

TEST(DetecteurAruco, QuaternionUnitaire)
{
  const auto q = DetecteurAruco::rvec_vers_quaternion(cv::Vec3d(0.3, -1.2, 2.5));
  EXPECT_NEAR(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], 1.0, 1e-9);
}
