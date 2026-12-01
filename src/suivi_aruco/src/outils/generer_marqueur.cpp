// Outil a part (pas un noeud ROS) : genere l'image du marqueur utilisee comme
// texture dans Gazebo.
//
//   ros2 run suivi_aruco generer_marqueur 0 aruco_0.png
//
// L'image fait 600x600 : le carre noir fait 480 px et il y a une bande blanche
// de 60 px autour (sans elle la detection ne marche pas). Dans Gazebo la
// texture est posee sur un carre de 0.30 m, donc le carre noir fait
// 0.30 * 480 / 600 = 0.24 m : c'est le parametre taille_marqueur.

#include <cstdlib>
#include <iostream>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>

int main(int argc, char ** argv)
{
  const int id = argc > 1 ? std::atoi(argv[1]) : 0;
  const std::string sortie = argc > 2 ? argv[2] : "aruco_0.png";

  const auto dico = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  if (id < 0 || id >= dico.bytesList.rows) {
    std::cerr << "id invalide (0 a " << dico.bytesList.rows - 1 << ")\n";
    return 1;
  }

  cv::Mat marqueur;
  dico.generateImageMarker(id, 480, marqueur);
  cv::Mat image;
  cv::copyMakeBorder(marqueur, image, 60, 60, 60, 60, cv::BORDER_CONSTANT, cv::Scalar(255));

  if (!cv::imwrite(sortie, image)) {
    std::cerr << "impossible d'ecrire " << sortie << '\n';
    return 1;
  }
  std::cout << "Marqueur " << id << " enregistre dans " << sortie << " (" << image.cols << "x"
            << image.rows << ")\n";
  return 0;
}
