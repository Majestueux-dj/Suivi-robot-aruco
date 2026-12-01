// Tests de la loi de commande (classe Suiveur).

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "suivi_aruco/suiveur.hpp"

using suivi_aruco::Commande;
using suivi_aruco::Etat;
using suivi_aruco::Parametres;
using suivi_aruco::Suiveur;

namespace
{

// Donne la meme mesure pendant `duree` secondes et retourne la derniere commande
Commande regime_permanent(Suiveur & s, double x, double z, double duree = 3.0)
{
  const double dt = 0.05;
  const auto nb_pas = static_cast<int>(duree / dt);
  Commande c;
  for (int i = 0; i < nb_pas; ++i) {
    const double t = i * dt;
    s.mesure(x, z, t);
    c = s.commande(t, dt);
  }
  return c;
}

}  // namespace

TEST(Suiveur, CibleBienPlacee)
{
  Suiveur s;
  const Commande c = regime_permanent(s, 0.0, 1.0);
  EXPECT_EQ(c.etat, Etat::Suivi);
  EXPECT_NEAR(c.v, 0.0, 1e-6);
  EXPECT_NEAR(c.w, 0.0, 1e-6);
}

TEST(Suiveur, CibleLoinOnAvance)
{
  Suiveur s;
  const Commande c = regime_permanent(s, 0.0, 1.5);
  EXPECT_GT(c.v, 0.0);
  EXPECT_NEAR(c.w, 0.0, 1e-6);
}

TEST(Suiveur, CibleTropPresOnRecule)
{
  Suiveur s;
  EXPECT_LT(regime_permanent(s, 0.0, 0.6).v, 0.0);
}

TEST(Suiveur, CibleADroiteOnTourneADroite)
{
  Suiveur s;
  EXPECT_LT(regime_permanent(s, 0.4, 1.0).w, 0.0);  // en ROS, droite = w negatif
}

TEST(Suiveur, Saturation)
{
  Suiveur s;
  const Commande c = regime_permanent(s, -5.0, 10.0);
  EXPECT_LE(std::abs(c.v), s.parametres().v_max + 1e-9);
  EXPECT_LE(std::abs(c.w), s.parametres().w_max + 1e-9);
}

TEST(Suiveur, Rampe)
{
  // cible d'un coup tres loin : la vitesse ne doit pas sauter au max en un pas
  Suiveur s;
  s.mesure(0.0, 5.0, 0.0);
  const Commande c = s.commande(0.0, 0.05);
  EXPECT_LE(c.v, s.parametres().acc_lin_max * 0.05 + 1e-9);
}

TEST(Suiveur, PerteAttenteEtRecherche)
{
  Suiveur s;
  regime_permanent(s, 0.3, 1.0, 1.0);  // vue a droite, puis plus rien
  const double t0 = s.temps_derniere_mesure();

  EXPECT_EQ(s.commande(t0 + 1.0, 0.05).etat, Etat::Attente);

  Commande c;
  for (int i = 0; i < 100; ++i) {  // on laisse le temps a la rampe
    c = s.commande(t0 + 3.0 + i * 0.05, 0.05);
  }
  EXPECT_EQ(c.etat, Etat::Recherche);
  EXPECT_NEAR(c.v, 0.0, 1e-6);
  EXPECT_LT(c.w, 0.0);  // disparue a droite -> on cherche a droite
}

TEST(Suiveur, Accesseurs)
{
  Suiveur s;
  s.set_distance_voulue(1.8);
  EXPECT_DOUBLE_EQ(s.distance_voulue(), 1.8);
  EXPECT_THROW(s.set_distance_voulue(-1.0), std::invalid_argument);
  EXPECT_FALSE(s.a_une_mesure());
  s.mesure(0.0, 1.0, 0.0);
  EXPECT_TRUE(s.a_une_mesure());
  s.reinitialiser();
  EXPECT_FALSE(s.a_une_mesure());
}

TEST(Suiveur, ParametresInvalides)
{
  Parametres p;
  p.filtre = 1.5;
  EXPECT_THROW(Suiveur{p}, std::invalid_argument);
  p = Parametres();
  p.delai_recherche = 0.1;  // plus petit que delai_perte
  EXPECT_THROW(Suiveur{p}, std::invalid_argument);
}

TEST(Suiveur, BoucleFermee)
{
  // simulation 2D simple : le robot doit finir face a la cible, a 1 m
  Suiveur s;
  double rx = 0.0;
  double ry = 0.0;
  double cap = 0.0;
  const double cx = 2.5;
  const double cy = 1.0;
  const double dt = 0.05;
  for (int i = 0; i < 400; ++i) {  // 20 s
    const double t = i * dt;
    // position de la cible vue par la camera (x a droite, z devant)
    const double dx = cx - rx;
    const double dy = cy - ry;
    const double z = dx * std::cos(cap) + dy * std::sin(cap);
    const double x = dx * std::sin(cap) - dy * std::cos(cap);
    s.mesure(x, z, t);
    const Commande c = s.commande(t, dt);
    rx += c.v * std::cos(cap) * dt;
    ry += c.v * std::sin(cap) * dt;
    cap += c.w * dt;
  }
  EXPECT_NEAR(std::hypot(cx - rx, cy - ry), 1.0, 0.05);
  EXPECT_NEAR(std::atan2(cy - ry, cx - rx) - cap, 0.0, 3.0 * M_PI / 180.0);
}
