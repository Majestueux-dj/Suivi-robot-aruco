// Classe Suiveur : loi de commande pour rester face a la cible a distance constante.
// Utilisee par le noeud ROS 2 NoeudSuivi, qui lui donne les mesures et publie
// les vitesses sur /cmd_vel. Independante de ROS pour pouvoir la tester seule.
//
// Entree : position de la cible dans le repere camera (x a droite, z devant).
// Sortie : v (m/s) et w (rad/s).
//   w = -k_ang * angle                    (on annule l'angle)
//   v =  k_lin * (z - distance_voulue)    (on annule l'erreur de distance)
// Signe moins sur w : cible a droite -> tourner a droite -> w < 0 en ROS.

#ifndef SUIVI_ARUCO__SUIVEUR_HPP_
#define SUIVI_ARUCO__SUIVEUR_HPP_

#include <cstdint>

namespace suivi_aruco
{

enum class Etat : std::uint8_t
{
  Suivi,     // cible vue, on la suit
  Attente,   // cible perdue depuis peu : on s'arrete
  Recherche  // cible perdue depuis longtemps : on tourne pour la retrouver
};

const char * nom_etat(Etat etat);

// Reglages du suiveur (structure de donnees, valeurs par defaut)
struct Parametres
{
  double distance_voulue = 1.0;
  double k_lin = 0.8;
  double k_ang = 1.5;
  double v_max = 0.5;        // m/s
  double w_max = 1.2;        // rad/s
  double acc_lin_max = 1.0;  // m/s^2, evite les a-coups
  double acc_ang_max = 3.0;  // rad/s^2
  double zone_morte_distance = 0.03;
  double zone_morte_angle = 0.02;
  double filtre = 0.5;           // 0 = pas de filtre, proche de 1 = tres lisse
  double delai_perte = 0.5;      // s sans mesure avant de s'arreter
  double delai_recherche = 2.0;  // s sans mesure avant de chercher
  double w_recherche = 0.5;      // rad/s pendant la recherche
};

struct Commande
{
  double v = 0.0;
  double w = 0.0;
  Etat etat = Etat::Attente;
};

class Suiveur
{
public:
  // Constructeur par defaut (reglages par defaut)
  Suiveur();
  // Constructeur avec des reglages. Lance std::invalid_argument si un reglage est faux.
  explicit Suiveur(const Parametres & p);
  // Destructeur : la classe ne contient que des valeurs simples, rien a liberer.
  // Defini ici (= default) pour que la classe reste "trivialement destructible".
  ~Suiveur() = default;

  // Regle des cinq : copie et deplacement par defaut (que des valeurs simples)
  Suiveur(const Suiveur &) = default;
  Suiveur & operator=(const Suiveur &) = default;
  Suiveur(Suiveur &&) noexcept = default;
  Suiveur & operator=(Suiveur &&) noexcept = default;

  // accesseurs
  [[nodiscard]] const Parametres & parametres() const;
  [[nodiscard]] double distance_voulue() const;
  void set_distance_voulue(double d);
  [[nodiscard]] Etat etat() const;
  [[nodiscard]] bool a_une_mesure() const;
  [[nodiscard]] double temps_derniere_mesure() const;

  // Nouvelle position de la cible recue a l'instant t (s)
  void mesure(double x, double z, double t);

  // Commande a l'instant t, dt = temps depuis l'appel precedent
  [[nodiscard]] Commande commande(double t, double dt);

  // Erreurs actuelles. Retourne false s'il n'y a encore aucune mesure.
  [[nodiscard]] bool erreurs(double & erreur_distance, double & erreur_angle) const;

  // Remet tout a zero (comme a la construction)
  void reinitialiser();

private:
  static void verifier(const Parametres & p);

  Parametres p_;
  bool a_une_mesure_;
  double x_;  // mesures filtrees
  double z_;
  double t_mesure_;
  double v_;  // dernieres commandes (pour la rampe)
  double w_;
  double cote_perte_;  // cote ou on a vu la cible en dernier (1 = droite, -1 = gauche)
  Etat etat_;
};

}  // namespace suivi_aruco

#endif  // SUIVI_ARUCO__SUIVEUR_HPP_
