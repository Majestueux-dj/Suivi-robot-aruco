#include "suivi_aruco/suiveur.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace suivi_aruco
{

namespace
{

double limiter(double valeur, double maxi) { return std::clamp(valeur, -maxi, maxi); }

}  // namespace

const char * nom_etat(Etat etat)
{
  switch (etat) {
    case Etat::Suivi:
      return "suivi";
    case Etat::Attente:
      return "attente";
    case Etat::Recherche:
      return "recherche";
  }
  return "inconnu";
}

Suiveur::Suiveur() : Suiveur(Parametres()) {}

Suiveur::Suiveur(const Parametres & p)
: p_(p),
  a_une_mesure_(false),
  x_(0.0),
  z_(0.0),
  t_mesure_(0.0),
  v_(0.0),
  w_(0.0),
  cote_perte_(1.0),
  etat_(Etat::Attente)
{
  verifier(p_);
}

const Parametres & Suiveur::parametres() const { return p_; }

double Suiveur::distance_voulue() const { return p_.distance_voulue; }

void Suiveur::set_distance_voulue(double d)
{
  if (d <= 0.0) {
    throw std::invalid_argument("distance_voulue doit etre > 0");
  }
  p_.distance_voulue = d;
}

Etat Suiveur::etat() const { return etat_; }

bool Suiveur::a_une_mesure() const { return a_une_mesure_; }

double Suiveur::temps_derniere_mesure() const { return t_mesure_; }

void Suiveur::verifier(const Parametres & p)
{
  if (p.distance_voulue <= 0.0 || p.v_max <= 0.0 || p.w_max <= 0.0) {
    throw std::invalid_argument("distance_voulue, v_max et w_max doivent etre > 0");
  }
  if (p.acc_lin_max <= 0.0 || p.acc_ang_max <= 0.0) {
    throw std::invalid_argument("les accelerations max doivent etre > 0");
  }
  if (p.filtre < 0.0 || p.filtre >= 1.0) {
    throw std::invalid_argument("filtre doit etre dans [0, 1[");
  }
  if (p.delai_recherche < p.delai_perte) {
    throw std::invalid_argument("delai_recherche doit etre >= delai_perte");
  }
}

void Suiveur::reinitialiser()
{
  a_une_mesure_ = false;
  x_ = z_ = t_mesure_ = 0.0;
  v_ = w_ = 0.0;
  cote_perte_ = 1.0;
  etat_ = Etat::Attente;
}

void Suiveur::mesure(double x, double z, double t)
{
  if (!a_une_mesure_ || t - t_mesure_ > p_.delai_perte) {
    // premiere mesure ou cible retrouvee : pas de filtre, sinon on repartirait
    // d'une vieille position
    x_ = x;
    z_ = z;
  } else {
    // filtre passe-bas du premier ordre, ca enleve le tremblement de la detection
    const double a = p_.filtre;
    x_ = a * x_ + (1.0 - a) * x;
    z_ = a * z_ + (1.0 - a) * z;
  }
  t_mesure_ = t;
  a_une_mesure_ = true;
  if (x > 0.0) {
    cote_perte_ = 1.0;
  } else if (x < 0.0) {
    cote_perte_ = -1.0;
  }
}

bool Suiveur::erreurs(double & erreur_distance, double & erreur_angle) const
{
  if (!a_une_mesure_) {
    return false;
  }
  erreur_distance = z_ - p_.distance_voulue;
  erreur_angle = std::atan2(x_, z_);
  return true;
}

Commande Suiveur::commande(double t, double dt)
{
  double v_voulu = 0.0;
  double w_voulu = 0.0;

  if (!a_une_mesure_) {
    etat_ = Etat::Attente;
  } else {
    const double age = t - t_mesure_;
    if (age <= p_.delai_perte) {
      etat_ = Etat::Suivi;
      double e_dist = 0.0;
      double e_angle = 0.0;
      (void)erreurs(e_dist, e_angle);
      if (std::abs(e_dist) < p_.zone_morte_distance) {
        e_dist = 0.0;
      }
      if (std::abs(e_angle) < p_.zone_morte_angle) {
        e_angle = 0.0;
      }
      w_voulu = -p_.k_ang * e_angle;
      // j'avance moins vite quand la cible n'est pas en face :
      // cos = 1 en face, 0 a 90 degres
      v_voulu = p_.k_lin * e_dist * std::max(0.0, std::cos(e_angle));
    } else if (age <= p_.delai_recherche) {
      etat_ = Etat::Attente;
    } else {
      // je tourne du cote ou la cible a disparu
      etat_ = Etat::Recherche;
      w_voulu = -cote_perte_ * p_.w_recherche;
    }
  }

  v_voulu = limiter(v_voulu, p_.v_max);
  w_voulu = limiter(w_voulu, p_.w_max);

  // rampe : la vitesse ne peut pas changer plus vite que acc_max * dt
  if (dt > 0.0) {
    v_ += limiter(v_voulu - v_, p_.acc_lin_max * dt);
    w_ += limiter(w_voulu - w_, p_.acc_ang_max * dt);
  } else {
    v_ = v_voulu;
    w_ = w_voulu;
  }
  return Commande{v_, w_, etat_};
}

}  // namespace suivi_aruco
