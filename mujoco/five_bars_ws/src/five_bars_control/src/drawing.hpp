// Déclarations communes aux fichiers du nœud de dessin.
#ifndef DRAWING_HPP_
#define DRAWING_HPP_

#include <stdexcept>
#include <string>
#include <vector>

#include "five_bars_kinematics/kinematics.hpp"

namespace five_bars_control
{

/// Suite des positions du stylo (m), dans l'ordre du tracé.
using Drawing = std::vector<five_bars_kinematics::PenPosition>;

/// Dessin invalide : le message donne la raison.
class DrawingError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/// Lit un fichier YAML contenant une clé « points » : une liste de [x, y] en mètres.
class DrawingReader
{
public:
  /// @throws DrawingError si le fichier est introuvable ou mal écrit.
  static Drawing read(const std::string & path);
};

/// Limites à respecter (voir five_bars_description/config/geometry.yaml).
struct RobotLimits
{
  double q1_min, q1_max;  ///< rad
  double q4_min, q4_max;  ///< rad
  double min_a2_a4;       ///< distance minimale entre A2 et A4 (m)
};

/// Découpe le dessin et vérifie que chaque point peut être envoyé au robot.
class DrawingChecker
{
public:
  /// @return le dessin avec des points espacés de max_spacing (m) au plus.
  /// @throws DrawingError si max_spacing ou l'un des points est refusé.
  static Drawing check(
    const Drawing & drawing, const five_bars_kinematics::Geometry & geometry,
    const RobotLimits & limits, double max_spacing);
};

}  // namespace five_bars_control

#endif  // DRAWING_HPP_
