// Déclarations communes aux fichiers du nœud de dessin.
#ifndef DRAWING_HPP_
#define DRAWING_HPP_

#include <optional>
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

/// Contenu d'un fichier de dessin.
struct DrawingFile
{
  Drawing points;
  std::optional<double> max_spacing;  ///< m, seulement s'il est écrit dans le fichier
  std::optional<double> interval;     ///< s, seulement s'il est écrit dans le fichier
};

/// Lit un fichier YAML : une clé « points » (liste de [x, y] en mètres)
/// et, si on veut, les réglages « max_spacing » et « interval ».
class DrawingReader
{
public:
  /// @throws DrawingError si le fichier est introuvable ou mal écrit.
  static DrawingFile read(const std::string & path);
};

/// Découpe le dessin et vérifie que chaque point peut être envoyé au robot.
class DrawingChecker
{
public:
  /// @return le dessin avec des points espacés de max_spacing (m) au plus.
  /// @throws DrawingError si max_spacing ou l'un des points est refusé.
  static Drawing check(
    const Drawing & drawing, const five_bars_kinematics::Geometry & geometry,
    const five_bars_kinematics::RobotLimits & limits, double max_spacing);
};

}  // namespace five_bars_control

#endif  // DRAWING_HPP_
