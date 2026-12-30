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

}  // namespace five_bars_control

#endif  // DRAWING_HPP_
