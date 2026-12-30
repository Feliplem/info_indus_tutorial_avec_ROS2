// Découpage et vérification du dessin.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <sstream>
#include <string>

#include "drawing.hpp"

namespace five_bars_control
{
namespace
{

using five_bars_kinematics::Geometry;
using five_bars_kinematics::PenPosition;
using five_bars_kinematics::RobotLimits;

// Écart maximal entre un point et MGD(MGI(point)) : même tolérance que les tests du projet.
constexpr double kMaxModelError = 1e-4;  // m

// Raison du refus d'un point, ou chaîne vide s'il est accepté.
std::string refusal(const PenPosition & p, const Geometry & g, const RobotLimits & limits)
{
  using five_bars_kinematics::TargetStatus;

  // Mêmes refus que le nœud de contrôle
  const auto target = five_bars_kinematics::checkTarget(p, g, limits);
  switch (target.status) {
    case TargetStatus::kUnreachable:
      return "point inatteignable";
    case TargetStatus::kOutOfLimits:
      return "point hors limites";
    case TargetStatus::kCollision:
      return "collision entre les bras";
    case TargetStatus::kOk:
      break;
  }

  // Les angles du MGI doivent bien ramener le stylo sur le point demandé
  const auto pen = five_bars_kinematics::forwardKinematics(target.q, g);
  if (!pen || std::hypot(pen->x - p.x, pen->y - p.y) > kMaxModelError) {
    return "MGI incohérent";
  }
  return "";
}

// Message d'erreur : la raison, le point et sa place dans le fichier (numéros à partir de 1).
std::string describe(
  const std::string & reason, const PenPosition & p, std::size_t index, bool in_file)
{
  std::ostringstream text;
  text << reason << " : (" << std::fixed << std::setprecision(1)
       << 1000 * p.x << " ; " << 1000 * p.y << ") mm, ";
  if (in_file) {
    text << "point " << index + 1 << " du fichier";
  } else {
    text << "entre les points " << index << " et " << index + 1 << " du fichier";
  }
  return text.str();
}

}  // namespace

Drawing DrawingChecker::check(
  const Drawing & drawing, const Geometry & geometry, const RobotLimits & limits,
  double max_spacing)
{
  if (!(max_spacing > 0.0)) {  // refuse aussi NaN
    throw DrawingError("max_spacing doit être strictement positif");
  }

  Drawing result;
  for (std::size_t i = 0; i < drawing.size(); ++i) {
    // Segment qui mène au point i ; il est de longueur nulle pour le premier point.
    const PenPosition & end = drawing[i];
    const PenPosition & start = drawing[i == 0 ? 0 : i - 1];
    const double length = std::hypot(end.x - start.x, end.y - start.y);
    // La marge 1e-9 évite qu'un arrondi ajoute un morceau (30 mm / 10 mm = 3, pas 4).
    const auto pieces = static_cast<std::size_t>(
      std::max(1.0, std::ceil(length / max_spacing - 1e-9)));

    for (std::size_t k = 1; k <= pieces; ++k) {
      const double ratio = static_cast<double>(k) / static_cast<double>(pieces);
      // Le dernier point du segment est recopié tel quel, sans erreur d'arrondi.
      const PenPosition p = k == pieces ? end : PenPosition{
        start.x + ratio * (end.x - start.x), start.y + ratio * (end.y - start.y)};

      const std::string reason = refusal(p, geometry, limits);
      if (!reason.empty()) {
        throw DrawingError(describe(reason, p, i, k == pieces));
      }
      result.push_back(p);
    }
  }
  return result;
}

}  // namespace five_bars_control
