// Lecture du fichier de dessin.
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <system_error>

#include "drawing.hpp"
#include "yaml-cpp/yaml.h"

namespace five_bars_control
{
namespace
{

// Ouvre le fichier et vérifie sa syntaxe YAML.
YAML::Node load(const std::string & path)
{
  std::error_code error;
  std::ifstream file(path);
  if (!std::filesystem::is_regular_file(path, error) || !file) {
    throw DrawingError("fichier introuvable ou illisible : " + path);
  }
  try {
    return YAML::Load(file);
  } catch (const YAML::Exception & e) {
    // yaml-cpp compte les lignes à partir de 0
    throw DrawingError(
            "erreur de syntaxe à la ligne " + std::to_string(e.mark.line + 1) + " : " + e.msg);
  }
}

// Convertit un élément de la liste en point. Le numéro commence à 1.
five_bars_kinematics::PenPosition readPoint(const YAML::Node & node, std::size_t number)
{
  const std::string prefix = "point " + std::to_string(number) + " mal écrit : ";
  if (!node.IsSequence() || node.size() != 2) {
    throw DrawingError(prefix + "il faut deux valeurs [x, y]");
  }

  double values[2];
  for (std::size_t i = 0; i < 2; ++i) {
    try {
      values[i] = node[i].as<double>();
    } catch (const YAML::Exception &) {
      throw DrawingError(prefix + "les valeurs doivent être des nombres");
    }
    // .nan et .inf sont des nombres valides en YAML
    if (!std::isfinite(values[i])) {
      throw DrawingError(prefix + "les valeurs doivent être finies");
    }
  }
  return {values[0], values[1]};
}

}  // namespace

Drawing DrawingReader::read(const std::string & path)
{
  const YAML::Node root = load(path);
  if (!root.IsMap() || !root["points"] || !root["points"].IsSequence() ||
    root["points"].size() == 0)
  {
    throw DrawingError("il faut une liste « points » non vide");
  }

  Drawing drawing;
  for (const auto & node : root["points"]) {
    drawing.push_back(readPoint(node, drawing.size() + 1));
  }
  return drawing;
}

}  // namespace five_bars_control
