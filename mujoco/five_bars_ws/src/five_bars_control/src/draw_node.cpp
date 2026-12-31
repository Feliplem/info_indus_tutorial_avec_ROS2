// Nœud de dessin. Il lit et vérifie le fichier : l'envoi reste à écrire.
#include <cstdlib>
#include <memory>
#include <string>

#include "drawing.hpp"
#include "five_bars_control/five_bars_control_parameters.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("five_bars_draw");
  const auto path = node->declare_parameter<std::string>("drawing", "");

  // Géométrie et limites : mêmes paramètres que le nœud de contrôle
  five_bars_control::ParamListener listener(node->get_node_parameters_interface());
  const auto params = listener.get_params();
  const auto & g = params.geometry;
  const five_bars_kinematics::Geometry geometry{g.l0, g.l1, g.l2, g.l3, g.l4, g.pen_dx, g.pen_dy};
  const auto & lim = params.limits;
  const five_bars_kinematics::RobotLimits limits{
    lim.q1[0], lim.q1[1], lim.q4[0], lim.q4[1], lim.min_a2_a4};

  int status = EXIT_SUCCESS;
  try {
    const auto drawing = five_bars_control::DrawingReader::read(path);
    // Priorité : ligne de commande, puis fichier du dessin, puis valeur par défaut
    const auto max_spacing = node->declare_parameter<double>("max_spacing", drawing.max_spacing.value_or(0.010));
    const auto interval = node->declare_parameter<double>("interval", drawing.interval.value_or(1.0));
    if (!(interval > 0.0)) {  // refuse aussi NaN
      throw five_bars_control::DrawingError("interval doit être strictement positif");
    }
    const auto points = five_bars_control::DrawingChecker::check(
      drawing.points, geometry, limits, max_spacing);
    RCLCPP_INFO(node->get_logger(), "Dessin valide : %zu points à envoyer", points.size());
  } catch (const five_bars_control::DrawingError & e) {
    RCLCPP_ERROR(node->get_logger(), "Dessin invalide : %s", e.what());
    status = EXIT_FAILURE;
  }

  rclcpp::shutdown();
  return status;
}
