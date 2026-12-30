// Nœud de dessin. Pour l'instant il lit seulement le fichier : l'envoi reste à écrire.
#include <cstdlib>
#include <memory>
#include <string>

#include "drawing.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("five_bars_draw");
  const auto path = node->declare_parameter<std::string>("drawing", "");

  int status = EXIT_SUCCESS;
  try {
    const auto drawing = five_bars_control::DrawingReader::read(path);
    RCLCPP_INFO(node->get_logger(), "Dessin lu : %zu points", drawing.size());
  } catch (const five_bars_control::DrawingError & e) {
    RCLCPP_ERROR(node->get_logger(), "Dessin invalide : %s", e.what());
    status = EXIT_FAILURE;
  }

  rclcpp::shutdown();
  return status;
}
