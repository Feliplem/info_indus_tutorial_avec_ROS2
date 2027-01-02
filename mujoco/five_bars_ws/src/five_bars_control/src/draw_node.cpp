// Nœud de dessin : lit le fichier, vérifie tout le dessin, puis envoie les points un par un.
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "drawing.hpp"
#include "five_bars_control/five_bars_control_parameters.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

using five_bars_control::Drawing;
using five_bars_control::DrawingChecker;
using five_bars_control::DrawingError;
using five_bars_control::DrawingReader;
using geometry_msgs::msg::PointStamped;
using namespace std::chrono_literals;

class DrawNode : public rclcpp::Node
{
public:
  DrawNode()
  : Node("five_bars_draw")
  {
    publisher_ = create_publisher<PointStamped>("/five_bars/pen_target", 10);
  }

  /// Lit, vérifie puis envoie le dessin.
  /// @throws DrawingError si quelque chose est invalide : rien n'est alors publié.
  void draw()
  {
    const auto drawing = DrawingReader::read(declare_parameter<std::string>("drawing", ""));

    // Priorité : ligne de commande, puis fichier du dessin, puis valeur par défaut
    const auto max_spacing = declare_parameter<double>(
      "max_spacing", drawing.max_spacing.value_or(0.010));
    const auto interval = declare_parameter<double>(
      "interval", drawing.interval.value_or(1.0));
    if (!(interval > 0.0)) {  // refuse aussi NaN
      throw DrawingError("interval doit être strictement positif");
    }

    const Drawing points = check(drawing.points, max_spacing);
    RCLCPP_INFO(
      get_logger(), "Dessin valide : %zu points, un toutes les %.2f s", points.size(), interval);

    // Nœuds qui doivent recevoir tous les points
    const std::vector<std::string> default_names{"five_bars_control"};
    waitForSubscribers(declare_parameter<std::vector<std::string>>("wait_for", default_names));
    send(points, interval);
  }

private:
  // Découpe et vérifie le dessin avec la géométrie et les limites reçues en paramètres.
  Drawing check(const Drawing & drawing, double max_spacing)
  {
    five_bars_control::ParamListener listener(get_node_parameters_interface());
    const auto params = listener.get_params();
    const auto & g = params.geometry;
    const auto & lim = params.limits;
    return DrawingChecker::check(
      drawing, {g.l0, g.l1, g.l2, g.l3, g.l4, g.pen_dx, g.pen_dy},
      {lim.q1[0], lim.q1[1], lim.q4[0], lim.q4[1], lim.min_a2_a4}, max_spacing);
  }

  // Attend d'être relié à tous les nœuds nommés : un point envoyé avant serait perdu.
  void waitForSubscribers(const std::vector<std::string> & names)
  {
    RCLCPP_INFO(get_logger(), "En attente du nœud de contrôle...");
    while (rclcpp::ok() && !isLinkedTo(names)) {
      rclcpp::sleep_for(100ms);
    }
  }

  bool isLinkedTo(const std::vector<std::string> & names) const
  {
    const auto subscribers = get_subscriptions_info_by_topic(publisher_->get_topic_name());
    for (const auto & name : names) {
      const bool found = std::any_of(
        subscribers.begin(), subscribers.end(),
        [&name](const auto & subscriber) {return subscriber.node_name() == name;});
      if (!found) {
        return false;
      }
    }
    // Un abonné visible sur le réseau n'est pas forcément déjà relié
    return publisher_->get_subscription_count() >= subscribers.size();
  }

  // Publie un point par intervalle.
  void send(const Drawing & points, double interval)
  {
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(interval));
    // Dates absolues : le temps passé à publier ne s'ajoute pas à l'intervalle.
    auto next = std::chrono::steady_clock::now();
    for (const auto & point : points) {
      next += period;
      rclcpp::sleep_for(next - std::chrono::steady_clock::now());
      if (!rclcpp::ok()) {
        RCLCPP_WARN(get_logger(), "Dessin interrompu");
        return;
      }
      PointStamped msg;
      msg.header.stamp = now();
      msg.point.x = point.x;
      msg.point.y = point.y;
      publisher_->publish(msg);
    }

    publisher_->wait_for_all_acked(1s);  // évite de perdre le dernier point en quittant
    RCLCPP_INFO(get_logger(), "Dessin terminé");
  }

  rclcpp::Publisher<PointStamped>::SharedPtr publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DrawNode>();

  int status = EXIT_SUCCESS;
  try {
    node->draw();
  } catch (const DrawingError & e) {
    RCLCPP_ERROR(node->get_logger(), "Dessin invalide : %s", e.what());
    status = EXIT_FAILURE;
  }

  rclcpp::shutdown();
  return status;
}
