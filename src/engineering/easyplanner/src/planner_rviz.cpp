// Standard RViz, config-sized and kept above terminals with normal window controls.
// No planner, sensor, reference publisher or flight client is added here.
#include <memory>
#include <vector>
#include <string>
#include <QApplication>
#include <QMainWindow>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/logging.hpp>
#include <rviz_common/ros_integration/ros_client_abstraction.hpp>
#include <rviz_common/visualizer_app.hpp>
#include <rviz_common/visualization_frame.hpp>

int main(int argc, char **argv) {
  auto arguments = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char *> qt_arguments;
  for (auto &argument : arguments) qt_arguments.push_back(argument.data());
  int qt_argc = static_cast<int>(qt_arguments.size());
  QApplication application(qt_argc, qt_arguments.data());
  auto logger = rclcpp::get_logger("rviz2");
  rviz_common::set_logging_handlers(
    [logger](const std::string &message, const std::string &, size_t) {RCLCPP_DEBUG(logger, "%s", message.c_str());},
    [logger](const std::string &message, const std::string &, size_t) {RCLCPP_INFO(logger, "%s", message.c_str());},
    [logger](const std::string &message, const std::string &, size_t) {RCLCPP_WARN(logger, "%s", message.c_str());},
    [logger](const std::string &message, const std::string &, size_t) {RCLCPP_ERROR(logger, "%s", message.c_str());});
  rviz_common::VisualizerApp viewer(
    std::make_unique<rviz_common::ros_integration::RosClientAbstraction>());
  viewer.setApp(&application);
  if (!viewer.init(argc, argv)) return 1;
  QTimer::singleShot(0, &application, [] {
    for (auto *widget : QApplication::topLevelWidgets()) {
      auto *window = qobject_cast<rviz_common::VisualizationFrame *>(widget);
      if (!window) continue;
      const auto position = window->pos();
      const auto size = window->size();
      window->setWindowFlag(Qt::WindowStaysOnTopHint, true);
      window->show();
      window->resize(size);
      window->move(position);
      window->raise();
      window->activateWindow();
    }
  });
  return application.exec();
}
