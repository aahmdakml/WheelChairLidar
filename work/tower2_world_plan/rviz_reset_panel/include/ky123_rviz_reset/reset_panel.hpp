#ifndef KY123_RVIZ_RESET__RESET_PANEL_HPP_
#define KY123_RVIZ_RESET__RESET_PANEL_HPP_

#include <memory>

#include <QLabel>
#include <QPushButton>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rviz_common/panel.hpp>
#include <slam_toolbox/srv/reset.hpp>

namespace ky123_rviz_reset
{

class ResetPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit ResetPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private:
  void resetMap();

  QPushButton * reset_button_;
  QLabel * status_label_;
  QTimer * ros_timer_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<slam_toolbox::srv::Reset>::SharedPtr reset_client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

}  // namespace ky123_rviz_reset

#endif  // KY123_RVIZ_RESET__RESET_PANEL_HPP_
