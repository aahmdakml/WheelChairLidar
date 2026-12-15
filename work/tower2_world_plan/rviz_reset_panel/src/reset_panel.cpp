#include "ky123_rviz_reset/reset_panel.hpp"

#include <exception>

#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

namespace ky123_rviz_reset
{

ResetPanel::ResetPanel(QWidget * parent)
: rviz_common::Panel(parent),
  reset_button_(new QPushButton("Mulai Ulang Peta", this)),
  status_label_(new QLabel("Peta SLAM akan dimulai lagi dari posisi kursi saat ini.", this)),
  ros_timer_(new QTimer(this))
{
  status_label_->setWordWrap(true);
  auto * layout = new QVBoxLayout(this);
  layout->addWidget(reset_button_);
  layout->addWidget(status_label_);
  layout->addStretch();
  connect(reset_button_, &QPushButton::clicked, this, &ResetPanel::resetMap);
}

void ResetPanel::onInitialize()
{
  node_ = rclcpp::Node::make_shared("ky123_rviz_reset_panel");
  reset_client_ = node_->create_client<slam_toolbox::srv::Reset>("/slam_toolbox/reset");
  executor_.add_node(node_);
  connect(ros_timer_, &QTimer::timeout, this, [this]() {
    if (rclcpp::ok()) {
      executor_.spin_some();
    }
  });
  ros_timer_->start(50);
}

void ResetPanel::resetMap()
{
  if (!reset_client_ || !reset_client_->service_is_ready()) {
    status_label_->setText("SLAM Toolbox belum aktif; peta tidak diubah.");
    return;
  }

  reset_button_->setEnabled(false);
  status_label_->setText("Memulai ulang peta...");
  auto request = std::make_shared<slam_toolbox::srv::Reset::Request>();
  request->pause_new_measurements = false;
  reset_client_->async_send_request(
    request,
    [this](rclcpp::Client<slam_toolbox::srv::Reset>::SharedFuture future) {
      try {
        const auto response = future.get();
        status_label_->setText(response->result == 0 ?
          "Peta direset. LiDAR sedang membangun peta baru." :
          "Reset peta ditolak oleh SLAM Toolbox.");
      } catch (const std::exception & error) {
        status_label_->setText(QString("Reset gagal: %1").arg(error.what()));
      }
      reset_button_->setEnabled(true);
    });
}

}  // namespace ky123_rviz_reset

PLUGINLIB_EXPORT_CLASS(ky123_rviz_reset::ResetPanel, rviz_common::Panel)
