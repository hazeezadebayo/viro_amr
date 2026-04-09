#ifndef VIRO_PANEL_PLUGIN__VIRO_PANEL_HPP_
#define VIRO_PANEL_PLUGIN__VIRO_PANEL_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "viro_nav_msgs/action/navigate_to_goal.hpp"
#include "viro_nav_msgs/action/navigate_through_poses.hpp"
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "viro_nav_msgs/srv/coverage_control.hpp"

#include <QLineEdit>
#include <QPushButton>
#include <QLabel>
#include <QVBoxLayout>

namespace viro_panel_plugin
{
class ViroPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit ViroPanel(QWidget * parent = nullptr);
  virtual ~ViroPanel();

  QSize sizeHint() const override;
  QSize minimumSizeHint() const override;

protected:
  void initSubscription();
  void initActionClient();

  void addLogo();
  void createFleetCell(QVBoxLayout* layout);
  void createNavCell(QVBoxLayout* layout);
  void createCoverageCell(QVBoxLayout* layout);

  // Slots
  void onAddEdgeClicked();
  void onBreakEdgeClicked();
  void onGoToGoalClicked();
  void onGoThroughPosesClicked();
  void onCancelNavClicked();
  void onStartCovClicked();
  void onStopCovClicked();
  void onClearCovClicked();
  void onStartFollowerClicked();
  void onStopFollowerClicked();

  // Helper
  void clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);

  rclcpp::Node::SharedPtr createNewNode(const std::string & node_name);
  void timerEvent(QTimerEvent * event) override;

private:
  rclcpp::Node::SharedPtr client_node_;
  
  // UI Components
  QLabel* logo_label_;
  QLabel* last_click_label_;
  QLineEdit* node_name_input_;
  QLineEdit* node1_input_;
  QLineEdit* node2_input_;
  QPushButton* add_node_btn_;
  QPushButton* add_edge_btn_;
  QPushButton* break_edge_btn_;
  
  QPushButton* go_to_goal_btn_;
  QPushButton* go_through_poses_btn_;
  QPushButton* cancel_nav_btn_;
  QPushButton* start_cov_btn_;
  QPushButton* stop_cov_btn_;
  QPushButton* clear_cov_btn_;
  QPushButton* start_follower_btn_;
  QPushButton* stop_follower_btn_;

  // Action Clients
  using NavigateToGoal = viro_nav_msgs::action::NavigateToGoal;
  using NavigateThroughPoses = viro_nav_msgs::action::NavigateThroughPoses;
  
  rclcpp_action::Client<NavigateToGoal>::SharedPtr nav_to_goal_client_;
  rclcpp_action::Client<NavigateThroughPoses>::SharedPtr nav_through_poses_client_;
  
  // Service Clients
  rclcpp::Client<viro_nav_msgs::srv::CoverageControl>::SharedPtr coverage_control_client_;
  rclcpp::Client<viro_nav_msgs::srv::CoverageControl>::SharedPtr follower_control_client_;
  
  // Subscriptions
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  
  // State
  geometry_msgs::msg::Point last_clicked_point_;
  std::string yaml_path_;
  int timer_id_;
};
}  // namespace viro_panel_plugin

#endif  // VIRO_PANEL_PLUGIN__VIRO_PANEL_HPP_
