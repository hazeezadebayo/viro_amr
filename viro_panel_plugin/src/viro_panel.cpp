// Viro Panel Implementation
#include "viro_panel_plugin/viro_panel.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2/utils.h>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <QIcon>
#include <QPixmap>
#include <QMessageBox>
#include <QTimerEvent>

namespace viro_panel_plugin
{

ViroPanel::ViroPanel(QWidget * parent)
: rviz_common::Panel(parent),
  client_node_(createNewNode("viro_panel_node"))
{
  setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
  // Dynamic Path Resolution for fleet configuration
  std::string pkg_share = ament_index_cpp::get_package_share_directory("viro_panel_plugin");
  yaml_path_ = pkg_share + "/config/fleet_mngr.yaml";

  auto main_layout = new QVBoxLayout();
  main_layout->setContentsMargins(2, 2, 2, 2);
  main_layout->setSpacing(1);
  
  // Initialize and Add Logo
  logo_label_ = new QLabel();
  logo_label_->setAlignment(Qt::AlignCenter);
  logo_label_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  main_layout->addWidget(logo_label_);
  addLogo(); // Load the image

  // Status Label (Moved above Fleet & Nodes as requested)
  last_click_label_ = new QLabel("COORD: [0.0, 0.0]");
  last_click_label_->setStyleSheet("font-size: 10px; font-weight: bold; color: #2c3e50; padding: 0px; margin-bottom: -4px;");
  main_layout->addWidget(last_click_label_, 0, Qt::AlignLeft);

  // Fleet Cell
  createFleetCell(main_layout);

  // Nav Cell
  createNavCell(main_layout);

  // Coverage Cell (Requested)
  createCoverageCell(main_layout);

  setLayout(main_layout);

  initSubscription();
  initActionClient();

  timer_id_ = startTimer(100);
}

ViroPanel::~ViroPanel() {}

QSize ViroPanel::sizeHint() const
{
  return layout()->minimumSize();
}

QSize ViroPanel::minimumSizeHint() const
{
  return layout()->minimumSize();
}

void ViroPanel::createFleetCell(QVBoxLayout* layout)
{
  auto group_box = new QLabel("<span style='font-size: 8px; font-weight: bold; color: #7f8c8d;'>FLEET & NODES</span>");
  group_box->setStyleSheet("margin-top: 2px; margin-bottom: 0px;");
  layout->addWidget(group_box);

  auto fleet_layout = new QVBoxLayout();
  fleet_layout->setContentsMargins(0, 0, 0, 0);
  fleet_layout->setSpacing(2);
  
  // Add Node Section
  auto node_add_layout = new QHBoxLayout();
  node_name_input_ = new QLineEdit();
  node_name_input_->setPlaceholderText("Name");
  node_name_input_->setFixedSize(300, 20);
  add_node_btn_ = new QPushButton("Add");
  // add_node_btn_->setFixedHeight(20);
  add_node_btn_->setFixedSize(50, 20);
  node_add_layout->addWidget(node_name_input_);
  node_add_layout->addWidget(add_node_btn_);
  fleet_layout->addLayout(node_add_layout);

  // Edge Section
  auto edge_layout = new QHBoxLayout();
  node1_input_ = new QLineEdit();
  node1_input_->setPlaceholderText("C1");
  node1_input_->setFixedSize(100, 20);
  node2_input_ = new QLineEdit();
  node2_input_->setPlaceholderText("C2");
  node2_input_->setFixedSize(100, 20);
  add_edge_btn_ = new QPushButton("+ Edge");
  add_edge_btn_->setFixedSize(50, 20);
  break_edge_btn_ = new QPushButton("- Edge");
  break_edge_btn_->setFixedSize(50, 20);
  
  edge_layout->setSpacing(2);
  edge_layout->addWidget(node1_input_);
  edge_layout->addWidget(node2_input_);
  edge_layout->addWidget(add_edge_btn_);
  edge_layout->addWidget(break_edge_btn_);
  fleet_layout->addLayout(edge_layout);

  layout->addLayout(fleet_layout);

  connect(add_node_btn_, &QPushButton::clicked, [this]() {
    std::string name = node_name_input_->text().toStdString();
    if (name.empty()) return;
    try {
      YAML::Node config = YAML::LoadFile(yaml_path_);
      config["itinerary"].push_back(YAML::Node());
      auto new_node = config["itinerary"][config["itinerary"].size()-1];
      new_node["name"] = name;
      new_node["coordinate"].push_back(last_clicked_point_.x);
      new_node["coordinate"].push_back(last_clicked_point_.y);
      new_node["coordinate"].push_back(0.0); // orientation placeholder
      new_node["coordinate"].push_back(1.0);
      
      std::ofstream fout(yaml_path_);
      fout << config;
      QMessageBox::information(this, "Success", "Node added to itinerary!");
    } catch (...) { QMessageBox::critical(this, "Error", "Failed to update YAML"); }
  });

  connect(add_edge_btn_, &QPushButton::clicked, this, &ViroPanel::onAddEdgeClicked);
  connect(break_edge_btn_, &QPushButton::clicked, this, &ViroPanel::onBreakEdgeClicked);
}

void ViroPanel::createNavCell(QVBoxLayout* layout)
{
  auto group_box = new QLabel("<span style='font-size: 8px; font-weight: bold; color: #7f8c8d;'>NAVIGATION</span>");
  group_box->setStyleSheet("margin-top: 2px; margin-bottom: 0px;");
  layout->addWidget(group_box);

  auto nav_btn_layout = new QHBoxLayout();
  nav_btn_layout->setContentsMargins(0, 0, 0, 0);
  nav_btn_layout->setSpacing(2);

  go_to_goal_btn_ = new QPushButton("GO");
  go_to_goal_btn_->setStyleSheet("background-color: #2ecc71; color: white; font-weight: bold; height: 22px; font-size: 10px;");
  
  go_through_poses_btn_ = new QPushButton("SEQ");
  go_through_poses_btn_->setStyleSheet("background-color: #3498db; color: white; font-weight: bold; height: 22px; font-size: 10px;");

  cancel_nav_btn_ = new QPushButton("STOP");
  cancel_nav_btn_->setStyleSheet("background-color: #e74c3c; color: white; font-weight: bold; height: 22px; font-size: 10px;");

  nav_btn_layout->addWidget(go_to_goal_btn_);
  nav_btn_layout->addWidget(go_through_poses_btn_);
  nav_btn_layout->addWidget(cancel_nav_btn_);

  layout->addLayout(nav_btn_layout);

  connect(go_to_goal_btn_, &QPushButton::clicked, this, &ViroPanel::onGoToGoalClicked);
  connect(go_through_poses_btn_, &QPushButton::clicked, this, &ViroPanel::onGoThroughPosesClicked);
  connect(cancel_nav_btn_, &QPushButton::clicked, this, &ViroPanel::onCancelNavClicked);
}

void ViroPanel::createCoverageCell(QVBoxLayout* layout)
{
  auto group_box = new QLabel("<span style='font-size: 8px; font-weight: bold; color: #7f8c8d;'>PATH COVERAGE</span>");
  group_box->setStyleSheet("margin-top: 2px; margin-bottom: 0px;");
  layout->addWidget(group_box);

  auto cov_control_layout = new QHBoxLayout();
  cov_control_layout->setContentsMargins(0, 0, 0, 0);
  cov_control_layout->setSpacing(2);

  start_cov_btn_ = new QPushButton("START COV");
  start_cov_btn_->setStyleSheet("background-color: #27ae60; color: white; font-weight: bold; height: 20px; font-size: 10px;");
  
  stop_cov_btn_ = new QPushButton("STOP COV");
  stop_cov_btn_->setStyleSheet("background-color: #c0392b; color: white; font-weight: bold; height: 20px; font-size: 10px;");

  clear_cov_btn_ = new QPushButton("CLEAR COV");
  clear_cov_btn_->setStyleSheet("background-color: #2980b9; color: white; font-weight: bold; height: 20px; font-size: 10px;");

  cov_control_layout->addWidget(start_cov_btn_);
  cov_control_layout->addWidget(stop_cov_btn_);
  cov_control_layout->addWidget(clear_cov_btn_);

  layout->addLayout(cov_control_layout);

  auto follower_control_layout = new QHBoxLayout();
  follower_control_layout->setContentsMargins(0, 0, 0, 0);
  follower_control_layout->setSpacing(2);
  start_follower_btn_ = new QPushButton("START FLW");
  start_follower_btn_->setStyleSheet("background-color: #f39c12; color: white; font-weight: bold; height: 20px; font-size: 10px;");
  
  stop_follower_btn_ = new QPushButton("STOP FLW");
  stop_follower_btn_->setStyleSheet("background-color: #7f8c8d; color: white; font-weight: bold; height: 20px; font-size: 10px;");

  follower_control_layout->addWidget(start_follower_btn_);
  follower_control_layout->addWidget(stop_follower_btn_);
  layout->addLayout(follower_control_layout);

  connect(start_cov_btn_, &QPushButton::clicked, this, &ViroPanel::onStartCovClicked);
  connect(stop_cov_btn_, &QPushButton::clicked, this, &ViroPanel::onStopCovClicked);
  connect(clear_cov_btn_, &QPushButton::clicked, this, &ViroPanel::onClearCovClicked);
  connect(start_follower_btn_, &QPushButton::clicked, this, &ViroPanel::onStartFollowerClicked);
  connect(stop_follower_btn_, &QPushButton::clicked, this, &ViroPanel::onStopFollowerClicked);
}

void ViroPanel::addLogo()
{
  std::string logo_path = ament_index_cpp::get_package_share_directory("viro_panel_plugin") + "/media/viro_nav_logo.png";
  QPixmap pixmap(logo_path.c_str());
  if (!pixmap.isNull()) {
    logo_label_->setPixmap(pixmap.scaled(100, 32, Qt::KeepAspectRatio, Qt::SmoothTransformation));
  } else {
    RCLCPP_WARN(client_node_->get_logger(), "Failed to load logo from: %s", logo_path.c_str());
  }
}

void ViroPanel::initSubscription()
{
  clicked_point_sub_ = client_node_->create_subscription<geometry_msgs::msg::PointStamped>(
    "/clicked_point", 10, std::bind(&ViroPanel::clickedPointCallback, this, std::placeholders::_1));

  goal_pose_sub_ = client_node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      last_clicked_point_ = msg->pose.position;
      onGoToGoalClicked();
    });
}

void ViroPanel::initActionClient()
{
  nav_to_goal_client_ = rclcpp_action::create_client<NavigateToGoal>(client_node_, "navigate_to_goal");
  nav_through_poses_client_ = rclcpp_action::create_client<NavigateThroughPoses>(client_node_, "navigate_through_poses");
  coverage_control_client_ = client_node_->create_client<viro_nav_msgs::srv::CoverageControl>("coverage_control");
  follower_control_client_ = client_node_->create_client<viro_nav_msgs::srv::CoverageControl>("follower_control");
}

void ViroPanel::clickedPointCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  last_clicked_point_ = msg->point;
  QString text = QString("COORD: [%1, %2]").arg(last_clicked_point_.x, 0, 'f', 2).arg(last_clicked_point_.y, 0, 'f', 2);
  last_click_label_->setText(text);
}

void ViroPanel::onAddEdgeClicked()
{
  std::string s1 = node1_input_->text().toStdString();
  std::string s2 = node2_input_->text().toStdString();
  if (s1.empty() || s2.empty()) return;

  try {
    YAML::Node config = YAML::LoadFile(yaml_path_);
    bool exists = false;
    if (config["graph"][s1]) {
      for (auto edge : config["graph"][s1]) {
        if (edge[0].as<std::string>() == s2) { exists = true; break; }
      }
    }
    if (!exists) {
      config["graph"][s1].push_back(std::vector<std::string>{s2, "0.1"});
      config["graph"][s2].push_back(std::vector<std::string>{s1, "0.1"});
      std::ofstream fout(yaml_path_);
      fout << config;
      QMessageBox::information(this, "Success", "Edge added!");
    }
  } catch (...) {
    QMessageBox::critical(this, "Error", "Failed to update YAML");
  }
}

void ViroPanel::onBreakEdgeClicked()
{
  std::string s1 = node1_input_->text().toStdString();
  std::string s2 = node2_input_->text().toStdString();
  if (s1.empty() || s2.empty()) return;

  try {
    YAML::Node config = YAML::LoadFile(yaml_path_);
    auto remove_edge = [&](const std::string& from, const std::string& to) {
      if (config["graph"][from]) {
        YAML::Node new_edges(YAML::NodeType::Sequence);
        for (auto edge : config["graph"][from]) {
          if (edge[0].as<std::string>() != to) new_edges.push_back(edge);
        }
        config["graph"][from] = new_edges;
      }
    };
    remove_edge(s1, s2);
    remove_edge(s2, s1);
    std::ofstream fout(yaml_path_);
    fout << config;
    QMessageBox::information(this, "Success", "Edge broken!");
  } catch (...) {}
}

void ViroPanel::onGoToGoalClicked()
{
  if (!nav_to_goal_client_->wait_for_action_server(std::chrono::seconds(2))) return;

  auto goal_msg = NavigateToGoal::Goal();
  goal_msg.pose.header.frame_id = "map";
  goal_msg.pose.header.stamp = client_node_->now();
  goal_msg.pose.pose.position = last_clicked_point_;
  goal_msg.pose.pose.orientation.w = 1.0;

  nav_to_goal_client_->async_send_goal(goal_msg);
}

void ViroPanel::onGoThroughPosesClicked()
{
  if (!nav_through_poses_client_->wait_for_action_server(std::chrono::seconds(2))) return;

  try {
    YAML::Node config = YAML::LoadFile(yaml_path_);
    auto goal_msg = NavigateThroughPoses::Goal();
    for (auto node : config["itinerary"]) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = "map";
      ps.header.stamp = client_node_->now();
      ps.pose.position.x = node["coordinate"][0].as<double>();
      ps.pose.position.y = node["coordinate"][1].as<double>();
      ps.pose.orientation.z = node["coordinate"][2].as<double>();
      ps.pose.orientation.w = node["coordinate"][3].as<double>();
      goal_msg.poses.push_back(ps);
    }
    if (!goal_msg.poses.empty()) {
      nav_through_poses_client_->async_send_goal(goal_msg);
    }
  } catch (...) {}
}

void ViroPanel::onCancelNavClicked()
{
  nav_to_goal_client_->async_cancel_all_goals();
  nav_through_poses_client_->async_cancel_all_goals();
}

void ViroPanel::onStartCovClicked()
{
  auto request = std::make_shared<viro_nav_msgs::srv::CoverageControl::Request>();
  request->command = "start";
  coverage_control_client_->async_send_request(request);
}

void ViroPanel::onStopCovClicked()
{
  auto request = std::make_shared<viro_nav_msgs::srv::CoverageControl::Request>();
  request->command = "stop";
  coverage_control_client_->async_send_request(request);
}

void ViroPanel::onClearCovClicked()
{
  auto request = std::make_shared<viro_nav_msgs::srv::CoverageControl::Request>();
  request->command = "clear";
  coverage_control_client_->async_send_request(request);
}

void ViroPanel::onStartFollowerClicked()
{
  auto request = std::make_shared<viro_nav_msgs::srv::CoverageControl::Request>();
  request->command = "start";
  follower_control_client_->async_send_request(request);
}

void ViroPanel::onStopFollowerClicked()
{
  auto request = std::make_shared<viro_nav_msgs::srv::CoverageControl::Request>();
  request->command = "stop";
  follower_control_client_->async_send_request(request);
}

void ViroPanel::timerEvent(QTimerEvent * event)
{
  if (event->timerId() == timer_id_) rclcpp::spin_some(client_node_);
}

rclcpp::Node::SharedPtr ViroPanel::createNewNode(const std::string & node_name)
{
  return std::make_shared<rclcpp::Node>(node_name);
}

} // namespace viro_panel_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(viro_panel_plugin::ViroPanel, rviz_common::Panel)
