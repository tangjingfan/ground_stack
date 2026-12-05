#include <waypoint_tool.hpp>

#include <string>

#include <OgreCamera.h>
#include <OgrePlane.h>
#include <OgreRay.h>
#include <OgreViewport.h>

#include <rviz_common/display_context.hpp>
#include <rviz_common/logging.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/properties/qos_profile_property.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_rendering/render_window.hpp>

namespace waypoint_rviz_plugin
{
WaypointTool::WaypointTool()
: rviz_default_plugins::tools::PoseTool(), qos_profile_(5)
{
  shortcut_key_ = 'w';

  topic_property_ = new rviz_common::properties::StringProperty("Topic", "waypoint", "The topic on which to publish navigation waypionts.",
                                       getPropertyContainer(), SLOT(updateTopic()), this);

  robot_property_ = new rviz_common::properties::StringProperty("Robot", "", "Namespace of the robot, empty for none.",
                                       getPropertyContainer(), SLOT(updateTopic()), this);

  qos_profile_property_ = new rviz_common::properties::QosProfileProperty(
    topic_property_, qos_profile_);
}

WaypointTool::~WaypointTool() = default;

void WaypointTool::onInitialize()
{
  rviz_default_plugins::tools::PoseTool::onInitialize();
  qos_profile_property_->initialize(
    [this](rclcpp::QoS profile) {this->qos_profile_ = profile;});
  vehicle_z = 0;
  updateTopic();
}

// Click on the horizontal plane at the height of the robot, which may be on an upper floor
int WaypointTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  if (!event.leftDown())
    return 0;

  auto viewport = rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(event.panel->getRenderWindow());
  const Ogre::Ray ray = viewport->getCamera()->getCameraToViewportRay(
    static_cast<float>(event.x) / event.panel->width(), static_cast<float>(event.y) / event.panel->height());
  const auto hit = ray.intersects(Ogre::Plane(Ogre::Vector3::UNIT_Z, vehicle_z));
  if (!hit.first)
    return 0;
  const Ogre::Vector3 point = ray.getPoint(hit.second);
  onPoseSet(point.x, point.y, 0);
  return Finished | Render;
}

void WaypointTool::updateTopic()
{
  const std::string robot = robot_property_->getStdString();
  const std::string ns = robot.empty() ? "" : "/" + robot;
  setName(robot.empty() ? "Waypoint" : QString::fromStdString("Waypoint " + robot));
  // RViz has no button for the tool yet while it is being initialised
  if (pub_)
    context_->getToolManager()->refreshTool(this);

  rclcpp::Node::SharedPtr raw_node =
    context_->getRosNodeAbstraction().lock()->get_raw_node();
  sub_ = raw_node->template create_subscription<nav_msgs::msg::Odometry>(ns + "/state_estimation", 5 ,std::bind(&WaypointTool::odomHandler,this,std::placeholders::_1));

  pub_ = raw_node->template create_publisher<geometry_msgs::msg::PointStamped>(ns + "/way_point", qos_profile_);
  pub_joy_ = raw_node->template create_publisher<sensor_msgs::msg::Joy>(ns + "/joy", qos_profile_);
  clock_ = raw_node->get_clock();
}

void WaypointTool::odomHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odom)
{
  vehicle_z = odom->pose.pose.position.z;
}

void WaypointTool::onPoseSet(double x, double y, double theta)
{
  sensor_msgs::msg::Joy joy;

  joy.axes.push_back(0);
  joy.axes.push_back(0);
  joy.axes.push_back(-1.0);
  joy.axes.push_back(0);
  joy.axes.push_back(1.0);
  joy.axes.push_back(1.0);
  joy.axes.push_back(0);
  joy.axes.push_back(0);

  joy.buttons.push_back(0);
  joy.buttons.push_back(0);
  joy.buttons.push_back(0);
  joy.buttons.push_back(0);
  joy.buttons.push_back(0);
  joy.buttons.push_back(0);
  joy.buttons.push_back(0);
  joy.buttons.push_back(1);
  joy.buttons.push_back(0);
  joy.buttons.push_back(0);
  joy.buttons.push_back(0);

  joy.header.stamp = clock_->now();
  joy.header.frame_id = "waypoint_tool";
  pub_joy_->publish(joy);

  geometry_msgs::msg::PointStamped waypoint;
  waypoint.header.frame_id = "map";
  waypoint.header.stamp = joy.header.stamp;
  waypoint.point.x = x;
  waypoint.point.y = y;
  waypoint.point.z = vehicle_z;

  pub_->publish(waypoint);
  usleep(10000);
  pub_->publish(waypoint);
}
}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(waypoint_rviz_plugin::WaypointTool, rviz_common::Tool)
