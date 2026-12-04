#include <cstdio>
#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <octomap/octomap.h>
#include <octomap_msgs/srv/get_octomap.hpp>
#include <octomap_msgs/conversions.h>
#include "mission_level_route_planner/grid.h"
#include <optional>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <mavros_msgs/msg/waypoint.hpp>
#include <mavros_msgs/srv/waypoint_push.hpp>
#include <nav_msgs/msg/path.hpp>

#include "mission_level_route_planner/mission_planner.h"


using namespace std::chrono_literals;
using namespace mission_level_route_planner;

class MissionRoutePlannerNode : public rclcpp::Node
{
  public:
    MissionRoutePlannerNode()
    : Node("Mission_Route_Planner")
    {

      //declare octomap parameter
      _octomapSubscription = this->create_subscription<octomap_msgs::msg::Octomap>(
          "/octomap_binary",
          rclcpp::QoS(10),
          std::bind(&MissionRoutePlannerNode::octomapCallback, this, std::placeholders::_1));
      RCLCPP_INFO(get_logger(), "Waiting for server to publish OctoMap...");


      //Declaring paramater
      this->declare_parameter<std::vector<double>>
      ("start_pose", std::vector<double>{0.0, 0.0, 0.0});
      start_pose= this->get_parameter("start_pose").as_double_array();
      this->declare_parameter<double>("safety_margin", 0.0);
      this->declare_parameter<double>("extra_margin", 0.0);
      // Search guards for AStar (see MissionPlanner::set_search_limits)
      this->declare_parameter<int>("max_iterations", 2147483647);
      this->declare_parameter<double>("planning_timeout_s", 120.0);
      this->declare_parameter<double>("mission_origin_latitude_deg", -999.0);
      this->declare_parameter<double>("mission_origin_longitude_deg", -999.0);
      this->declare_parameter<double>("mission_origin_altitude_relative_to_home_m", 0.0);
      this->declare_parameter<std::string>(
        "mission_push_service", "/mavros/mission/push");
      _missionPushClient = create_client<mavros_msgs::srv::WaypointPush>(
        get_parameter("mission_push_service").as_string());

      //Declare rviz listener
      _initialPoseSubscription = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      std::bind(&MissionRoutePlannerNode::initialPoseCallback, this, std::placeholders::_1));

      _goalPoseSubscription = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10,
      std::bind(&MissionRoutePlannerNode::goalPoseCallback, this, std::placeholders::_1));

      _pathPublisher = create_publisher<nav_msgs::msg::Path>("/planned_path", 10);

      

      timer_ = this->create_wall_timer(
      1000ms, std::bind(&MissionRoutePlannerNode::timer_callback, this));
      
    }


    //For callback (Node execute this function below every 1000ms)
    // and interacting and updating parameters during runtime activity,
    // node always run in background, do not delete
    void timer_callback()
    {
      start_pose = this->get_parameter("start_pose").as_double_array();
      std::vector<rclcpp::Parameter> all_new_parameters{rclcpp::Parameter("start_pose", start_pose)};
      //RCLCPP_INFO(this->get_logger(), "Running Node ");

      this->set_parameters(all_new_parameters);
      sendQueuedMission();
    }
    
    std::vector<double> getStartPose(){
      return this->start_pose;
    }


    std::shared_ptr<OccupancyGrid> getOccupancyGrid(std::shared_ptr<octomap::OcTree> _octree)
    {
      shared_ptr<octomap::OcTree> tree = _octree;
      
      double min_x, min_y, min_z, max_x, max_y, max_z;
      tree->getMetricMin(min_x, min_y, min_z);
      tree->getMetricMax(max_x, max_y, max_z);
      
      const double res = tree->getResolution();
      const int nx = static_cast<int>(std::ceil((max_x - min_x) / res));
      const int ny = static_cast<int>(std::ceil((max_y - min_y) / res));
      const int nz = static_cast<int>(std::ceil((max_z - min_z) / res));

      auto grid = std::make_shared<OccupancyGrid>(
        nx, ny, nz, res, Waypoint{min_x, min_y, min_z});

      //being filling occupancy grid
      for(auto it = tree->begin_leafs(), end = tree->end_leafs(); it !=end; ++it)
      {
        if (!tree->isNodeOccupied(*it)) continue;

        const double half = it.getSize() / 2.0;
          const int i0 = (int)std::floor((it.getX() - half - min_x) / res + 1e-6);
          const int i1 = (int)std::floor((it.getX() + half - min_x) / res - 1e-6);
          const int j0 = (int)std::floor((it.getY() - half - min_y) / res + 1e-6);
          const int j1 = (int)std::floor((it.getY() + half - min_y) / res - 1e-6);
          const int k0 = (int)std::floor((it.getZ() - half - min_z) / res + 1e-6);
          const int k1 = (int)std::floor((it.getZ() + half - min_z) / res + 1e-6);

      for (int i = i0; i <= i1; ++i)
        for (int j = j0; j <= j1; ++j)
          for (int k = k0; k <= k1; ++k)
            grid->block(Index{i, j, k});
      }
      return grid;
    }


    
    private:

      // Callbacks/subscriptions/clients/etc
      rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr _octomapSubscription;

      rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr _initialPoseSubscription;
      rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr _goalPoseSubscription;
      rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr _pathPublisher;
      rclcpp::Client<mavros_msgs::srv::WaypointPush>::SharedPtr _missionPushClient;

      /// Paramater variables, i.e goal_pose, start pose
      std::vector<double> start_pose; 
      std::vector<double> goal_pose; 
      rclcpp::TimerBase::SharedPtr timer_;
      std::vector<mavros_msgs::msg::Waypoint> queuedMission_;
      std::vector<mavros_msgs::msg::Waypoint> lastUploadedMission_;
      bool missionUploadPending_{false};

      //Octree variables
      std::shared_ptr<octomap::OcTree> _octree;
      std::mutex _octreeMutex;
      std::string map_frame_id_;

      //OccupancyGrid, PathResult, etc
      std::shared_ptr<OccupancyGrid> grid;
      //<optional> meaning grid can be null at start if octomap is not available


    void initialPoseCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
      {
        const auto & p = msg->pose.pose.position;
        //const auto & q = msg->pose.pose.orientation;

        const double safety_margin = this->get_parameter("safety_margin").as_double();
        const double extra_margin = this->get_parameter("extra_margin").as_double();
        const double offset_above_ground = safety_margin + extra_margin;
        const double raised_z = p.z + offset_above_ground; // Raise z to prevent the safety margin from overlapping with the ground

        start_pose = {p.x, p.y, raised_z};
        this->set_parameter(rclcpp::Parameter("start_pose", start_pose));
        RCLCPP_INFO(get_logger(), "\033[94mInitial pose\033[0m set: %.2f %.2f %.2f", p.x, p.y, raised_z);

        // The grid only depends on the octomap, so don't rebuild it here.
        publishPath();
      }

    void goalPoseCallback(
      const geometry_msgs::msg::PoseStamped::SharedPtr msg)
      {
        const auto & p = msg->pose.position; //pos
        //const auto & q = msg->pose.orientation; //orientaiton

        const double safety_margin = this->get_parameter("safety_margin").as_double();
        const double extra_margin = this->get_parameter("extra_margin").as_double();
        const double offset_above_ground = safety_margin + extra_margin;
        const double raised_z = p.z + offset_above_ground; // Raise z to prevent the safety margin from overlapping with the ground

        goal_pose = {p.x, p.y, raised_z};
        RCLCPP_INFO(get_logger(), "\033[91mGoal pose\033[0m set: %.2f %.2f %.2f", p.x, p.y, raised_z);
        publishPath();
      }

    void octomapCallback(
        const octomap_msgs::msg::Octomap::SharedPtr msg)
    {
        octomap::AbstractOcTree* abstract = octomap_msgs::msgToMap(*msg);
        if (!abstract) {
            RCLCPP_ERROR(get_logger(), "Failed to convert OctoMap message.");
            return;
        }

        auto* tree = dynamic_cast<octomap::OcTree*>(abstract);
        if (!tree) {
            RCLCPP_ERROR(get_logger(), "Message is not an OcTree.");
            delete abstract;
            return;
        }
        else if (tree) {
          RCLCPP_INFO(get_logger(), "OctoMap initialized.");
        }


        //below is for updating the tree if we change the tree during runtime...
        //avoids race conditions
        std::lock_guard<std::mutex> lock(_octreeMutex);
        _octree.reset(tree);   // takes ownership, frees the previous tree
        map_frame_id_ = msg->header.frame_id;

        updateGridAndPublishPath();
    }

    void updateGridAndPublishPath()
    {
      if (!_octree) {
        return;
      }
      if (start_pose.size() != 3) {
        RCLCPP_ERROR(get_logger(), "Cannot build occupancy grid: start_pose must contain x, y, z");
        return;
      }

      RCLCPP_INFO(get_logger(), "Building occupancy grid...");
      grid = getOccupancyGrid(_octree);
      RCLCPP_INFO(get_logger(), "Occupancy grid complete.");

      RCLCPP_INFO(get_logger(), "Applying safety margin...");
      grid->set_safety_margin(
        this->get_parameter("safety_margin").as_double(),
        [this](double percent) {
          std::ostringstream percentage_stream;
          if (percent >= 100.0) {
            percentage_stream << "[100%]";
          } else {
            percentage_stream << '[' << std::fixed << std::setprecision(1) <<
              percent << "%]";
          }
          const std::string percentage = percentage_stream.str();
          int bar_width = 30;
          const bool interactive = isatty(STDOUT_FILENO);
          if (interactive) {
            struct winsize terminal_size {};
            if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &terminal_size) == 0 &&
              terminal_size.ws_col > 0)
            {
              const int fixed_width = static_cast<int>(percentage.size()) + 3;
              bar_width = std::max(
                1, static_cast<int>(terminal_size.ws_col) - fixed_width);
            }
          }
          const int filled = static_cast<int>(percent * bar_width / 100.0);
          std::string progress = percentage + " [";
          progress.append(filled, '#');
          progress.append(bar_width - filled, '-');
          progress += "]";

          if (interactive) {
            std::cout << "\r\033[2K" << progress << std::flush;
            if (percent == 100) {
              std::cout << '\n' << std::flush;
            }
          } else {
            RCLCPP_INFO(get_logger(), "%s", progress.c_str());
          }
        });
      RCLCPP_INFO(get_logger(), "Safety margin applied.");
      
      publishPath();
    }

    void publishPath()
    {
      if (!grid || start_pose.size() != 3 || goal_pose.size() != 3) {
        return;
      }

      const PlanRequest request{
        Waypoint{start_pose[0], start_pose[1], start_pose[2]},
        Waypoint{goal_pose[0], goal_pose[1], goal_pose[2]}};
      MissionPlanner planner(grid);
      planner.set_search_limits(
        static_cast<int>(this->get_parameter("max_iterations").as_int()),
        this->get_parameter("planning_timeout_s").as_double());
      const PlanStatus status = planner.validate(request);

      nav_msgs::msg::Path path;
      path.header.stamp = now();
      path.header.frame_id = map_frame_id_;

      if (status == PlanStatus::OK) {
        const PlanResult result = planner.plan(request);
        
        if (!result.success() || result.path.empty()) {
          RCLCPP_ERROR(
            get_logger(), "Path failed. Status: %s",
            mission_level_route_planner::to_string(result.status));
        } else {
          path.poses.reserve(result.path.size());
          for (const Index & index : result.path) {
            const Waypoint waypoint = grid->to_world(index);
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = waypoint.x;
            pose.pose.position.y = waypoint.y;
            pose.pose.position.z = waypoint.z;
            pose.pose.orientation.w = 1.0;
            path.poses.push_back(std::move(pose));
          }

          _pathPublisher->publish(path);
          uploadMission(path);
          
          if (!path.poses.empty()) {
            RCLCPP_INFO(get_logger(), "Path \033[92msuccessfully\033[0m generated.");

            RCLCPP_INFO(get_logger(), "Metrics:\n"
            "\t  Poses published:  %zu\n"
            "\t  Nodes expanded:   %d\n"
            "\t  Path length:      %.2f meters\n"
            "\t  Computation time: %.2f seconds",
            path.poses.size(), result.nodes_expanded, result.length_m, result.compute_time_s);
          }
        }
      } else {
        RCLCPP_ERROR(
          get_logger(), "Path failed. Status: %s",
          mission_level_route_planner::to_string(status));
      }
    }

    static bool sameMission(
      const std::vector<mavros_msgs::msg::Waypoint> & lhs,
      const std::vector<mavros_msgs::msg::Waypoint> & rhs)
    {
      if (lhs.size() != rhs.size()) {
        return false;
      }
      for (size_t i = 0; i < lhs.size(); ++i) {
        if (lhs[i].frame != rhs[i].frame ||
          lhs[i].command != rhs[i].command ||
          lhs[i].is_current != rhs[i].is_current ||
          lhs[i].autocontinue != rhs[i].autocontinue ||
          lhs[i].x_lat != rhs[i].x_lat ||
          lhs[i].y_long != rhs[i].y_long ||
          lhs[i].z_alt != rhs[i].z_alt)
        {
          return false;
        }
      }
      return true;
    }

    std::optional<std::vector<mavros_msgs::msg::Waypoint>> makeMission(
      const nav_msgs::msg::Path & path)
    {
      const double latitude_deg =
        get_parameter("mission_origin_latitude_deg").as_double();
      const double longitude_deg =
        get_parameter("mission_origin_longitude_deg").as_double();
      const double origin_altitude =
        get_parameter("mission_origin_altitude_relative_to_home_m").as_double();

      if (!std::isfinite(latitude_deg) || latitude_deg < -90.0 || latitude_deg > 90.0 ||
        !std::isfinite(longitude_deg) || longitude_deg < -180.0 || longitude_deg > 180.0 ||
        !std::isfinite(origin_altitude))
      {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Mission upload skipped: configure valid ENU origin latitude, longitude, and altitude parameters.");
        return std::nullopt;
      }

      constexpr double wgs84_a = 6378137.0;
      constexpr double wgs84_e2 = 6.69437999014e-3;
      const double latitude = latitude_deg * M_PI / 180.0;
      const double longitude = longitude_deg * M_PI / 180.0;
      const double sin_lat = std::sin(latitude);
      const double cos_lat = std::cos(latitude);
      const double sin_lon = std::sin(longitude);
      const double cos_lon = std::cos(longitude);
      const double prime_vertical_radius =
        wgs84_a / std::sqrt(1.0 - wgs84_e2 * sin_lat * sin_lat);
      const double origin_x = prime_vertical_radius * cos_lat * cos_lon;
      const double origin_y = prime_vertical_radius * cos_lat * sin_lon;
      const double origin_z =
        prime_vertical_radius * (1.0 - wgs84_e2) * sin_lat;
      const double second_eccentricity_squared =
        wgs84_e2 / (1.0 - wgs84_e2);

      std::vector<mavros_msgs::msg::Waypoint> mission;
      mission.reserve(path.poses.size());
      for (size_t i = 0; i < path.poses.size(); ++i) {
        const auto & position = path.poses[i].pose.position;
        if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
          !std::isfinite(position.z))
        {
          RCLCPP_ERROR(get_logger(), "Mission upload skipped: path contains a non-finite pose.");
          return std::nullopt;
        }

        const double ecef_x = origin_x -
          sin_lon * position.x - sin_lat * cos_lon * position.y +
          cos_lat * cos_lon * position.z;
        const double ecef_y = origin_y +
          cos_lon * position.x - sin_lat * sin_lon * position.y +
          cos_lat * sin_lon * position.z;
        const double ecef_z = origin_z +
          cos_lat * position.y + sin_lat * position.z;
        const double horizontal_radius = std::hypot(ecef_x, ecef_y);
        const double theta = std::atan2(ecef_z * wgs84_a, horizontal_radius *
          wgs84_a * std::sqrt(1.0 - wgs84_e2));
        const double sin_theta = std::sin(theta);
        const double cos_theta = std::cos(theta);
        const double latitude_out = std::atan2(
          ecef_z + second_eccentricity_squared *
          wgs84_a * std::sqrt(1.0 - wgs84_e2) * sin_theta * sin_theta * sin_theta,
          horizontal_radius - wgs84_e2 * wgs84_a *
          cos_theta * cos_theta * cos_theta);
        const double longitude_out = std::atan2(ecef_y, ecef_x);

        mavros_msgs::msg::Waypoint waypoint;
        waypoint.frame = mavros_msgs::msg::Waypoint::FRAME_GLOBAL_REL_ALT;
        waypoint.command = 16;  // MAV_CMD_NAV_WAYPOINT
        waypoint.is_current = i == 0;
        waypoint.autocontinue = true;
        waypoint.x_lat = latitude_out * 180.0 / M_PI;
        waypoint.y_long = longitude_out * 180.0 / M_PI;
        waypoint.z_alt = origin_altitude + position.z;
        mission.push_back(waypoint);
      }
      return mission;
    }

    void uploadMission(const nav_msgs::msg::Path & path)
    {
      const auto mission = makeMission(path);
      if (!mission || mission->empty()) {
        return;
      }

      if (missionUploadPending_) {
        queuedMission_ = *mission;
        return;
      }
      if (sameMission(lastUploadedMission_, *mission)) {
        queuedMission_.clear();
        return;
      }

      queuedMission_ = *mission;
      sendQueuedMission();
    }

    void sendQueuedMission()
    {
      if (missionUploadPending_ || queuedMission_.empty()) {
        return;
      }
      if (!_missionPushClient->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Mission upload pending: MAVROS mission-push service is unavailable.");
        return;
      }

      auto request = std::make_shared<mavros_msgs::srv::WaypointPush::Request>();
      request->start_index = 0;
      request->waypoints = queuedMission_;
      const auto requested_mission = queuedMission_;
      missionUploadPending_ = true;

      _missionPushClient->async_send_request(
        request,
        [this, requested_mission](
          rclcpp::Client<mavros_msgs::srv::WaypointPush>::SharedFuture future)
        {
          missionUploadPending_ = false;
          const auto response = future.get();
          if (!response->success ||
            response->wp_transfered != requested_mission.size())
          {
            RCLCPP_ERROR(
              get_logger(), "MAVROS mission upload failed (success=%s, transferred=%u/%zu).",
              response->success ? "true" : "false",
              response->wp_transfered, requested_mission.size());
            if (sameMission(queuedMission_, requested_mission)) {
              queuedMission_.clear();
            } else {
              sendQueuedMission();
            }
            return;
          }

          lastUploadedMission_ = requested_mission;
          RCLCPP_INFO(
            get_logger(), "Uploaded %zu mission waypoints to MAVROS.",
            requested_mission.size());
          if (sameMission(queuedMission_, requested_mission)) {
            queuedMission_.clear();
          } else {
            sendQueuedMission();
          }
        });
    }
  };



int main(int argc, char ** argv)
{
  (void) argc;
  (void) argv;

  if (std::getenv("RCUTILS_CONSOLE_OUTPUT_FORMAT") == nullptr &&
    setenv("RCUTILS_CONSOLE_OUTPUT_FORMAT", "[{severity}]: {message}", 0) != 0)
  {
    std::perror("Failed to set ROS console output format");
    return 1;
  }

  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionRoutePlannerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown(); 
  return 0;
}
