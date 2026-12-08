// Nav2 전역 경로 계획 플러그인: 직접 만든 A* (amr_nav_cpp/astar.hpp) 를 planner_server 에 붙인다.
//
// nav2_params_astar.yaml
//   planner_server:
//     ros__parameters:
//       planner_plugins: ["GridBased"]
//       GridBased:
//         plugin: "amr_nav_cpp::AStarPlanner"
//         cost_weight: 3.0
//         heuristic_weight: 1.0
//         allow_unknown: false
//         diagonal: true
//
// planner_server 가 목표를 받을 때마다 createPlan() 을 부른다. 여기서 하는 일은 세 가지뿐이다.
//   1. 시작·목표 좌표(m)를 코스트맵 칸으로 바꾼다
//   2. 코스트맵을 Grid 로 복사해 A* 를 돌린다
//   3. 칸 목록을 다시 좌표(m)로 바꿔 nav_msgs/Path 로 돌려준다
#include <cmath>
#include <memory>
#include <string>

#include "amr_nav_cpp/astar.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace amr_nav_cpp
{

class AStarPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> /*tf*/,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    name_ = name;
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    costmap_ = costmap_ros->getCostmap();
    frame_ = costmap_ros->getGlobalFrameID();
    using nav2_util::declare_parameter_if_not_declared;
    declare_parameter_if_not_declared(node, name + ".cost_weight", rclcpp::ParameterValue(3.0));
    declare_parameter_if_not_declared(node, name + ".heuristic_weight", rclcpp::ParameterValue(1.0));
    declare_parameter_if_not_declared(node, name + ".allow_unknown", rclcpp::ParameterValue(false));
    declare_parameter_if_not_declared(node, name + ".diagonal", rclcpp::ParameterValue(true));
    node->get_parameter(name + ".cost_weight", params_.cost_weight);
    node->get_parameter(name + ".heuristic_weight", params_.heuristic_weight);
    node->get_parameter(name + ".allow_unknown", params_.allow_unknown);
    node->get_parameter(name + ".diagonal", params_.diagonal);
    RCLCPP_INFO(
      logger_, "[%s] A* 설정: cost_weight=%.1f heuristic_weight=%.1f allow_unknown=%d diagonal=%d",
      name_.c_str(), params_.cost_weight, params_.heuristic_weight, params_.allow_unknown, params_.diagonal);
  }

  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    const auto t0 = clock_->now();
    unsigned int sx, sy, gx, gy;
    if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy)) {
      throw nav2_core::StartOutsideMapBounds("시작점이 코스트맵 밖");
    }
    if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy)) {
      throw nav2_core::GoalOutsideMapBounds("목표가 코스트맵 밖");
    }

    Grid grid;
    {
      // 코스트맵은 다른 스레드가 갱신하므로 복사하는 동안 잠근다
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
      grid.width = static_cast<int>(costmap_->getSizeInCellsX());
      grid.height = static_cast<int>(costmap_->getSizeInCellsY());
      const unsigned char * data = costmap_->getCharMap();
      grid.cost.assign(data, data + static_cast<size_t>(grid.width) * grid.height);
    }

    Result r = amr_nav_cpp::plan(
      grid, {static_cast<int>(sx), static_cast<int>(sy)}, {static_cast<int>(gx), static_cast<int>(gy)},
      params_, cancel_checker);

    switch (r.status) {
      case Status::OK: break;
      case Status::START_BLOCKED: throw nav2_core::StartOccupied("시작 칸이 장애물 또는 inscribed");
      case Status::GOAL_BLOCKED: throw nav2_core::GoalOccupied("목표 칸이 장애물 또는 inscribed");
      case Status::CANCELLED: throw nav2_core::PlannerCancelled("계획 취소");
      case Status::LIMIT: throw nav2_core::PlannerTimedOut("탐색량 한도 초과");
      default: throw nav2_core::NoValidPathCouldBeFound("경로 없음");
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = frame_;
    path.header.stamp = clock_->now();
    for (size_t i = 0; i < r.cells.size(); ++i) {
      geometry_msgs::msg::PoseStamped p;
      p.header = path.header;
      costmap_->mapToWorld(r.cells[i].first, r.cells[i].second, p.pose.position.x, p.pose.position.y);
      // 진행 방향을 자세로 넣는다 (컨트롤러가 경로 방향을 참고한다)
      const size_t j = std::min(i + 1, r.cells.size() - 1);
      const size_t k = (j == i && i > 0) ? i - 1 : i;
      const double yaw = std::atan2(
        r.cells[j].second - r.cells[k].second, r.cells[j].first - r.cells[k].first);
      p.pose.orientation.z = std::sin(yaw / 2.0);
      p.pose.orientation.w = std::cos(yaw / 2.0);
      path.poses.push_back(p);
    }
    // 첫 점은 실제 시작 위치, 마지막 점은 목표 자세 그대로
    if (!path.poses.empty()) {
      path.poses.front().pose.position = start.pose.position;
      path.poses.back().pose = goal.pose;
    }
    RCLCPP_DEBUG(
      logger_, "A*: %zu 점, 길이 %.2f m, 펼친 노드 %d, %.1f ms", path.poses.size(),
      path_length(r.cells) * costmap_->getResolution(), r.expansions,
      (clock_->now() - t0).seconds() * 1000.0);
    return path;
  }

private:
  std::string name_;
  std::string frame_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  rclcpp::Logger logger_{rclcpp::get_logger("AStarPlanner")};
  rclcpp::Clock::SharedPtr clock_;
  AStarParams params_;
};

}  // namespace amr_nav_cpp

PLUGINLIB_EXPORT_CLASS(amr_nav_cpp::AStarPlanner, nav2_core::GlobalPlanner)
