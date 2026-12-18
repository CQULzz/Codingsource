/**
 * @file local_coverage_planner.cpp
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that ensures coverage in the surroundings of the robot
 * @version 0.1
 * @date 2021-05-31
 *
 * @copyright Copyright (c) 2021
 *
 */

#include "local_coverage_planner/local_coverage_planner.h"

#include <iomanip>
#include <iostream>
#include <locale>

namespace local_coverage_planner_ns {
const std::string LocalCoveragePlanner::kRuntimeUnit = "us";

bool LocalCoveragePlannerParameter::ReadParameters(rclcpp::Node::SharedPtr nh) {
  nh->get_parameter("kMinAddPointNumSmall", kMinAddPointNum);
  nh->get_parameter("kMinAddFrontierPointNum", kMinAddFrontierPointNum);
  nh->get_parameter("kLocalPathOptimizationItrMax",
                    kLocalPathOptimizationItrMax);
  std::string strategy = "top1";
  nh->get_parameter("kViewPointSelectionStrategy", strategy);
  nh->get_parameter("kViewPointSelectionLogPath", kViewPointSelectionLogPath);
  try {
    kViewPointSelectionStrategy = ParseViewPointSelectionStrategy(strategy);
  } catch (const std::invalid_argument &error) {
    RCLCPP_FATAL(nh->get_logger(), "%s", error.what());
    throw;
  }

  return true;
}
LocalCoveragePlanner::LocalCoveragePlanner(rclcpp::Node::SharedPtr nh)
    : logger_(nh->get_logger()), lookahead_point_update_(false),
      use_frontier_(true), local_coverage_complete_(false) {
  parameters_.ReadParameters(nh);

  const std::string strategy =
      ViewPointSelectionStrategyName(parameters_.kViewPointSelectionStrategy);
  const auto &log_path = parameters_.kViewPointSelectionLogPath;
  RCLCPP_INFO(logger_,
              "Local coverage planner kViewPointSelectionStrategy='%s', "
              "kViewPointSelectionLogPath='%s'",
              strategy.c_str(), log_path.c_str());
  std::cout << "Local coverage planner kViewPointSelectionStrategy='" << strategy
            << "', kViewPointSelectionLogPath='" << log_path << "'" << std::endl;

  if (log_path.empty()) {
    return;
  }

  viewpoint_selection_log_.open(log_path, std::ios::out | std::ios::trunc);
  if (!viewpoint_selection_log_) {
    const std::string error =
        "Could not open viewpoint selection log '" + log_path + "'";
    RCLCPP_FATAL(logger_, "%s", error.c_str());
    throw std::runtime_error(error);
  }

  viewpoint_selection_log_.imbue(std::locale::classic());
  viewpoint_selection_log_ << std::fixed << std::setprecision(6)
      << "planning_cycle_id,opt_itr,is_adopted,queue_type,step_in_queue,strategy,"
         "eligible_count,threshold,top1_id,top1_gain,top1_x,top1_y,top1_z,"
         "has_top2,top2_id,top2_gain,top2_x,top2_y,top2_z,selected_rank,"
         "selected_id,selected_gain,selected_x,selected_y,selected_z,skipped_id,"
         "fallback_to_top1,dx_m,dy_m,dist_xy_m,"
         "is_fallback,dx_1s_m,dy_1s_m,dist_xy_1s_m\n";
  viewpoint_selection_log_.flush();
  if (!viewpoint_selection_log_) {
    const std::string error =
        "Could not write viewpoint selection log header to '" + log_path + "'";
    RCLCPP_FATAL(logger_, "%s", error.c_str());
    throw std::runtime_error(error);
  }
}

int LocalCoveragePlanner::GetBoundaryViewpointIndex(
    const exploration_path_ns::ExplorationPath &global_path) {
  int boundary_viewpoint_index = robot_viewpoint_ind_;
  if (!global_path.nodes_.empty()) {
    if (viewpoint_manager_->InLocalPlanningHorizon(
            global_path.nodes_.front().position_)) {
      for (int i = 0; i < global_path.nodes_.size(); i++) {
        if (global_path.nodes_[i].type_ ==
                exploration_path_ns::NodeType::GLOBAL_VIEWPOINT ||
            global_path.nodes_[i].type_ ==
                exploration_path_ns::NodeType::HOME ||
            !viewpoint_manager_->InLocalPlanningHorizon(
                global_path.nodes_[i].position_)) {
          break;
        }
        boundary_viewpoint_index =
            viewpoint_manager_->GetNearestCandidateViewPointInd(
                global_path.nodes_[i].position_);
      }
    }
  }
  return boundary_viewpoint_index;
}

void LocalCoveragePlanner::GetBoundaryViewpointIndices(
    exploration_path_ns::ExplorationPath global_path) {
  start_viewpoint_ind_ = GetBoundaryViewpointIndex(global_path);
  global_path.Reverse();
  end_viewpoint_ind_ = GetBoundaryViewpointIndex(global_path);
}

void LocalCoveragePlanner::GetNavigationViewPointIndices(
    exploration_path_ns::ExplorationPath global_path,
    std::vector<int> &navigation_viewpoint_indices) {
  // Get start and end point
  robot_viewpoint_ind_ =
      viewpoint_manager_->GetNearestCandidateViewPointInd(robot_position_);
  lookahead_viewpoint_ind_ =
      viewpoint_manager_->GetNearestCandidateViewPointInd(lookahead_point_);
  if (!lookahead_point_update_ ||
      !viewpoint_manager_->InRange(lookahead_viewpoint_ind_)) {
    lookahead_viewpoint_ind_ = robot_viewpoint_ind_;
  }
  // Get connecting viewpoints to the global path
  GetBoundaryViewpointIndices(global_path);

  // Update the coverage with viewpoints that must visit
  navigation_viewpoint_indices.push_back(start_viewpoint_ind_);
  navigation_viewpoint_indices.push_back(end_viewpoint_ind_);
  navigation_viewpoint_indices.push_back(robot_viewpoint_ind_);
  navigation_viewpoint_indices.push_back(lookahead_viewpoint_ind_);
}

void LocalCoveragePlanner::UpdateViewPointCoveredPoint(
    std::vector<bool> &point_list, int viewpoint_index, bool use_array_ind) {
  for (const auto &point_ind : viewpoint_manager_->GetViewPointCoveredPointList(
           viewpoint_index, use_array_ind)) {
    MY_ASSERT(misc_utils_ns::InRange<bool>(point_list, point_ind));
    point_list[point_ind] = true;
  }
}
void LocalCoveragePlanner::UpdateViewPointCoveredFrontierPoint(
    std::vector<bool> &frontier_point_list, int viewpoint_index,
    bool use_array_ind) {
  for (const auto &point_ind :
       viewpoint_manager_->GetViewPointCoveredFrontierPointList(
           viewpoint_index, use_array_ind)) {
    MY_ASSERT(misc_utils_ns::InRange<bool>(frontier_point_list, point_ind));
    frontier_point_list[point_ind] = true;
  }
}

void LocalCoveragePlanner::EnqueueViewpointCandidates(
    std::vector<std::pair<int, int>> &cover_point_queue,
    std::vector<std::pair<int, int>> &frontier_queue,
    const std::vector<bool> &covered_point_list,
    const std::vector<bool> &covered_frontier_point_list,
    const std::vector<int> &selected_viewpoint_array_indices) {
  for (const auto &viewpoint_index :
       viewpoint_manager_->GetViewPointCandidateIndices()) {
    if (viewpoint_manager_->ViewPointVisited(viewpoint_index) ||
        !viewpoint_manager_->ViewPointInExploringCell(viewpoint_index)) {
      continue;
    }
    int viewpoint_array_index =
        viewpoint_manager_->GetViewPointArrayInd(viewpoint_index);
    if (std::find(selected_viewpoint_array_indices.begin(),
                  selected_viewpoint_array_indices.end(),
                  viewpoint_array_index) !=
        selected_viewpoint_array_indices.end()) {
      continue;
    }
    int covered_point_num = viewpoint_manager_->GetViewPointCoveredPointNum(
        covered_point_list, viewpoint_array_index, true);
    if (covered_point_num >= parameters_.kMinAddPointNum) {
      cover_point_queue.emplace_back(covered_point_num, viewpoint_index);
    } else if (use_frontier_) {
      int covered_frontier_point_num =
          viewpoint_manager_->GetViewPointCoveredFrontierPointNum(
              covered_frontier_point_list, viewpoint_array_index, true);
      if (covered_frontier_point_num >= parameters_.kMinAddFrontierPointNum) {
        frontier_queue.emplace_back(covered_frontier_point_num,
                                    viewpoint_index);
      }
    }
  }

  // Sort the queue
  std::sort(cover_point_queue.begin(), cover_point_queue.end(), SortPairInRev);
  if (use_frontier_) {
    std::sort(frontier_queue.begin(), frontier_queue.end(), SortPairInRev);
  }
}

void LocalCoveragePlanner::SelectViewPoint(
    std::vector<std::pair<int, int>> queue_copy,
    std::vector<bool> covered_copy, std::vector<int> &selected_viewpoint_indices,
    int opt_itr, bool use_frontier) {
  const int min_add_num = use_frontier ? parameters_.kMinAddFrontierPointNum
                                       : parameters_.kMinAddPointNum;
  std::size_t step_in_queue = 0;
  while (!queue_copy.empty()) {
    const auto decision = ChooseViewPoint(
        queue_copy, min_add_num, parameters_.kViewPointSelectionStrategy);
    if (!decision) {
      break;
    }

    selection_records_.push_back(
        {opt_itr, use_frontier, ++step_in_queue, min_add_num, *decision});

    const int chosen_idx = decision->selected_rank - 1;
    const int selected_id = decision->SelectedCandidate().second;
    if (use_frontier) {
      UpdateViewPointCoveredFrontierPoint(covered_copy, selected_id);
    } else {
      UpdateViewPointCoveredPoint(covered_copy, selected_id);
    }
    selected_viewpoint_indices.push_back(selected_id);
    queue_copy.erase(queue_copy.begin() + chosen_idx);

    for (auto &candidate : queue_copy) {
      candidate.first = use_frontier
          ? viewpoint_manager_->GetViewPointCoveredFrontierPointNum(
                covered_copy, candidate.second)
          : viewpoint_manager_->GetViewPointCoveredPointNum(
                covered_copy, candidate.second);
    }
  }
}

void LocalCoveragePlanner::SelectViewPointFromFrontierQueue(
    std::vector<std::pair<int, int>> frontier_queue,
    std::vector<bool> frontier_covered,
    std::vector<int> &selected_viewpoint_indices, int opt_itr) {
  if (!use_frontier_ || frontier_queue.empty()) {
    return;
  }

  for (int ind : selected_viewpoint_indices) {
    UpdateViewPointCoveredFrontierPoint(frontier_covered, ind);
  }
  for (auto &candidate : frontier_queue) {
    candidate.first = viewpoint_manager_->GetViewPointCoveredFrontierPointNum(
        frontier_covered, candidate.second);
  }
  SelectViewPoint(std::move(frontier_queue), std::move(frontier_covered),
                  selected_viewpoint_indices, opt_itr, true);
}

void LocalCoveragePlanner::FlushViewPointSelectionLog() {
  auto &csv = viewpoint_selection_log_;
  if (!csv.is_open()) {
    selection_records_.clear();
    return;
  }

  const std::string strategy =
      ViewPointSelectionStrategyName(parameters_.kViewPointSelectionStrategy);
  for (const auto &record : selection_records_) {
    const auto &decision = record.decision;
    const auto &selected = decision.SelectedCandidate();
    const auto top1_position =
        viewpoint_manager_->GetViewPointPosition(decision.top1.second);
    const auto selected_position =
        viewpoint_manager_->GetViewPointPosition(selected.second);
    const auto top2_position = decision.top2
        ? viewpoint_manager_->GetViewPointPosition(decision.top2->second)
        : geometry_msgs::msg::Point{};

    csv << planning_cycle_id_ << ',' << record.opt_itr << ','
        << (record.opt_itr == best_itr_ ? 1 : 0) << ','
        << (record.use_frontier ? "frontier" : "surface") << ','
        << record.step_in_queue << ',' << strategy << ','
        << decision.eligible_count << ',' << record.threshold << ','
        << decision.top1.second << ',' << decision.top1.first << ','
        << top1_position.x << ',' << top1_position.y << ',' << top1_position.z
        << ',' << (decision.top2 ? 1 : 0) << ',';
    if (decision.top2) {
      csv << decision.top2->second << ',' << decision.top2->first << ','
          << top2_position.x << ',' << top2_position.y << ',' << top2_position.z;
    } else {
      csv << ",,,,";
    }
    csv << ',' << decision.selected_rank << ',' << selected.second << ','
        << selected.first << ',' << selected_position.x << ','
        << selected_position.y << ',' << selected_position.z << ',';
    if (decision.skipped_id) {
      csv << *decision.skipped_id;
    }
    csv << ',' << (decision.fallback_to_top1 ? 1 : 0) << ',';
    if (decision.top2) {
      const auto offset = CalculateViewPointXYOffset(
          top1_position.x, top1_position.y, top2_position.x, top2_position.y);
      csv << offset.dx_m << ',' << offset.dy_m << ',' << offset.dist_xy_m;
    } else {
      csv << ",,";
    }
    const auto offset1s = CalculateViewPointXYOffset(
        top1_position.x, top1_position.y,
        selected_position.x, selected_position.y);
    csv << ',' << (decision.is_fallback ? 1 : 0) << ','
        << offset1s.dx_m << ',' << offset1s.dy_m << ',' << offset1s.dist_xy_m
        << '\n';
  }
  csv.flush();
  selection_records_.clear();
  if (!csv) {
    RCLCPP_ERROR(logger_, "Could not write viewpoint selection log '%s'",
                 parameters_.kViewPointSelectionLogPath.c_str());
    csv.close();
  }
}

exploration_path_ns::ExplorationPath LocalCoveragePlanner::SolveTSP(
    const std::vector<int> &selected_viewpoint_indices,
    std::vector<int> &ordered_viewpoint_indices)

{
  // nav_msgs::msg::Path tsp_path;
  exploration_path_ns::ExplorationPath tsp_path;

  if (selected_viewpoint_indices.empty()) {
    return tsp_path;
  }

  // Get start and end index
  int start_ind = selected_viewpoint_indices.size() - 1;
  int end_ind = selected_viewpoint_indices.size() - 1;
  int robot_ind = 0;
  int lookahead_ind = 0;

  for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
    if (selected_viewpoint_indices[i] == start_viewpoint_ind_) {
      start_ind = i;
    }
    if (selected_viewpoint_indices[i] == end_viewpoint_ind_) {
      end_ind = i;
    }
    if (selected_viewpoint_indices[i] == robot_viewpoint_ind_) {
      robot_ind = i;
    }
    if (selected_viewpoint_indices[i] == lookahead_viewpoint_ind_) {
      lookahead_ind = i;
    }
  }

  bool has_start_end_dummy = start_ind != end_ind;
  bool has_robot_lookahead_dummy = robot_ind != lookahead_ind;

  // Get distance matrix
  int node_size;
  if (has_start_end_dummy && has_robot_lookahead_dummy) {
    node_size = selected_viewpoint_indices.size() + 2;
  } else if (has_start_end_dummy || has_robot_lookahead_dummy) {
    node_size = selected_viewpoint_indices.size() + 1;
  } else {
    node_size = selected_viewpoint_indices.size();
  }
  misc_utils_ns::Timer find_path_timer("find path");
  find_path_timer.Start();
  std::vector<std::vector<int>> distance_matrix(node_size,
                                                std::vector<int>(node_size, 0));
  std::vector<int> tmp;
  for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
    int from_ind = selected_viewpoint_indices[i];
    // int from_graph_idx = graph_index_map_[from_ind];
    for (int j = 0; j < i; j++) {
      int to_ind = selected_viewpoint_indices[j];
      nav_msgs::msg::Path path =
          viewpoint_manager_->GetViewPointShortestPath(from_ind, to_ind);
      double path_length = misc_utils_ns::GetPathLength(path);
      //   int to_graph_idx = graph_index_map_[to_ind];
      //   double path_length =
      //       misc_utils_ns::AStarSearch(candidate_viewpoint_graph_,
      //       candidate_viewpoint_dist_,
      //                                  candidate_viewpoint_position_,
      //                                  from_graph_idx, to_graph_idx, false,
      //                                  tmp);
      distance_matrix[i][j] = static_cast<int>(10 * path_length);
    }
  }

  for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
    for (int j = i + 1; j < selected_viewpoint_indices.size(); j++) {
      distance_matrix[i][j] = distance_matrix[j][i];
    }
  }

  // Add a dummy node to connect the start and end nodes
  if (has_start_end_dummy && has_robot_lookahead_dummy) {
    int start_end_dummy_node_ind = node_size - 1;
    int robot_lookahead_dummy_node_ind = node_size - 2;
    for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
      if (i == start_ind || i == end_ind) {
        distance_matrix[i][start_end_dummy_node_ind] = 0;
        distance_matrix[start_end_dummy_node_ind][i] = 0;
      } else {
        distance_matrix[i][start_end_dummy_node_ind] = 9999;
        distance_matrix[start_end_dummy_node_ind][i] = 9999;
      }
      if (i == robot_ind || i == lookahead_ind) {
        distance_matrix[i][robot_lookahead_dummy_node_ind] = 0;
        distance_matrix[robot_lookahead_dummy_node_ind][i] = 0;
      } else {
        distance_matrix[i][robot_lookahead_dummy_node_ind] = 9999;
        distance_matrix[robot_lookahead_dummy_node_ind][i] = 9999;
      }
    }

    distance_matrix[start_end_dummy_node_ind][robot_lookahead_dummy_node_ind] =
        9999;
    distance_matrix[robot_lookahead_dummy_node_ind][start_end_dummy_node_ind] =
        9999;
  } else if (has_start_end_dummy) {
    int end_node_ind = node_size - 1;
    for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
      if (i == start_ind || i == end_ind) {
        distance_matrix[i][end_node_ind] = 0;
        distance_matrix[end_node_ind][i] = 0;
      } else {
        distance_matrix[i][end_node_ind] = 9999;
        distance_matrix[end_node_ind][i] = 9999;
      }
    }
  } else if (has_robot_lookahead_dummy) {
    int end_node_ind = node_size - 1;
    for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
      if (i == robot_ind || i == lookahead_ind) {
        distance_matrix[i][end_node_ind] = 0;
        distance_matrix[end_node_ind][i] = 0;
      } else {
        distance_matrix[i][end_node_ind] = 9999;
        distance_matrix[end_node_ind][i] = 9999;
      }
    }
  }

  find_path_timer.Stop(false);
  find_path_runtime_ += find_path_timer.GetDuration(kRuntimeUnit);

  misc_utils_ns::Timer tsp_timer("tsp");
  tsp_timer.Start();

  tsp_solver_ns::DataModel data;
  data.distance_matrix = distance_matrix;
  data.depot = start_ind;

  tsp_solver_ns::TSPSolver tsp_solver(data);
  tsp_solver.Solve();

  std::vector<int> path_index;
  if (has_start_end_dummy) {
    tsp_solver.getSolutionNodeIndex(path_index, true);
  } else {
    tsp_solver.getSolutionNodeIndex(path_index, false);
  }

  // Get rid of the dummy node connecting the robot and lookahead point
  for (int i = 0; i < path_index.size(); i++) {
    if (path_index[i] >= selected_viewpoint_indices.size() ||
        path_index[i] < 0) {
      path_index.erase(path_index.begin() + i);
      i--;
    }
  }

  ordered_viewpoint_indices.clear();
  for (int i = 0; i < path_index.size(); i++) {
    ordered_viewpoint_indices.push_back(
        selected_viewpoint_indices[path_index[i]]);
  }

  // Add the end node index
  if (start_ind == end_ind && !path_index.empty()) {
    path_index.push_back(path_index[0]);
  }

  tsp_timer.Stop(false);
  tsp_runtime_ += tsp_timer.GetDuration(kRuntimeUnit);

  if (path_index.size() > 1) {
    int cur_ind;
    int next_ind;
    int from_graph_idx;
    int to_graph_idx;

    for (int i = 0; i < path_index.size() - 1; i++) {
      cur_ind = selected_viewpoint_indices[path_index[i]];
      next_ind = selected_viewpoint_indices[path_index[i + 1]];

      //   from_graph_idx = graph_index_map_[cur_ind];
      //   to_graph_idx = graph_index_map_[next_ind];

      // Add viewpoint node
      // int cur_array_ind = grid_->GetArrayInd(cur_ind);
      // geometry_msgs::msg::Point cur_node_position =
      // viewpoints_[cur_array_ind].GetPosition();
      geometry_msgs::msg::Point cur_node_position =
          viewpoint_manager_->GetViewPointPosition(cur_ind);
      exploration_path_ns::Node cur_node(
          cur_node_position, exploration_path_ns::NodeType::LOCAL_VIEWPOINT);
      cur_node.local_viewpoint_ind_ = cur_ind;
      if (cur_ind == robot_viewpoint_ind_) {
        cur_node.type_ = exploration_path_ns::NodeType::ROBOT;
      } else if (cur_ind == lookahead_viewpoint_ind_) {
        int covered_point_num =
            viewpoint_manager_->GetViewPointCoveredPointNum(cur_ind);
        int covered_frontier_num =
            viewpoint_manager_->GetViewPointCoveredFrontierPointNum(cur_ind);
        if (covered_point_num > parameters_.kMinAddPointNum ||
            covered_frontier_num > parameters_.kMinAddFrontierPointNum) {
          cur_node.type_ = exploration_path_ns::NodeType::LOCAL_VIEWPOINT;
        } else {
          cur_node.type_ = exploration_path_ns::NodeType::LOOKAHEAD_POINT;
        }
      } else if (cur_ind == start_viewpoint_ind_) {
        cur_node.type_ = exploration_path_ns::NodeType::LOCAL_PATH_START;
      } else if (cur_ind == end_viewpoint_ind_) {
        cur_node.type_ = exploration_path_ns::NodeType::LOCAL_PATH_END;
      }
      tsp_path.Append(cur_node);

      nav_msgs::msg::Path path_between_viewpoints =
          viewpoint_manager_->GetViewPointShortestPath(cur_ind, next_ind);

      //   std::vector<int> path_graph_indices;
      //   misc_utils_ns::AStarSearch(candidate_viewpoint_graph_,
      //   candidate_viewpoint_dist_, candidate_viewpoint_position_,
      //                              from_graph_idx, to_graph_idx, true,
      //                              path_graph_indices);
      // Add viapoint nodes;
      //   if (path_graph_indices.size() > 2)
      if (path_between_viewpoints.poses.size() > 2) {
        // for (int j = 1; j < path_graph_indices.size() - 1; j++)
        for (int j = 1; j < path_between_viewpoints.poses.size() - 1; j++) {
          //   int graph_idx = path_graph_indices[j];
          //   int ind = candidate_indices_[graph_idx];
          exploration_path_ns::Node node;
          node.type_ = exploration_path_ns::NodeType::LOCAL_VIA_POINT;
          node.local_viewpoint_ind_ = -1;
          //   geometry_msgs::msg::Point node_position =
          //   viewpoint_manager_->GetViewPointPosition(ind); node.position_.x()
          //   = node_position.x; node.position_.y() = node_position.y;
          //   node.position_.z() = node_position.z;
          node.position_.x() = path_between_viewpoints.poses[j].pose.position.x;
          node.position_.y() = path_between_viewpoints.poses[j].pose.position.y;
          node.position_.z() = path_between_viewpoints.poses[j].pose.position.z;
          tsp_path.Append(node);
        }
      }

      geometry_msgs::msg::Point next_node_position =
          viewpoint_manager_->GetViewPointPosition(next_ind);
      exploration_path_ns::Node next_node(
          next_node_position, exploration_path_ns::NodeType::LOCAL_VIEWPOINT);
      next_node.local_viewpoint_ind_ = next_ind;
      if (next_ind == robot_viewpoint_ind_) {
        next_node.type_ = exploration_path_ns::NodeType::ROBOT;
      } else if (next_ind == lookahead_viewpoint_ind_) {
        next_node.type_ = exploration_path_ns::NodeType::LOOKAHEAD_POINT;
      } else if (next_ind == start_viewpoint_ind_) {
        next_node.type_ = exploration_path_ns::NodeType::LOCAL_PATH_START;
      } else if (next_ind == end_viewpoint_ind_) {
        next_node.type_ = exploration_path_ns::NodeType::LOCAL_PATH_END;
      }
      tsp_path.Append(next_node);
    }
  }

  return tsp_path;
}

exploration_path_ns::ExplorationPath
LocalCoveragePlanner::SolveLocalCoverageProblem(
    const exploration_path_ns::ExplorationPath &global_path,
    int uncovered_point_num, int uncovered_frontier_point_num,
    bool defer_selection_log) {
  ++planning_cycle_id_;
  best_itr_ = -1;
  selection_records_.clear();

  exploration_path_ns::ExplorationPath local_path;

  find_path_runtime_ = 0;
  viewpoint_sampling_runtime_ = 0;
  tsp_runtime_ = 0;

  local_coverage_complete_ = false;

  misc_utils_ns::Timer find_path_timer("find path");
  find_path_timer.Start();

  std::vector<int> navigation_viewpoint_indices;
  GetNavigationViewPointIndices(global_path, navigation_viewpoint_indices);

  find_path_timer.Stop(false);
  find_path_runtime_ += find_path_timer.GetDuration(kRuntimeUnit);

  // Sampling viewpoints
  misc_utils_ns::Timer viewpoint_sampling_timer("viewpoint sampling");
  viewpoint_sampling_timer.Start();

  std::vector<bool> covered(uncovered_point_num, false);
  std::vector<bool> frontier_covered(uncovered_frontier_point_num, false);

  std::vector<int> pre_selected_viewpoint_array_indices;
  std::vector<int> reused_viewpoint_indices;
  for (auto &viewpoint_array_ind : last_selected_viewpoint_array_indices_) {
    if (viewpoint_manager_->ViewPointVisited(viewpoint_array_ind, true) ||
        !viewpoint_manager_->IsViewPointCandidate(viewpoint_array_ind, true)) {
      continue;
    }
    int covered_point_num = viewpoint_manager_->GetViewPointCoveredPointNum(
        covered, viewpoint_array_ind, true);
    if (covered_point_num >= parameters_.kMinAddPointNum) {
      reused_viewpoint_indices.push_back(
          viewpoint_manager_->GetViewPointInd(viewpoint_array_ind));
    } else if (use_frontier_) {
      int covered_frontier_point_num =
          viewpoint_manager_->GetViewPointCoveredFrontierPointNum(
              frontier_covered, viewpoint_array_ind, true);
      if (covered_frontier_point_num >= parameters_.kMinAddFrontierPointNum) {
        reused_viewpoint_indices.push_back(
            viewpoint_manager_->GetViewPointInd(viewpoint_array_ind));
      }
    }
  }

  for (const auto &ind : reused_viewpoint_indices) {
    int viewpoint_array_ind = viewpoint_manager_->GetViewPointArrayInd(ind);
    pre_selected_viewpoint_array_indices.push_back(viewpoint_array_ind);
  }
  for (const auto &ind : navigation_viewpoint_indices) {
    int array_ind = viewpoint_manager_->GetViewPointArrayInd(ind);
    pre_selected_viewpoint_array_indices.push_back(array_ind);
  }

  // Update coverage
  for (auto &viewpoint_array_ind : pre_selected_viewpoint_array_indices) {
    // Update covered points and frontiers
    UpdateViewPointCoveredPoint(covered, viewpoint_array_ind, true);
    if (use_frontier_) {
      UpdateViewPointCoveredFrontierPoint(frontier_covered, viewpoint_array_ind,
                                          true);
    }
  }

  // Enqueue candidate viewpoints
  std::vector<std::pair<int, int>> queue;
  std::vector<std::pair<int, int>> frontier_queue;
  EnqueueViewpointCandidates(queue, frontier_queue, covered, frontier_covered,
                             pre_selected_viewpoint_array_indices);

  viewpoint_sampling_timer.Stop(false, kRuntimeUnit);
  viewpoint_sampling_runtime_ +=
      viewpoint_sampling_timer.GetDuration(kRuntimeUnit);

  std::vector<int> ordered_viewpoint_indices;
  if (!queue.empty() && queue[0].first > parameters_.kMinAddPointNum) {
    double min_path_length = DBL_MAX;
    for (int itr = 0; itr < parameters_.kLocalPathOptimizationItrMax; itr++) {
      std::vector<int> selected_viewpoint_indices_itr;

      // Select from the queue
      misc_utils_ns::Timer select_viewpoint_timer("select viewpoints");
      select_viewpoint_timer.Start();
      SelectViewPoint(queue, covered, selected_viewpoint_indices_itr, itr, false);
      // The frontier selector takes fresh copies for each trial.
      SelectViewPointFromFrontierQueue(frontier_queue, frontier_covered,
                                       selected_viewpoint_indices_itr, itr);

      // Add viewpoints from last planning cycle
      for (const auto &ind : reused_viewpoint_indices) {
        selected_viewpoint_indices_itr.push_back(ind);
      }
      // Add viewpoints for navigation
      for (const auto &ind : navigation_viewpoint_indices) {
        selected_viewpoint_indices_itr.push_back(ind);
      }

      misc_utils_ns::UniquifyIntVector(selected_viewpoint_indices_itr);

      select_viewpoint_timer.Stop(false, kRuntimeUnit);
      viewpoint_sampling_runtime_ +=
          select_viewpoint_timer.GetDuration(kRuntimeUnit);

      // Solve the TSP problem
      exploration_path_ns::ExplorationPath local_path_itr;
      local_path_itr =
          SolveTSP(selected_viewpoint_indices_itr, ordered_viewpoint_indices);

      double path_length = local_path_itr.GetLength();
      if (!local_path_itr.nodes_.empty() && path_length < min_path_length) {
        min_path_length = path_length;
        local_path = local_path_itr;
        best_itr_ = itr;
        last_selected_viewpoint_indices_ = ordered_viewpoint_indices;
      }
    }
  } else {
    misc_utils_ns::Timer select_viewpoint_timer("viewpoint sampling");
    select_viewpoint_timer.Start();

    // std::cout << "entering tsp routine" << std::endl;
    std::vector<int> selected_viewpoint_indices_itr;

    // Add viewpoints from last planning cycle
    for (const auto &ind : reused_viewpoint_indices) {
      selected_viewpoint_indices_itr.push_back(ind);
    }
    SelectViewPointFromFrontierQueue(std::move(frontier_queue),
                                     std::move(frontier_covered),
                                     selected_viewpoint_indices_itr, 0);

    if (selected_viewpoint_indices_itr.empty()) {
      local_coverage_complete_ = true;
    }

    // Add viewpoints for navigation
    for (const auto &ind : navigation_viewpoint_indices) {
      selected_viewpoint_indices_itr.push_back(ind);
    }

    misc_utils_ns::UniquifyIntVector(selected_viewpoint_indices_itr);

    select_viewpoint_timer.Stop(false, kRuntimeUnit);
    viewpoint_sampling_runtime_ +=
        select_viewpoint_timer.GetDuration(kRuntimeUnit);

    local_path =
        SolveTSP(selected_viewpoint_indices_itr, ordered_viewpoint_indices);

    best_itr_ = 0;
    last_selected_viewpoint_indices_ = ordered_viewpoint_indices;
  }

  last_selected_viewpoint_array_indices_.clear();
  for (const auto &ind : last_selected_viewpoint_indices_) {
    int array_ind = viewpoint_manager_->GetViewPointArrayInd(ind);
    last_selected_viewpoint_array_indices_.push_back(array_ind);
  }

  int viewpoint_num = viewpoint_manager_->GetViewPointNum();
  for (int i = 0; i < viewpoint_num; i++) {
    viewpoint_manager_->SetViewPointSelected(i, false, true);
  }
  for (const auto &viewpoint_index : last_selected_viewpoint_indices_) {
    if (viewpoint_index != robot_viewpoint_ind_ &&
        viewpoint_index != start_viewpoint_ind_ &&
        viewpoint_index != end_viewpoint_ind_ &&
        viewpoint_index != lookahead_viewpoint_ind_) {
      viewpoint_manager_->SetViewPointSelected(viewpoint_index, true);
    }
  }

  if (!defer_selection_log) {
    FlushViewPointSelectionLog();
  }
  return local_path;
}

void LocalCoveragePlanner::GetSelectedViewPointVisCloud(
    pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud) {
  cloud->clear();
  for (const auto &viewpoint_index : last_selected_viewpoint_indices_) {
    geometry_msgs::msg::Point position =
        viewpoint_manager_->GetViewPointPosition(viewpoint_index);
    pcl::PointXYZI point;
    point.x = position.x;
    point.y = position.y;
    point.z = position.z;
    if (viewpoint_index == robot_viewpoint_ind_) {
      point.intensity = 0.0;
    } else if (viewpoint_index == start_viewpoint_ind_) {
      point.intensity = 1.0;
    } else if (viewpoint_index == end_viewpoint_ind_) {
      point.intensity = 2.0;
    } else {
      point.intensity = 3.0;
    }
    cloud->points.push_back(point);
  }
}

} // namespace local_coverage_planner_ns
