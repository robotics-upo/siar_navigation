#ifndef SIAR_PLANNER_CFOREST_HPP_
#define SIAR_PLANNER_CFOREST_HPP_

#include "siar_planner/astar_guided_rrt_star.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

class CForest : public Planner
{
public:
  CForest(ros::NodeHandle &nh, ros::NodeHandle &pnh);

  double resolve(NodeState start, NodeState goal, std::list<RRTNode>& path) override;
  visualization_msgs::Marker getGraphMarker() override;
  int getGraphSize() override;

protected:
  void clear() override;
  std::list<RRTNode> getPath() override;

private:
  AStar reference_a_star_;
  int thread_count_;
  std::vector<std::unique_ptr<AStarGuidedRRTStar> > planners_;
  std::size_t best_planner_index_;
  std::list<RRTNode> best_path_;
};

CForest::CForest(ros::NodeHandle &nh, ros::NodeHandle &pnh)
  : Planner(nh, pnh), reference_a_star_(nh, pnh),
    thread_count_(4), best_planner_index_(0)
{
  pnh.param("cforest_threads", thread_count_, thread_count_);
  if (thread_count_ < 1) {
    ROS_WARN("cforest_threads must be positive; using 1");
    thread_count_ = 1;
  }

  planners_.reserve(static_cast<std::size_t>(thread_count_));
  for (int i = 0; i < thread_count_; ++i) {
    planners_.push_back(
      std::unique_ptr<AStarGuidedRRTStar>(
        new AStarGuidedRRTStar(nh, pnh, false)));
  }
}

double CForest::resolve(
  NodeState start, NodeState goal, std::list<RRTNode>& path)
{
  clear();
  path.clear();

  std::vector<double> results(planners_.size(), -1.0);
  std::vector<std::list<RRTNode> > paths(planners_.size());
  std::atomic<bool> stop_requested(false);
  std::size_t first_solution_index = planners_.size();
  if (!reference_a_star_.isInit()) {
    if (m.isInit()) {
      reference_a_star_.setMap(m.getMap()); 
    } else {
      ROS_ERROR("CForest::resolve: map model is not initialized");
      return -2.0;
    }
  }

  std::list<AStarNode> astar_path;
  if (reference_a_star_.getPath(start, goal, astar_path) < 0.0 ||
      astar_path.empty()) {
    ROS_WARN("CForest::resolve: A* could not find a reference route");
    return -4.0;
  }
  std::vector<NodeState> reference_path;
  reference_path.reserve(astar_path.size());
  for (const AStarNode& node : astar_path) {
    reference_path.push_back(node.st);
  }

  #pragma omp parallel for num_threads(thread_count_) schedule(dynamic)
  for (int i = 0; i < thread_count_; ++i) {
    results[static_cast<std::size_t>(i)] =
      planners_[static_cast<std::size_t>(i)]->resolveWithGuide(
        start, goal, paths[static_cast<std::size_t>(i)], reference_path,
        &stop_requested);
    if (results[static_cast<std::size_t>(i)] > 0.0 &&
        !paths[static_cast<std::size_t>(i)].empty()) {
      #pragma omp critical(cforest_first_solution)
      {
        if (first_solution_index == planners_.size()) {
          first_solution_index = static_cast<std::size_t>(i);
          stop_requested.store(true, std::memory_order_release);
        }
      }
    }
  }

  if (first_solution_index == planners_.size()) {
    return -1.0;
  }

  best_planner_index_ = first_solution_index;
  best_path_ = paths[best_planner_index_];
  path = best_path_;
  return results[best_planner_index_];
}

visualization_msgs::Marker CForest::getGraphMarker()
{
  return planners_[best_planner_index_]->getGraphMarker();
}

int CForest::getGraphSize()
{
  int size = 0;
  for (const auto& planner : planners_) {
    const int planner_size = planner->getGraphSize();
    if (planner_size > std::numeric_limits<int>::max() - size) {
      return std::numeric_limits<int>::max();
    }
    size += planner_size;
  }
  return size;
}

void CForest::clear()
{
  got_to_goal = false;
  best_path_.clear();
  best_planner_index_ = 0;
  for (const auto& planner : planners_) {
    planner->reset();
  }
}

std::list<RRTNode> CForest::getPath()
{
  return best_path_;
}

#endif
