#ifndef ASTAR_GUIDED_RRT_STAR_HPP_
#define ASTAR_GUIDED_RRT_STAR_HPP_

#include "siar_planner/Astar.hpp"
#include "siar_planner/rrt_star.hpp"

#include <algorithm>
#include <atomic>
#include <memory>
#include <vector>

class AStarGuidedRRTStar : public RRTStar
{
public:
  AStarGuidedRRTStar(ros::NodeHandle &nh, ros::NodeHandle &pnh);
  AStarGuidedRRTStar(ros::NodeHandle &nh, ros::NodeHandle &pnh, bool create_astar);

  double resolve(NodeState start, NodeState goal, std::list<RRTNode>& path) override;
  double resolveWithGuide(
    NodeState start, NodeState goal, std::list<RRTNode>& path,
    const std::vector<NodeState>& reference_path,
    std::atomic<bool>* stop_requested);
  void reset();

  virtual void expandNode(const NodeState &q_rand, RRTNode *q_near, int relaxation_mode) override;

protected:
  NodeState getSampleState(int iteration) override;

private:
  std::unique_ptr<AStar> a_star_;
  std::vector<NodeState> guided_states_;
  int guide_size;
  double waypoint_bias_;
  double waypoint_tolerance_;
  double curr_x_, curr_y_;
  int waypoint_count_;
  int point_index_;
  double dev = 1.0;
  double half_dev = dev * 0.5;
};

AStarGuidedRRTStar::AStarGuidedRRTStar(ros::NodeHandle &nh, ros::NodeHandle &pnh)
  : AStarGuidedRRTStar(nh, pnh, true)
{
}

AStarGuidedRRTStar::AStarGuidedRRTStar(
  ros::NodeHandle &nh, ros::NodeHandle &pnh, bool create_astar)
  : RRTStar(nh, pnh),
    a_star_(create_astar ? new AStar(nh, pnh) : NULL),
    waypoint_bias_(0.2), waypoint_count_(10)
{
  pnh.param("astar_waypoint_bias", waypoint_bias_, waypoint_bias_);
  pnh.param("astar_waypoint_count", waypoint_count_, waypoint_count_);
  pnh.param("astar_waypoint_tolerance", waypoint_tolerance_, 1.0);
  pnh.param("astar_waypoint_dev", dev, dev);
  half_dev = dev * 0.5;
  waypoint_tolerance_ *= waypoint_tolerance_;  // square it for distance comparisons

  if (waypoint_bias_ < 0.0 || waypoint_bias_ > 1.0) {
    ROS_WARN("astar_waypoint_bias must be in [0, 1]; clamping its value");
    waypoint_bias_ = std::max(0.0, std::min(1.0, waypoint_bias_));
  }
  if (waypoint_count_ < 1) {
    ROS_WARN("astar_waypoint_count must be positive; using 1");
    waypoint_count_ = 1;
  }

  point_index_ = 0;
}

void AStarGuidedRRTStar::expandNode(const NodeState &q_rand, RRTNode *q_near, int relaxation_mode)
{
  const std::size_t node_count = nodes.size();
  RRTStar::expandNode(q_rand, q_near, relaxation_mode);
  if (!guided_states_.empty() &&
      (nodes.size() > node_count || got_to_goal)) {
    if (point_index_ < 0 ||
        static_cast<std::size_t>(point_index_) >= guided_states_.size()) {
      return;
    }

    const NodeState& last_guided_state = guided_states_[point_index_];
    auto &s1 = q_new.st;
    auto &s2 = last_guided_state;
    auto d = pow(s1.state[0] - s2.state[0],2) + pow(s1.state[1] - s2.state[1],2);
    if (d < waypoint_tolerance_ &&
        static_cast<std::size_t>(point_index_) + 2 < guided_states_.size()) {
      ++point_index_;
      ROS_INFO("AStarGuidedRRTStar: Reached guided waypoint %d/%d", point_index_, (int)guided_states_.size());
    }
  }
}

double AStarGuidedRRTStar::resolve(
  NodeState start, NodeState goal, std::list<RRTNode>& path)
{
  path.clear();
  reset();
  if (!a_star_) {
    ROS_ERROR("AStarGuidedRRTStar::resolve: this instance has no A* planner");
    return -2.0;
  }

  if (!a_star_->isInit()) {
    if (m.isInit()) {
      a_star_->setMap(m.getMap());
    } else {
      ROS_ERROR("AStarGuidedRRTStar::resolve: both A* and RRTStar map models are not initialized");
      ROS_ERROR("AStarGuidedRRTStar::resolve: A* map model is not initialized");
    
      return -2.0;
    }
  }

  std::list<AStarNode> astar_path;
  const double astar_cost = a_star_->getPath(start, goal, astar_path);
  if (astar_cost < 0.0 || astar_path.empty()) {
    ROS_WARN("AStarGuidedRRTStar::resolve: A* could not find a route");
    return -4.0;
  }

  std::vector<NodeState> states;
  states.reserve(astar_path.size());
  for (const AStarNode& node : astar_path) {
    states.push_back(node.st);
  }

  return resolveWithGuide(start, goal, path, states, NULL);
}

double AStarGuidedRRTStar::resolveWithGuide(
  NodeState start, NodeState goal, std::list<RRTNode>& path,
  const std::vector<NodeState>& reference_path,
  std::atomic<bool>* stop_requested)
{
  path.clear();
  reset();
  if (reference_path.empty()) {
    ROS_WARN("AStarGuidedRRTStar::resolveWithGuide: reference path is empty");
    return -4.0;
  }

  point_index_ = 0;
  const std::vector<NodeState>& states = reference_path;
  guide_size = states.size();

  const std::size_t sample_count = std::min(
    states.size(), static_cast<std::size_t>(waypoint_count_));
  guided_states_.reserve(sample_count);
  if (sample_count == 1) {
    guided_states_.push_back(states.back());
  } else {
    for (std::size_t i = 0; i < sample_count; ++i) {
      const std::size_t index = i * (states.size() - 1) / (sample_count - 1);
      guided_states_.push_back(states[index]);
    }
  }

  ROS_INFO(
    "AStarGuidedRRTStar: A* route has %u states; using %u guide samples",
    static_cast<unsigned int>(states.size()),
    static_cast<unsigned int>(guided_states_.size()));

  const double result = RRTStar::resolve(start, goal, path, stop_requested);
  guided_states_.clear();
  return result;
}

void AStarGuidedRRTStar::reset()
{
  guided_states_.clear();
  clear();
}

NodeState AStarGuidedRRTStar::getSampleState(int iteration)
{

  

  if (samp_goal_rate > 0 && iteration % samp_goal_rate == 0) {
    marker_color = 1; // Goal sample
    return RRTStar::getSampleState(iteration);
  }

  if (!guided_states_.empty() && dis(gen) < waypoint_bias_) {
    NodeState randomState;
    randomState.state.resize(3);
    int index = point_index_;
    marker_color = 2; // Waypoint sample
    randomState.state[0] = guided_states_[std::min(index, guide_size - 1)].state[0];
    randomState.state[1] = guided_states_[std::min(index, guide_size - 1)].state[1];
    randomState.state[0] += dis(gen)*dev - half_dev;  //set random value for each state variable
    randomState.state[1] += dis(gen)*dev - half_dev;  //set random value for each state variable
    randomState.state[2] = (dis(gen) * (max_yaw-min_yaw)) + min_yaw;

      // if (!m.isCollision(randomState)) {
    return randomState;
      // }
  }
  marker_color = 0; // Random sample
  return RRTStar::getSampleState(iteration);
}

#endif
