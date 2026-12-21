#!/bin/bash

echo "Starting with TESTS to every algorithms in differents scenarios and cases problems"

for i in {2..3..1}
do
  roslaunch siar_planner test_synthetic.launch planner_type:=rrt n_tests:=$1 problem_number:=$i map_number:=1 parameters_number:=1
  roslaunch siar_planner test_synthetic.launch planner_type:=rrtstar n_tests:=$1 problem_number:=$i map_number:=1 parameters_number:=1
  roslaunch siar_planner test_synthetic.launch planner_type:=astar_rrtstar n_tests:=$1 problem_number:=$i map_number:=1 parameters_number:=1
  roslaunch siar_planner test_synthetic.launch planner_type:=cforest n_tests:=$1 problem_number:=$i map_number:=1 parameters_number:=1
done


for i in {4..6..1}
do 
  # roslaunch siar_planner test_synthetic.launch planner_type:=rrt n_tests:=$1 problem_number:=$i map_number:=2 parameters_number:=2
  # roslaunch siar_planner test_synthetic.launch planner_type:=rrtstar n_tests:=$1 problem_number:=$i map_number:=2 parameters_number:=2
  roslaunch siar_planner test_synthetic.launch planner_type:=astar_rrtstar n_tests:=$1 problem_number:=$i map_number:=2 parameters_number:=2
  roslaunch siar_planner test_synthetic.launch planner_type:=cforest n_tests:=$1 problem_number:=$i map_number:=2 parameters_number:=2
  
done

for i in {7..9..1}
do 
  roslaunch siar_planner test_synthetic.launch planner_type:=rrt n_tests:=$1 problem_number:=$i map_number:=3 parameters_number:=2
  roslaunch siar_planner test_synthetic.launch planner_type:=rrtstar n_tests:=$1 problem_number:=$i map_number:=3 parameters_number:=2
  roslaunch siar_planner test_synthetic.launch planner_type:=astar_rrtstar n_tests:=$1 problem_number:=$i map_number:=3 parameters_number:=2
  roslaunch siar_planner test_synthetic.launch planner_type:=cforest n_tests:=$1 problem_number:=$i map_number:=3 parameters_number:=2
done


for i in {10..12..1}
do 
  roslaunch siar_planner test_synthetic.launch planner_type:=rrt n_tests:=$1 problem_number:=$i map_number:=4 parameters_number:=2
  roslaunch siar_planner test_synthetic.launch planner_type:=rrtstar n_tests:=$1 problem_number:=$i map_number:=4 parameters_number:=2
  roslaunch siar_planner test_synthetic.launch planner_type:=astar_rrtstar n_tests:=$1 problem_number:=$i map_number:=4 parameters_number:=2
  roslaunch siar_planner test_synthetic.launch planner_type:=cforest n_tests:=$1 problem_number:=$i map_number:=4 parameters_number:=2
done

echo "Finished all the TEST to every algorithms in differents scenarios and cases problems"
