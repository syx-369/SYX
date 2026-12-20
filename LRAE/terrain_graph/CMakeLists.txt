cmake_minimum_required(VERSION 3.0.2)
project(terrain_graph)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  rospy
  std_msgs
  std_srvs
  visualization_msgs
)

catkin_python_setup()
add_message_files(FILES TerrainNode.msg TerrainEdge.msg TerrainGraph.msg GreedyTarget.msg)
generate_messages(DEPENDENCIES geometry_msgs std_msgs)
catkin_package(CATKIN_DEPENDS geometry_msgs message_runtime nav_msgs rospy std_msgs std_srvs visualization_msgs)

catkin_install_python(PROGRAMS
  scripts/terrain_graph_node.py
  scripts/informative_graph_node.py
  scripts/greedy_selector_node.py
  scripts/greedy_execution_manager_node.py
  scripts/drl_policy_node.py
  scripts/ppo_policy_node.py
  scripts/ppo_policy_node_v2.py
  scripts/ppo_policy_node_v21.py
  scripts/ppo_policy_node_v22.py
  scripts/run_ppo_episode.py
  scripts/run_ppo_v2_episode.py
  scripts/run_ppo_v21_episode.py
  scripts/run_ppo_v22_episode.py
  scripts/run_ppo_v2_qualification.py
  scripts/run_ppo_matched_evaluation.py
  scripts/run_drl_episode.py
  scripts/full_exploration_monitor_node.py
  scripts/known_goal_policy_node.py
  scripts/known_goal_ppo_policy_node.py
  scripts/known_goal_ppo_v3_policy_node.py
  scripts/known_goal_ppo_v3_path_guard_node.py
  scripts/known_goal_ppo_v3_terminal_guard_node.py
  scripts/known_goal_monitor_node.py
  scripts/run_known_goal_episode.py
  scripts/train_known_goal_ppo.py
  scripts/train_known_goal_ppo_v3.py
  scripts/pretrain_goal_map_v3.py
  scripts/initialize_goal_ppo_v3.py
  scripts/run_drl_overfit.py
  scripts/analyze_greedy_run.py
  scripts/analyze_closed_loop_run.py
  scripts/capture_closed_loop_rviz.py
  scripts/capture_informative_state.py
  scripts/capture_informative_rviz.py
  scripts/analyze_informative_transition.py
  scripts/terrain_query_test.py
  scripts/validate_live_graph.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_terrain_graph_core.py)
  catkin_add_nosetests(test/test_frontier.py)
  catkin_add_nosetests(test/test_greedy_selector.py)
  catkin_add_nosetests(test/test_execution_manager.py)
  catkin_add_nosetests(test/test_drl_environment.py)
  catkin_add_nosetests(test/test_drl_model.py)
  catkin_add_nosetests(test/test_ppo_training.py)
  catkin_add_nosetests(test/test_ppo_v2.py)
  catkin_add_nosetests(test/test_ppo_v21.py)
  catkin_add_nosetests(test/test_ppo_v22.py)
  catkin_add_nosetests(test/test_ppo_matched_evaluation.py)
  catkin_add_nosetests(test/test_full_exploration.py)
  catkin_add_nosetests(test/test_full_exploration_monitor.py)
  catkin_add_nosetests(test/test_goal_navigation.py)
  catkin_add_nosetests(test/test_known_goal_core.py)
  catkin_add_nosetests(test/test_goal_ppo.py)
endif()
