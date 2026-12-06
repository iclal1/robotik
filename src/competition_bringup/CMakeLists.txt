cmake_minimum_required(VERSION 3.8)
project(competition_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/cmd_vel_guard.py scripts/odometry_corrector.py scripts/fortress_server.py scripts/joint_state_rate_limiter.py scripts/exploration_diagnostics.py scripts/save_mapping_session.py scripts/cube_detector.py scripts/cube_tracking_diagnostics.py scripts/autonomous_exploration.py scripts/nav2_safety_supervisor.py scripts/save_autonomous_map.py scripts/initialize_amcl_pose.py scripts/cube_pusher.py scripts/cube_pusher_proven_optimized.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/exploration_core.py scripts/cube_geometry.py scripts/cube_vision.py scripts/cube_visualization.py scripts/autonomous_core.py scripts/motion_safety.py scripts/cube_tracks.py scripts/push_routes.py scripts/contact_control.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/cube_pusher_competition_final.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/cube_pusher_competition_final_v2.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/cube_pusher_competition_final_v3.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/cube_pusher_competition_final_v4.py
  scripts/cube_pusher_competition_final_v5.py
  scripts/cube_pusher_competition_final_v6.py
  scripts/cube_pusher_competition_final_v7.py
  scripts/cube_detector_competition_final_v4.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()

install(PROGRAMS scripts/cube_pusher_claude_full_mission.py scripts/contact_control.py scripts/push_routes.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v8.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v9.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v10.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v11.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v12.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v13.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v14.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v15.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/cube_pusher_chatgpt_v16.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion.py scripts/iclalversion_planner.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion1.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion2.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion3.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion4.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion5.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion6.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion7.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion8.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion9.py DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/iclalversion10.py DESTINATION lib/${PROJECT_NAME})
