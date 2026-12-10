cmake_minimum_required(VERSION 3.8)
project(competition_bringup)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/autonomous_core.py
  scripts/autonomous_exploration.py
  scripts/cmd_vel_guard.py
  scripts/contact_control.py
  scripts/cube_detector.py
  scripts/cube_detector_competition_final_v4.py
  scripts/cube_geometry.py
  scripts/kup_itici_t10_kose_ilk_temas.py
  scripts/kup_itici_t11_baslangica_donmeden.py
  scripts/kup_itici_t12_kose_pay_esigi.py
  scripts/kup_itici_t13_olculen_kupe_devam.py
  scripts/kup_itici_t14_arkadan_yaklasma.py
  scripts/kup_itici_t15_arka_poz_iyilestirme.py
  scripts/kup_itici_t16_surekli_itme.py
  scripts/kup_itici_t08_kose_yerlesme.py
  scripts/kup_itici_t09_yarim_itmeye_devam.py
  scripts/kup_itici_t03_temel_gorev.py
  scripts/kup_itici_t04_rgb_dogrulama.py
  scripts/kup_itici_t05_yesil_genis_donus.py
  scripts/kup_itici_t06_yesil_hizalama.py
  scripts/cube_tracking_diagnostics.py
  scripts/cube_tracks.py
  scripts/cube_vision.py
  scripts/cube_visualization.py
  scripts/exploration_core.py
  scripts/exploration_diagnostics.py
  scripts/fortress_server.py
  scripts/gorev_s00_geri_once_kurtarma.py
  scripts/gorev_s01_kose_olcumu.py
  scripts/gorev_s02_esnek_hizalama.py
  scripts/gorev_s03_hizli_yuklu_itme.py
  scripts/gorev_s04_hizli_nav2.py
  scripts/gorev_planlayici.py
  scripts/initialize_amcl_pose.py
  scripts/joint_state_rate_limiter.py
  scripts/motion_safety.py
  scripts/nav2_safety_supervisor.py
  scripts/odometry_corrector.py
  scripts/push_routes.py
  scripts/save_autonomous_map.py
  scripts/save_mapping_session.py
  scripts/gorev_s06_kose_yeniden_deneme.py
  scripts/gorev_s07_teslim_edilen_kup_filtresi.py
  scripts/gorev_s11_ilerlemesiz_itme.py
  scripts/gorev_s12_kose_gozlemden_tekrar.py
  scripts/gorev_s13_mavi_son_parca.py
  scripts/gorev_s14_bekleme_sayaci.py
  scripts/gorev_s15_mavi_pay_esigi.py
  scripts/gorev_s16_mavi_rota_bolme.py
  scripts/gorev_s17_teslim.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
