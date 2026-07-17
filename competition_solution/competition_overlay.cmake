target_sources(${APP_TARGET} PRIVATE
  competition_solution/src/car_turn_link.c
  competition_solution/src/car_turn_protocol.c
  competition_solution/src/competition_button.c
  competition_solution/src/competition_controller.c
  competition_solution/src/competition_io.c
)

target_include_directories(${APP_TARGET} PRIVATE
  "${CMAKE_SOURCE_DIR}/competition_solution/include"
)

set_source_files_properties(
  app/app_state.c
  app/app_mission.c
  competition_solution/src/car_turn_link.c
  competition_solution/src/car_turn_protocol.c
  competition_solution/src/competition_button.c
  competition_solution/src/competition_controller.c
  competition_solution/src/competition_io.c
  PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror"
)
