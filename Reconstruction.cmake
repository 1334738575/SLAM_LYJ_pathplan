slam_shared_library(PATH_PLAN_LYJ PathPlanningInclude.cpp AStar/AStar.cpp base/PathPlanGrid.cpp)
set_target_properties(PATH_PLAN_LYJ PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS OFF)
slam_headers(PATH_PLAN_LYJ PathPlanningInclude.h PathPlanningDefines.h AStar base)
target_link_libraries(PATH_PLAN_LYJ PUBLIC Eigen3::Eigen)
