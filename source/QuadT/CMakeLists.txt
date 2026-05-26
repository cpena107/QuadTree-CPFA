
###############################################
# define shared object files
###############################################

add_library(QuadT_loop_functions     SHARED      QuadT_loop_functions.h
                                                QuadT_loop_functions.cpp
                                                QuadT_qt_user_functions.h
                                                QuadT_qt_user_functions.cpp
                                                QuadTree.h
                                                QuadTree.cpp)

add_library(QuadT_controller         SHARED      QuadT_controller.h
                                                QuadT_controller.cpp
                                                QuadT_loop_functions.h
                                                QuadT_loop_functions.cpp)
###############################################
# link shared object files to dependencies
###############################################

target_link_libraries(  QuadT_controller
                        BaseController
                        Pheromone)

target_link_libraries(  QuadT_loop_functions
                        QuadT_controller
                        argos3core_simulator
                        argos3plugin_simulator_entities
                        argos3plugin_simulator_footbot
                        argos3plugin_simulator_genericrobot
                        argos3plugin_simulator_qtopengl
                        ${ARGOS_QTOPENGL_LIBRARIES})
