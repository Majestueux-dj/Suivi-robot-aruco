cmake_minimum_required(VERSION 3.16)
project(suivi_aruco LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# compile_commands.json pour clang-tidy
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d objdetect)

# coeur : vision + commande, sans ROS (teste avec GoogleTest)
add_library(suivi_aruco_coeur STATIC
  src/detecteur_aruco.cpp
  src/suiveur.cpp
)
target_include_directories(suivi_aruco_coeur PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(suivi_aruco_coeur PUBLIC ${OpenCV_LIBS})

# noeuds ROS 2
add_library(suivi_aruco_noeuds STATIC
  src/noeud_detection.cpp
  src/noeud_suivi.cpp
  src/noeud_cible.cpp
)
target_link_libraries(suivi_aruco_noeuds PUBLIC
  suivi_aruco_coeur
  rclcpp::rclcpp
  cv_bridge::cv_bridge
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# un seul programme qui lance les trois noeuds
add_executable(suivi_aruco src/main.cpp)
target_link_libraries(suivi_aruco suivi_aruco_noeuds)

# outil pour regenerer la texture du marqueur
add_executable(generer_marqueur src/outils/generer_marqueur.cpp)
target_link_libraries(generer_marqueur ${OpenCV_LIBS})

install(TARGETS suivi_aruco generer_marqueur DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config worlds models DESTINATION share/${PROJECT_NAME})

# tests
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_detecteur_aruco test/test_detecteur_aruco.cpp)
  target_link_libraries(test_detecteur_aruco suivi_aruco_coeur)
  ament_add_gtest(test_suiveur test/test_suiveur.cpp)
  target_link_libraries(test_suiveur suivi_aruco_coeur)
endif()

ament_package()
