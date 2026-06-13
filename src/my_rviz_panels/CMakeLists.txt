cmake_minimum_required(VERSION 3.8)
project(my_rviz_panels)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(rviz_common REQUIRED)
find_package(platoon_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 COMPONENTS Core Widgets REQUIRED)  # Ensure Qt5 is included

# Enable MOC for Qt
set(CMAKE_AUTOMOC ON)

# ament_target_dependencies(my_rviz_panels rclcpp std_msgs)
# Ensure Qt wraps header files (MOC)
qt5_wrap_cpp(MOC_FILES_HV
  include/my_rviz_panels/hv_panel.hpp
)

qt5_wrap_cpp(MOC_FILES_LV
  include/my_rviz_panels/lv_panel.hpp
)

### **Build HV Panel**
add_library(hv_panel src/hv_panel.cpp ${MOC_FILES_HV})
target_include_directories(hv_panel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(hv_panel
  pluginlib
  rviz_common
  Qt5
  platoon_msgs
)
install(TARGETS hv_panel
        EXPORT export_my_rviz_panels
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

### **Build LV Panel**
add_library(lv_panel src/lv_panel.cpp ${MOC_FILES_LV})
target_include_directories(lv_panel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(lv_panel
  pluginlib
  rviz_common
  Qt5
  platoon_msgs
)
install(TARGETS lv_panel
        EXPORT export_my_rviz_panels
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

# Install the plugin XML
install(FILES plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  
  # Add Google Test for HV Panel
  ament_add_gtest(test_hv_panel test/test_hv_panel.cpp)

  # Link dependencies correctly
  ament_target_dependencies(test_hv_panel
    platoon_msgs
    rviz_common
    pluginlib
    Qt5
  )

  # Ensure test executable links to the HV Panel library
  target_link_libraries(test_hv_panel hv_panel)
endif()


if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(--coverage -fprofile-arcs -ftest-coverage)
  add_link_options(--coverage)
endif()

SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fprofile-arcs -ftest-coverage --coverage")
SET(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --coverage")

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fprofile-arcs -ftest-coverage --coverage")
endif()
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fprofile-arcs -ftest-coverage --coverage")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --coverage")


# Export plugin description file
pluginlib_export_plugin_description_file(rviz_common plugins.xml)

# Export package
ament_package()