execute_process(COMMAND "/home/unitree/Unitree_G1_Navigation/G1Nav2D/build/move_base_flex/mbf_abstract_nav/catkin_generated/python_distutils_install.sh" RESULT_VARIABLE res)

if(NOT res EQUAL 0)
  message(FATAL_ERROR "execute_process(/home/unitree/Unitree_G1_Navigation/G1Nav2D/build/move_base_flex/mbf_abstract_nav/catkin_generated/python_distutils_install.sh) returned error code ")
endif()
