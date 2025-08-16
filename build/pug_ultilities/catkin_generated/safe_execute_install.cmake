execute_process(COMMAND "/home/marslab/pegasus_ws/build/pug_ultilities/catkin_generated/python_distutils_install.sh" RESULT_VARIABLE res)

if(NOT res EQUAL 0)
  message(FATAL_ERROR "execute_process(/home/marslab/pegasus_ws/build/pug_ultilities/catkin_generated/python_distutils_install.sh) returned error code ")
endif()
