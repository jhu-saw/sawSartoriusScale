# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2009-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawSartoriusScaleExamples VERSION 1.2.0)

# create a list of required cisst libraries
set (REQUIRED_CISST_LIBRARIES
  cisstCommon
  cisstCommonQt
  cisstVector
  cisstNumerical
  cisstOSAbstraction
  cisstMultiTask
  cisstMultiTaskQt
  cisstParameterTypes
  cisstParameterTypesQt)

# find cisst and make sure the required libraries have been compiled
find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

if (cisst_FOUND)

  # catkin/ROS paths
  cisst_set_output_path ()

  # sawSartoriusScale has been compiled within cisst, we should find it automatically
  find_package (sawSartoriusScale REQUIRED)

  if (sawSartoriusScale_FOUND)

    # sawSartoriusScale configuration
    include_directories (${sawSartoriusScale_INCLUDE_DIR})
    link_directories (${sawSartoriusScale_LIBRARY_DIR})

    add_executable (sawSartoriusScaleQtExample mainQt.cpp)
    set_target_properties (sawSartoriusScaleQtExample PROPERTIES
                           COMPONENT sawSartoriusScale-Examples
                           FOLDER "sawSartoriusScale")

    # link against non cisst libraries and saw components
    target_link_libraries (sawSartoriusScaleQtExample
                           ${sawSartoriusScale_LIBRARIES}
                           ${cisst_LIBRARIES})

    install (TARGETS sawSartoriusScaleQtExample
             COMPONENT sawSartoriusScale-Examples
             RUNTIME DESTINATION bin
             LIBRARY DESTINATION lib
             ARCHIVE DESTINATION lib)

  endif (sawSartoriusScale_FOUND)

endif (cisst_FOUND)
