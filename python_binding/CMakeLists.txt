include(utils/EnsureStatic)

# Sanity check: Ensure we are building all dependencies as static libraries
if (SKBUILD)
    if (SKBUILD_SELF_CONTAINED)
        # If we are building all dependencies ourselves, then they should
        # all be static.

        ensure_all_static(cr_reach_flow)
    else ()
        # If we are partially using system libraries, then only the cr_reach_flow library
        # itself has to be static.

        ensure_static(cr_reach_flow)
    endif ()
endif ()

# add pybind module
if (SKBUILD)
    find_package(pybind11 2.7.0 QUIET)
    message(STATUS "The project is built using scikit-build")
else ()
    message(STATUS "Adding Python interface for compilation only")
endif ()

add_library(cr_reach_flow_python OBJECT
        pybind.hpp
        pybind.cpp

        pybind_collision_checker.hpp
        pybind_collision_checker.cpp

        pybind_driving_corridor.hpp
        pybind_driving_corridor.cpp

        pybind_reach_graph.hpp
        pybind_reach_graph.cpp

        pybind_regions.hpp
        pybind_regions.cpp

        pybind_executors.hpp
        pybind_executors.cpp

        pybind_initializers.hpp
        pybind_initializers.cpp

        pybind_layers.hpp
        pybind_layers.cpp

        pybind_model_checking.hpp
        pybind_model_checking.cpp

        pybind_nodes.hpp
        pybind_nodes.cpp

        pybind_post_processors.hpp
        pybind_post_processors.cpp

        pybind_sets.hpp
        pybind_sets.cpp

        helper/cc_wrappers.hpp

        helper/world.hpp
        helper/world.cpp
)
target_link_libraries(cr_reach_flow_python PRIVATE cr_reach_flow pybind11::module)
set_property(TARGET cr_reach_flow_python PROPERTY POSITION_INDEPENDENT_CODE ON)

if (SKBUILD)
    set(python_module_name cr_reach_flow_core)
    pybind11_add_module(${python_module_name} MODULE $<TARGET_OBJECTS:cr_reach_flow_python>)

    target_link_libraries(${python_module_name} PRIVATE cr_reach_flow)

    install(TARGETS ${python_module_name}
            LIBRARY DESTINATION cr_reach_flow
            COMPONENT ${python_module_name}
    )

    add_custom_target(install-python-modules-${python_module_name}
            ${CMAKE_COMMAND}
            -DCMAKE_INSTALL_COMPONENT=${python_module_name}
            -P "${PROJECT_BINARY_DIR}/cmake_install.cmake"
            DEPENDS ${python_module_name}
    )

    # include(utils/CheckRuntimeDependencies)
    # check_python_runtime_dependencies(${python_module_name})
endif (SKBUILD)
