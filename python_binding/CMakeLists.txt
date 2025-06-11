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

        collision_checker/pybind_collision_checker.hpp
        collision_checker/pybind_collision_checker.cpp

        driving_corridor/pybind_driving_corridor.hpp
        driving_corridor/pybind_driving_corridor.cpp

        graphs/pybind_graphs.hpp
        graphs/pybind_graphs.cpp

        regions/pybind_regions.hpp
        regions/pybind_regions.cpp

        executors/pybind_executors.hpp
        executors/pybind_executors.cpp
        executors/pybind_frontiers.hpp
        executors/pybind_frontiers.cpp

        initializers/pybind_initializers.hpp
        initializers/pybind_initializers.cpp

        layers/pybind_layers.hpp
        layers/pybind_layers.cpp

        model_checking/pybind_model_checking.hpp
        model_checking/pybind_model_checking.cpp

        nodes/pybind_nodes.hpp
        nodes/pybind_nodes.cpp

        post_processors/pybind_post_processors.hpp
        post_processors/pybind_post_processors.cpp

        sets/pybind_sets.hpp
        sets/pybind_sets.cpp

        helper/automaton_states.hpp
        helper/automaton_states.cpp
        helper/py_connected_component_cost.hpp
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
