set(python_module_name cr_reach_flow_core)
set(install_destination cr_reach_flow)
nanobind_add_module(${python_module_name} MODULE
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
        helper/world.hpp
        helper/world.cpp
)
target_link_libraries(${python_module_name} PRIVATE cr_reach_flow)

install(TARGETS ${python_module_name}
        LIBRARY DESTINATION ${install_destination}
        COMPONENT ${python_module_name}
)

add_custom_target(install-python-modules-${python_module_name}
        ${CMAKE_COMMAND}
        -DCMAKE_INSTALL_COMPONENT=${python_module_name}
        -P "${PROJECT_BINARY_DIR}/cmake_install.cmake"
        DEPENDS ${python_module_name}
)

target_precompile_headers(nanobind-static
        PUBLIC
        <nanobind/nanobind.h>
)

if (SKBUILD)
    # TODO: Add stubs for submodules
    # only add Python typing stubs if we are building with scikit-build, otherwise, Python dependencies might be missing
    nanobind_add_stub(
            ${python_module_name}_stub
            MODULE ${python_module_name}
            OUTPUT ${python_module_name}.pyi
            PYTHON_PATH $<TARGET_FILE_DIR:${python_module_name}>
            DEPENDS ${python_module_name}
            MARKER_FILE py.typed
            VERBOSE
    )

    install(FILES
            ${CMAKE_CURRENT_BINARY_DIR}/${python_module_name}.pyi
            ${CMAKE_CURRENT_BINARY_DIR}/py.typed
            DESTINATION ${install_destination}
            COMPONENT PythonModules
    )

    # Sanity check: Ensure we are building all dependencies as static libraries
    include(utils/EnsureStatic)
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
