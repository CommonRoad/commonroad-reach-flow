set(CR_REACH_FLOW_SRC_FILES
        src/hello.cpp
)

set(CR_REACH_FLOW_HDR_FILES
        include/cr_reach_flow/hello.hpp
)

add_library(cr_reach_flow ${CR_REACH_FLOW_SRC_FILES})

target_sources(cr_reach_flow PRIVATE ${CR_REACH_FLOW_HDR_FILES})

if (CMAKE_VERSION VERSION_GREATER_EQUAL 3.23.0)
    target_sources(
            cr_reach_flow
            INTERFACE
            FILE_SET cr_reach_flow_headers
            TYPE HEADERS
            BASE_DIRS include
            FILES ${CR_REACH_FLOW_HDR_FILES}
    )
endif ()

# build position independent code so that we can link this in the Python bindings (builds shared lib)
set_property(TARGET cr_reach_flow PROPERTY POSITION_INDEPENDENT_CODE ON)


target_include_directories(cr_reach_flow
        PUBLIC
        $<INSTALL_INTERFACE:include>
        $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/cpp/include>
)

target_link_libraries(cr_reach_flow
        PRIVATE
#        spdlog::spdlog
#        OpenMP::OpenMP_CXX
)

# Add spot libraries as imported targets, so that we can link against them with CMAKE_LINK_LIBRARIES_ONLY_TARGETS enabled
# TODO: Check if there is a better way to import spot in CMake projects
#add_library(spot::spot INTERFACE IMPORTED)
#set_property(TARGET spot::spot PROPERTY IMPORTED_LIBNAME "spot")
#add_library(spot::bddx INTERFACE IMPORTED)
#set_property(TARGET spot::bddx PROPERTY IMPORTED_LIBNAME "bddx")

target_link_libraries(cr_reach_flow
        PUBLIC
#        CommonRoadReach::crreach
#        Boost::headers
#        EnvironmentModel::env_model
#        yaml-cpp::yaml-cpp
#        spot::spot
#        spot::bddx
#        pybind11::embed
)

add_library(CommonRoadReachFlow::cr_reach_flow ALIAS cr_reach_flow)

foreach (target IN ITEMS cr_reach_flow)
    # this adds many warnings to the build. They usually help to find some bugs
    # TODO: Check whether each warning flag is actually supported by the compiler before adding it
    if (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang|AppleClang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wconversion
                -pedantic -Wfatal-errors -Wno-unused-parameter)
    endif ()
    if (CMAKE_CXX_COMPILER_ID MATCHES "MSVC")
        target_compile_options(${target} PRIVATE /W3)
    endif ()
endforeach ()
