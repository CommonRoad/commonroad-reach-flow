if (TARGET Spot::Spot)
    return()
endif ()

find_package(Spot)

if (NOT Spot_FOUND)
    message(STATUS "Spot not found, building from source...")

    include(ProcessorCount)
    ProcessorCount(N)
    math(EXPR N "${N} - 2") # leave two cores free
    if (N GREATER 20)
        set(N 20) # limit to 20 cores
    endif()
    if(N LESS_EQUAL 0)
        set(MAKE_JOBS "")
    else()
        set(MAKE_JOBS "-j${N}")
    endif()

    include(ExternalProject)
    cmake_policy(PUSH)
    # Use old timestamp policy for URL downloads
    # otherwise, Spot tries to recreate its generated files for which we do not have the tools installed
    if (POLICY CMP0135)
        cmake_policy(SET CMP0135 OLD)
    endif ()
    ExternalProject_Add(
            Spot
            URL "https://www.lre.epita.fr/dload/spot/spot-2.14.1.tar.gz"
            # Enabled C++20 to circumvent errors with newer C++ compilers.
            # Errors are already fixed on upstream in https://gitlab.lrde.epita.fr/spot/spot/-/commit/c8d4b9a0e1e90f75fd10d4e7476f57dbd6dceb1c since spot 2.13.1.
            CONFIGURE_COMMAND <SOURCE_DIR>/configure --disable-shared --with-pic --disable-python --prefix <INSTALL_DIR> --enable-c++20
            BUILD_COMMAND make ${MAKE_JOBS}
            INSTALL_COMMAND make ${MAKE_JOBS} install
            BUILD_IN_SOURCE TRUE
            BUILD_JOB_SERVER_AWARE TRUE
            INSTALL_BYPRODUCTS <INSTALL_DIR>/lib/libspot.a <INSTALL_DIR>/lib/libbddx.a
            USES_TERMINAL_CONFIGURE TRUE
            USES_TERMINAL_BUILD TRUE
            USES_TERMINAL_INSTALL TRUE
    )
    cmake_policy(POP)

    ExternalProject_Get_Property(Spot INSTALL_DIR)
    add_library(spot INTERFACE)
    foreach (spot_library libspot libbddx)
        add_library(Spot::${spot_library} STATIC IMPORTED)
        set_target_properties(Spot::${spot_library} PROPERTIES
                IMPORTED_LOCATION "${INSTALL_DIR}/lib/${spot_library}.a"
                INTERFACE_INCLUDE_DIRECTORIES "${INSTALL_DIR}/include"
        )
        add_dependencies(Spot::${spot_library} Spot)
        target_link_libraries(spot INTERFACE Spot::${spot_library})
    endforeach ()
    add_library(Spot::Spot ALIAS spot)
endif ()
