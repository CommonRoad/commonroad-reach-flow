# Find spot, a platform for LTL and ω-automata manipulation
# See https://spot.lrde.epita.fr

# Adapted from https://github.com/ompl/ompl/blob/main/CMakeModules/Findspot.cmake

include(FindPackageHandleStandardArgs)

find_package(PkgConfig)
if (PKGCONFIG_FOUND)
    pkg_check_modules(SPOT libspot
            IMPORTED_TARGET)
    if (SPOT_LIBRARIES AND NOT SPOT_INCLUDE_DIRS)
        set(SPOT_INCLUDE_DIRS "/usr/include")
    endif ()
    if (NOT SPOT_LIBRARIES OR NOT SPOT_INCLUDE_DIRS)
        set(SPOT_INCLUDE_DIRS "/u/halle/sav/libspot/include")
        set(SPOT_LIBRARIES "spot;bddx")
    endif ()
endif ()
find_package_handle_standard_args(Spot DEFAULT_MSG SPOT_LIBRARIES SPOT_INCLUDE_DIRS)

if (Spot_FOUND AND NOT TARGET Spot::Spot)
    if (TARGET PkgConfig::SPOT)
        set_target_properties(PkgConfig::SPOT PROPERTIES
                IMPORTED_LOCATION "${SPOT_LIBRARIES}"
                INTERFACE_INCLUDE_DIRECTORIES "${SPOT_INCLUDE_DIRS}"
        )
        add_library(Spot::Spot ALIAS PkgConfig::SPOT)
    else ()
        add_library(spot::spot INTERFACE IMPORTED)
        set_property(TARGET spot::spot PROPERTY IMPORTED_LIBNAME "spot")
        add_library(spot::bddx INTERFACE IMPORTED)
        set_property(TARGET spot::bddx PROPERTY IMPORTED_LIBNAME "bddx")
        add_library(Spot::Spot ALIAS spot::spot)
    endif ()
endif ()
