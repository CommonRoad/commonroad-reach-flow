include(FetchContent)

# we explicitly set build s11n to ON since it is deactivated by default in the CMake file of the drivability checker
# if it is not top level
set(CR_DC_BUILD_S11N ON)

FetchContent_Declare(
        CommonRoadDC
        SYSTEM
        # Release tag v2025.3.0
        GIT_REPOSITORY https://github.com/CommonRoad/commonroad-drivability-checker.git
        GIT_TAG 54e33feac3b5c377dd7d5192901530ea88848fbc
)

FetchContent_MakeAvailable(CommonRoadDC)

set_property(DIRECTORY ${CommonRoadDC_SOURCE_DIR} PROPERTY EXCLUDE_FROM_ALL ON)

mark_as_advanced(
        CR_DC_BUILD_S11N
)
