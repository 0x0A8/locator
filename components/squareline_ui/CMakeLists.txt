# Wraps the SquareLine Studio export in <project>/ui as an ESP-IDF component.
#
# The export is compiled exactly as generated. Re-exporting from SquareLine
# (screens, images or fonts added or removed) needs no change here: sources are
# globbed and CMake re-globs at build time. The CMakeLists.txt that SquareLine
# writes into /ui is a plain CMake library and is not used by ESP-IDF.

set(UI_DIR "${CMAKE_CURRENT_LIST_DIR}/../../ui")

# ESP-IDF first runs every component CMakeLists.txt in CMake script mode
# (cmake -P) to collect requirements, and CONFIGURE_DEPENDS is not allowed
# there. Use it only in the real configure pass, where it makes the build
# re-glob when files are added to or removed from /ui.
if(CMAKE_SCRIPT_MODE_FILE)
    file(GLOB_RECURSE UI_SRCS "${UI_DIR}/*.c")
else()
    file(GLOB_RECURSE UI_SRCS CONFIGURE_DEPENDS "${UI_DIR}/*.c")
endif()

# "include" holds lvgl/lvgl.h, a redirect for the generated `#include "lvgl/lvgl.h"`
# (the managed LVGL component lives in managed_components/lvgl__lvgl, so that
# path would not resolve otherwise).
idf_component_register(SRCS ${UI_SRCS}
                       INCLUDE_DIRS "include" "${UI_DIR}")

# Generated code: keep harmless warnings out of the build log
target_compile_options(${COMPONENT_LIB} PRIVATE
                       -Wno-unused-variable
                       -Wno-unused-function
                       -Wno-unused-but-set-variable)
