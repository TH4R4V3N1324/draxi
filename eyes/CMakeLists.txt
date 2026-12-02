# Draxi's eyes: presets, animator and ring renderer. No MuJoCo, no heap: the same code draws the
# eyes in the sim and on the eye boards.
add_library(draxi_eyes STATIC src/eyes.cpp)
add_library(draxi::eyes ALIAS draxi_eyes)
target_include_directories(draxi_eyes PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(draxi_eyes PUBLIC draxi::shared)  # eye_command.hpp
target_compile_features(draxi_eyes PUBLIC cxx_std_17)

if(MSVC)
  target_compile_options(draxi_eyes PRIVATE /W4)
else()
  target_compile_options(draxi_eyes PRIVATE -Wall -Wextra -Wpedantic -Wdouble-promotion)
endif()
