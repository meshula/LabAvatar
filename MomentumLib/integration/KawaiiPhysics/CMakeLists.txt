add_library(MomentumKawaiiBridge STATIC KawaiiBridge.cpp)
add_library(MomentumLib::KawaiiBridge ALIAS MomentumKawaiiBridge)

target_include_directories(MomentumKawaiiBridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
target_compile_features(MomentumKawaiiBridge PUBLIC cxx_std_20)
target_link_libraries(MomentumKawaiiBridge PUBLIC
  MomentumLib::MomentumLib
  KawaiiPhysics::KawaiiPhysics
)

if(MSVC)
  target_compile_options(MomentumKawaiiBridge PRIVATE /W4)
else()
  target_compile_options(MomentumKawaiiBridge PRIVATE -Wall -Wextra -Wpedantic)
endif()
