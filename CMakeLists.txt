cmake_minimum_required(VERSION 3.14)
project(CarSpek VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

# Çekirdek ADAS Karar ve Kontrol Kütüphanesi (Donanım / Simülatör Bağımsız)
add_library(carspek_core STATIC
    src/AdasController.cpp
    src/Logger.cpp
)
target_include_directories(carspek_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(carspek_core PUBLIC Threads::Threads)
if(MSVC)
    set_target_properties(carspek_core PROPERTIES VS_GLOBAL_TrackFileAccess "false")
endif()

# Otomatik Birim Testleri (CTest)
enable_testing()
add_executable(CarSpekUnitTests
    tests/test_adas_controller.cpp
)
target_link_libraries(CarSpekUnitTests PRIVATE carspek_core)
if(MSVC)
    set_target_properties(CarSpekUnitTests PROPERTIES VS_GLOBAL_TrackFileAccess "false")
endif()
add_test(NAME CarSpekControllerUnitTests COMMAND CarSpekUnitTests)