cmake_minimum_required(VERSION 3.10)
project(GPSMappingSystem)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Gerekli paketleri bul
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
pkg_check_modules(SQLITE3 REQUIRED sqlite3)

# SQLite3 kütüphanesini manuel olarak kontrol et
if (NOT SQLITE3_FOUND)
    message(FATAL_ERROR "SQLite3 kütüphanesi bulunamadı. Lütfen 'libsqlite3-dev' paketini yükleyin.")
endif()
message(STATUS "SQLite3 Libraries: ${SQLITE3_LIBRARIES}")
message(STATUS "SQLite3 Include Dirs: ${SQLITE3_INCLUDE_DIRS}")

# MAVLink headers
set(MAVLINK_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/mavlink")

# Include dizinleri
include_directories(
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${SQLITE3_INCLUDE_DIRS}
    ${MAVLINK_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include   
)

# Executable'lar
add_executable(deneme deneme.cpp)
add_executable(mapping_system mapping_system.cpp)
add_executable(arac arac.cpp)
add_executable(bsur bsur.cpp)



# Kütüphaneleri bağla
target_link_libraries(bsur
    ${OpenCV_LIBS}
    ${SQLITE3_LIBRARIES}  # SQLite3 kütüphanesi
    Threads::Threads
    stdc++fs
)

target_link_libraries(deneme
    ${OpenCV_LIBS}
    ${SQLITE3_LIBRARIES}  # SQLite3 kütüphanesi
    Threads::Threads
    stdc++fs
)
target_link_libraries(mapping_system
    ${OpenCV_LIBS}
    ${SQLITE3_LIBRARIES}
    Threads::Threads
)
target_link_libraries(arac
    ${OpenCV_LIBS}
    Eigen3::Eigen
    Threads::Threads
)

# Derleyici bayrakları
target_compile_options(deneme PRIVATE
    -Wall -Wextra -O3
    -Wno-address-of-packed-member
    ${SQLITE3_CFLAGS_OTHER}
)
target_compile_options(mapping_system PRIVATE
    ${SQLITE3_CFLAGS_OTHER}
    -Wall -Wextra -O3
    -Wno-address-of-packed-member
)
target_compile_options(arac PRIVATE
    -Wall -Wextra -O3
    -Wno-address-of-packed-member
)

# Debug build için ek bayraklar
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(deneme PRIVATE -g -DDEBUG)
    target_compile_options(mapping_system PRIVATE -g -DDEBUG)
    target_compile_options(arac PRIVATE -g -DDEBUG)
endif()

# Install kuralı
install(TARGETS deneme mapping_system arac
    RUNTIME DESTINATION bin
)
