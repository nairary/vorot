cmake_minimum_required(VERSION 3.20)
project(VorotWifiTests LANGUAGES CXX)

find_package(Threads REQUIRED)
find_path(FFTW3_INCLUDE_DIR fftw3.h REQUIRED)
find_library(FFTW3F_LIBRARY NAMES fftw3f libfftw3f-3 libfftw3f.so.3 REQUIRED)
set(SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/../Source")

add_library(wifi_receiver STATIC
    "${SOURCE}/HTSIGDecoder.cpp"
    "${SOURCE}/LLTFSynchronizer.cpp"
    "${SOURCE}/LSIGDecoder.cpp"
    "${SOURCE}/LStfDetector.cpp"
    "${SOURCE}/MacFrameParser.cpp"
    "${SOURCE}/ProtectionExperimentIO.cpp"
    "${SOURCE}/ProtectionTest.cpp"
    "${SOURCE}/WiFiDemodulator.cpp"
    "${SOURCE}/WifiBcc.cpp"
    "${SOURCE}/WifiDataDecoder.cpp"
    "${SOURCE}/WifiOfdm.cpp"
    "${SOURCE}/WifiRxMonitor.cpp"
    "${SOURCE}/WifiScanInventory.cpp"
    "${SOURCE}/WifiScanner.cpp")
target_compile_features(wifi_receiver PUBLIC cxx_std_20)
target_include_directories(wifi_receiver PUBLIC "${SOURCE}" "${FFTW3_INCLUDE_DIR}")
target_link_libraries(wifi_receiver PUBLIC "${FFTW3F_LIBRARY}" Threads::Threads)

add_executable(protection_tests protection_tests.cpp)
target_link_libraries(protection_tests PRIVATE wifi_receiver)
add_executable(wifi_tests wifi_tests.cpp)
add_executable(wifi_scan_tests wifi_scan_tests.cpp)
add_executable(rx_lifecycle_tests rx_lifecycle_tests.cpp "${SOURCE}/ReaTimeFFT.cpp")
add_executable(rx_device_tests rx_device_tests.cpp "${SOURCE}/USRPDevice.cpp" "${SOURCE}/ReaTimeFFT.cpp")
target_include_directories(rx_device_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/mock_uhd")
target_link_libraries(rx_device_tests PRIVATE wifi_receiver)
target_link_libraries(wifi_tests PRIVATE wifi_receiver)
target_link_libraries(wifi_scan_tests PRIVATE wifi_receiver)
target_link_libraries(rx_lifecycle_tests PRIVATE wifi_receiver)
foreach(target IN ITEMS wifi_receiver wifi_tests wifi_scan_tests rx_lifecycle_tests rx_device_tests protection_tests)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /utf-8)
        target_compile_definitions(${target} PRIVATE _SILENCE_NONFLOATING_COMPLEX_DEPRECATION_WARNING)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endforeach()

enable_testing()
foreach(suite IN ITEMS coding mac phy stream)
    add_test(NAME wifi_${suite} COMMAND wifi_tests ${suite} "${CMAKE_CURRENT_SOURCE_DIR}/vectors")
endforeach()
foreach(suite IN ITEMS channels power inventory acquisition decoder continuous)
    add_test(NAME wifi_scan_${suite} COMMAND wifi_scan_tests ${suite} "${CMAKE_CURRENT_SOURCE_DIR}/vectors")
endforeach()
foreach(suite IN ITEMS switches spectrum recovery continuity)
    add_test(NAME rx_${suite} COMMAND rx_lifecycle_tests ${suite})
endforeach()

# Use a short plan for the repeated handoff tests, isolated from user configuration.
set(mock_workdir "${CMAKE_CURRENT_BINARY_DIR}/mock_x310")
file(MAKE_DIRECTORY "${mock_workdir}")
file(WRITE "${mock_workdir}/wifi_scan_channels.txt" "2.4 1
5 36
")
foreach(suite IN ITEMS handoffs transport cancellation protection)
    add_test(NAME rx_device_${suite} COMMAND rx_device_tests ${suite} "${CMAKE_CURRENT_SOURCE_DIR}/vectors")
    set_tests_properties(rx_device_${suite} PROPERTIES WORKING_DIRECTORY "${mock_workdir}" TIMEOUT 60)
endforeach()

foreach(suite IN ITEMS power comparison storage)
    add_test(NAME protection_${suite} COMMAND protection_tests ${suite} "${CMAKE_CURRENT_BINARY_DIR}/experiments")
endforeach()
