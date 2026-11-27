# ============================================================================
# CSerialPort - 现代C++跨平台串口通信库
# ============================================================================
cmake_minimum_required(VERSION 3.14)

project(CSerialPort
    VERSION 3.1.0
    DESCRIPTION "Modern C++ Cross-Platform Serial Port Library"
    LANGUAGES CXX
)

# ============================================================================
# 编译选项
# ============================================================================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 导出编译命令（用于IDE和代码分析工具）
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 构建类型
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ============================================================================
# 选项
# ============================================================================
option(CSERIALPORT_BUILD_SHARED "Build shared library" ON)
option(CSERIALPORT_BUILD_STATIC "Build static library" ON)
option(CSERIALPORT_BUILD_EXAMPLES "Build examples" ON)
option(CSERIALPORT_BUILD_TESTS "Build tests" OFF)

# ============================================================================
# 平台检测
# ============================================================================
if(WIN32)
    set(CSERIALPORT_PLATFORM "Windows")
    set(CSERIALPORT_PLATFORM_DEFS CSERIALPORT_PLATFORM_WINDOWS=1 CSERIALPORT_PLATFORM_LINUX=0)
elseif(UNIX AND NOT APPLE)
    set(CSERIALPORT_PLATFORM "Linux")
    set(CSERIALPORT_PLATFORM_DEFS CSERIALPORT_PLATFORM_WINDOWS=0 CSERIALPORT_PLATFORM_LINUX=1)
elseif(APPLE)
    set(CSERIALPORT_PLATFORM "macOS")
    set(CSERIALPORT_PLATFORM_DEFS CSERIALPORT_PLATFORM_WINDOWS=0 CSERIALPORT_PLATFORM_LINUX=1)
    message(WARNING "macOS is treated as Linux-like platform for serial port access")
else()
    message(FATAL_ERROR "Unsupported platform")
endif()

message(STATUS "CSerialPort version: ${PROJECT_VERSION}")
message(STATUS "Platform: ${CSERIALPORT_PLATFORM}")
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

# ============================================================================
# 源文件
# ============================================================================
set(CSERIALPORT_SOURCES
    SerialPort.cpp
)

set(CSERIALPORT_HEADERS
    SerialPort.h
)

# ============================================================================
# 安装路径变量（需在 target_include_directories 之前引入）
# ============================================================================
include(GNUInstallDirs)

# ============================================================================
# 编译器警告
# ============================================================================
if(MSVC)
    add_compile_options(/W4 /WX-)
    add_compile_options(/utf-8)
    # 禁用一些不必要的警告
    add_compile_options(/wd4251)  # DLL导出警告
    add_compile_options(/wd4275)  # 非DLL接口类警告
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
    add_compile_options(-Wno-unused-parameter)
endif()

# ============================================================================
# 静态库
# ============================================================================
if(CSERIALPORT_BUILD_STATIC)
    add_library(cserialport_static STATIC ${CSERIALPORT_SOURCES} ${CSERIALPORT_HEADERS})

    target_compile_definitions(cserialport_static PUBLIC ${CSERIALPORT_PLATFORM_DEFS} CSERIALPORT_STATIC)

    # 安装布局为 <prefix>/include/cserialport/SerialPort.h，
    # INSTALL_INTERFACE 必须与之保持一致，否则下游找不到头文件
    target_include_directories(cserialport_static
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/cserialport>
    )
    
    # 平台特定链接库
    if(WIN32)
        target_link_libraries(cserialport_static PUBLIC setupapi)
    elseif(UNIX)
        target_link_libraries(cserialport_static PUBLIC pthread)
    endif()
    
    # EXPORT_NAME 决定安装后 find_package 暴露的名字：CSerialPort::static
    set_target_properties(cserialport_static PROPERTIES
        OUTPUT_NAME cserialport
        EXPORT_NAME static
        ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib
    )

    # 构建树内别名
    add_library(CSerialPort::static ALIAS cserialport_static)
endif()

# ============================================================================
# 动态库
# ============================================================================
if(CSERIALPORT_BUILD_SHARED)
    add_library(cserialport_shared SHARED ${CSERIALPORT_SOURCES} ${CSERIALPORT_HEADERS})

    target_compile_definitions(cserialport_shared PUBLIC ${CSERIALPORT_PLATFORM_DEFS})

    target_include_directories(cserialport_shared
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/cserialport>
    )
    
    # 平台特定链接库
    if(WIN32)
        target_link_libraries(cserialport_shared PUBLIC setupapi)
        target_compile_definitions(cserialport_shared PRIVATE CSERIALPORT_EXPORTS)
    elseif(UNIX)
        target_link_libraries(cserialport_shared PUBLIC pthread)
    endif()
    
    set_target_properties(cserialport_shared PROPERTIES
        OUTPUT_NAME cserialport
        EXPORT_NAME shared
        LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
        VERSION ${PROJECT_VERSION}
        SOVERSION ${PROJECT_VERSION_MAJOR}
    )

    # 构建树内别名
    add_library(CSerialPort::shared ALIAS cserialport_shared)
endif()

# ============================================================================
# 默认库别名
# ============================================================================
# 注意: ALIAS 目标不会被 install(EXPORT) 导出，因此安装后由
# cmake/CSerialPortConfig.cmake.in 创建同名的 INTERFACE IMPORTED 目标。
set(CSERIALPORT_DEFAULT_TARGET "")
if(CSERIALPORT_BUILD_STATIC)
    add_library(CSerialPort::CSerialPort ALIAS cserialport_static)
    set(CSERIALPORT_DEFAULT_TARGET "static")
elseif(CSERIALPORT_BUILD_SHARED)
    add_library(CSerialPort::CSerialPort ALIAS cserialport_shared)
    set(CSERIALPORT_DEFAULT_TARGET "shared")
else()
    message(FATAL_ERROR "CSerialPort: at least one of CSERIALPORT_BUILD_STATIC / "
                        "CSERIALPORT_BUILD_SHARED must be ON")
endif()

# ============================================================================
# 示例程序
# ============================================================================
if(CSERIALPORT_BUILD_EXAMPLES)
    # 创建示例目录
    file(MAKE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/examples)
    
    # 示例1：基本使用
    add_executable(example_basic examples/example_basic.cpp)
    target_link_libraries(example_basic PRIVATE CSerialPort::CSerialPort)
    set_target_properties(example_basic PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin/examples
    )
    
    # 示例2：枚举串口
    add_executable(example_enumerate examples/example_enumerate.cpp)
    target_link_libraries(example_enumerate PRIVATE CSerialPort::CSerialPort)
    set_target_properties(example_enumerate PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin/examples
    )
    
    # 示例3：异步接收
    add_executable(example_async examples/example_async.cpp)
    target_link_libraries(example_async PRIVATE CSerialPort::CSerialPort)
    set_target_properties(example_async PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin/examples
    )
endif()

# ============================================================================
# 测试
# ============================================================================
if(CSERIALPORT_BUILD_TESTS)
    enable_testing()

    # 单元测试（纯逻辑，无需真实硬件）
    add_executable(test_serialport tests/test_serialport.cpp)
    target_link_libraries(test_serialport PRIVATE CSerialPort::CSerialPort)
    set_target_properties(test_serialport PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin/tests
    )

    add_test(NAME SerialPortTests COMMAND test_serialport)

    # 实机/回环测试：需要真实串口，默认不参与 ctest 全量运行
    add_executable(test_loopback tests/test_loopback.cpp)
    target_link_libraries(test_loopback PRIVATE CSerialPort::CSerialPort)
    set_target_properties(test_loopback PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin/tests
    )

    add_test(NAME SerialPortLoopback COMMAND test_loopback)
    set_tests_properties(SerialPortLoopback PROPERTIES
        LABELS "manual"
        TIMEOUT 120
    )

    # 自定义测试目标
    add_custom_target(run_tests
        COMMAND ${CMAKE_CTEST_COMMAND} --output-on-failure -LE manual
        DEPENDS test_serialport test_loopback
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
        COMMENT "Running unit tests (manual hardware tests excluded)..."
    )
endif()

# ============================================================================
# 安装
# ============================================================================

# 安装头文件
install(FILES ${CSERIALPORT_HEADERS}
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/cserialport
)

# 安装库
if(CSERIALPORT_BUILD_STATIC)
    install(TARGETS cserialport_static
        EXPORT CSerialPortTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    )
endif()

if(CSERIALPORT_BUILD_SHARED)
    install(TARGETS cserialport_shared
        EXPORT CSerialPortTargets
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    )
endif()

# 安装CMake配置文件
install(EXPORT CSerialPortTargets
    FILE CSerialPortTargets.cmake
    NAMESPACE CSerialPort::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CSerialPort
)

# 创建配置文件
include(CMakePackageConfigHelpers)

set(CSERIALPORT_DEFAULT_LIBRARY ${CSERIALPORT_DEFAULT_TARGET})
message(STATUS "CSerialPort default target: CSerialPort::${CSERIALPORT_DEFAULT_LIBRARY}")

configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/CSerialPortConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/CSerialPortConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CSerialPort
    PATH_VARS CMAKE_INSTALL_INCLUDEDIR
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/CSerialPortConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/CSerialPortConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/CSerialPortConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CSerialPort
)

# ============================================================================
# 打印配置摘要
# ============================================================================
message(STATUS "")
message(STATUS "CSerialPort Configuration Summary")
message(STATUS "==================================")
message(STATUS "  Version:        ${PROJECT_VERSION}")
message(STATUS "  Platform:       ${CSERIALPORT_PLATFORM}")
message(STATUS "  Build type:     ${CMAKE_BUILD_TYPE}")
message(STATUS "  C++ Standard:   ${CMAKE_CXX_STANDARD}")
message(STATUS "  Build shared:   ${CSERIALPORT_BUILD_SHARED}")
message(STATUS "  Build static:   ${CSERIALPORT_BUILD_STATIC}")
message(STATUS "  Build examples: ${CSERIALPORT_BUILD_EXAMPLES}")
message(STATUS "  Build tests:    ${CSERIALPORT_BUILD_TESTS}")
if(CSERIALPORT_BUILD_TESTS)
    message(STATUS "    Run tests:    cmake --build . --target run_tests")
endif()
message(STATUS "")