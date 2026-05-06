cmake_minimum_required(VERSION 3.10)
project(infantry_vision)

# C++标准与编译模式
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# 调试用Debug模式，发布时注释下面一行，取消注释Release行
set(CMAKE_BUILD_TYPE Debug)
# set(CMAKE_BUILD_TYPE Release)
# 树莓派Release模式专属优化（大幅提升运行速度）
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -march=native -mtune=native")

# 1. 寻找OpenCV
find_package(OpenCV 4 REQUIRED)

# 2. 设置MVS SDK路径（已确认树莓派上的实际路径）
set(MVS_SDK_PATH "/opt/MVS")

# 3. 包含头文件路径
include_directories(
    include
    ${OpenCV_INCLUDE_DIRS}
    ${MVS_SDK_PATH}/include
)

# 4. 链接库文件路径（已修正为树莓派64位aarch64）
link_directories(${MVS_SDK_PATH}/lib/aarch64)

# 5. 收集源文件
file(GLOB SRC
    src/*.cpp
)

# 6. 生成可执行文件
add_executable(vision ${SRC})

# 7. 链接库（已添加树莓派USB相机必需的依赖）
target_link_libraries(vision
    ${OpenCV_LIBS}
    MvCameraControl
    pthread
    usb-1.0
    udev
)

# 复制配置文件到编译目录
configure_file(
    ${CMAKE_SOURCE_DIR}/config.yaml
    ${CMAKE_BINARY_DIR}/config.yaml
    COPYONLY
)