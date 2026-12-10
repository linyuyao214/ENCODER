# ARM 交叉编译工具链定义（给 CMake 用的"出厂说明书"）
# 用法：cmake -B cmake-build-debug -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc_arm_toolchain.cmake
#
# CMAKE_SYSTEM_NAME=Generic 告诉 CMake：目标不是 Windows/Linux 这类主机，
# 是裸机系统 -> 编译器自检就不会再尝试链接 -lkernel32 之类的 Windows 库
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# 交叉编译器（CubeCLT 1.22.0）
set(CMAKE_C_COMPILER   "D:/ST_Tool/STM32CubeCLT_1.22.0/GNU-tools-for-STM32/bin/arm-none-eabi-gcc.exe")
set(CMAKE_CXX_COMPILER "D:/ST_Tool/STM32CubeCLT_1.22.0/GNU-tools-for-STM32/bin/arm-none-eabi-g++.exe")

# 注意：CubeCLT 的 Ninja 目录下有两份 ninja.exe，
# 顶层那份是坏的（一跑就 no such file or directory），bin\ 下这份才正常
set(CMAKE_MAKE_PROGRAM "D:/ST_Tool/STM32CubeCLT_1.22.0/Ninja/bin/ninja.exe")

# 编译器自检改成"编译静态库"而不是"链接可执行文件"——
# 裸机交叉编译器没有宿主运行时，链接 .exe 测试必挂，这行是关键
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# 裸机默认关闭对 C 标准库主程序特性的检查
set(CMAKE_C_COMPILER_WORKS 1)
set(CMAKE_CXX_COMPILER_WORKS 1)
