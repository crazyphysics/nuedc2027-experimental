# ---------------------------------------------------------------------------
# TI Arm Clang (tiarmclang) 交叉编译工具链
#
# 用法：
#   cmake -S . -B build -G Ninja \
#         -DCMAKE_TOOLCHAIN_FILE=cmake/tiarmclang-toolchain.cmake
#
# 依赖：
#   - tiarmclang 在 PATH 中；不在 PATH 时按 CCS 常见安装布局自动查找，
#     仍找不到可用 -DTIARMCLANG_EXECUTABLE=... 指定
# ---------------------------------------------------------------------------

set(CMAKE_SYSTEM_NAME      Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# 交叉编译：try-compile 只编译成静态库，不做链接（否则没有链接脚本会失败）
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

find_program(TIARMCLANG_EXECUTABLE NAMES tiarmclang)

# 兜底：从桌面图标启动的 VS Code 通常不加载 shell profile，PATH 里没有 tiarmclang，
# 这里按 CCS / TI 的常见安装布局查找（取排序后最新版本）。
if(NOT TIARMCLANG_EXECUTABLE)
  file(GLOB _tiarmclang_candidates
    "$ENV{HOME}/.local/opt/ti/ccs*/ccs/tools/compiler/ti-cgt-armllvm_*/bin/tiarmclang"
    "$ENV{HOME}/ti/ccs*/ccs/tools/compiler/ti-cgt-armllvm_*/bin/tiarmclang"
    "/opt/ti/ccs*/ccs/tools/compiler/ti-cgt-armllvm_*/bin/tiarmclang")
  if(_tiarmclang_candidates)
    list(SORT _tiarmclang_candidates)
    list(GET _tiarmclang_candidates -1 _tiarmclang_found)
    set(TIARMCLANG_EXECUTABLE "${_tiarmclang_found}"
        CACHE FILEPATH "tiarmclang compiler" FORCE)
    unset(_tiarmclang_found)
  endif()
  unset(_tiarmclang_candidates)
endif()

if(NOT TIARMCLANG_EXECUTABLE)
  message(FATAL_ERROR
    "tiarmclang 未找到。请把它加入 PATH，或传 "
    "-DTIARMCLANG_EXECUTABLE=/path/to/tiarmclang")
endif()

# tiarmclang 是单 driver，C/C++ 都由它按文件后缀选择语言
set(CMAKE_C_COMPILER   "${TIARMCLANG_EXECUTABLE}")
set(CMAKE_CXX_COMPILER "${TIARMCLANG_EXECUTABLE}")
set(CMAKE_ASM_COMPILER "${TIARMCLANG_EXECUTABLE}")

# 由可执行文件反推工具链根目录：.../ti-cgt-armllvm_5.1.1.LTS/bin/tiarmclang
get_filename_component(TIARMCLANG_BIN  "${TIARMCLANG_EXECUTABLE}" DIRECTORY)
get_filename_component(TIARMCLANG_ROOT "${TIARMCLANG_BIN}" DIRECTORY)
set(CMAKE_AR "${TIARMCLANG_BIN}/tiarmar")
# TI 无独立 ranlib；且本工程不产静态库，用一个必定成功的命令占位
# （若给 tiarmar 会因缺少 's' 修饰符而报错）
set(CMAKE_RANLIB "true")

# 架构 / 优化 flags。放在 *_FLAGS_INIT 里，编译器探测（try-compile）也会使用。
# 优化一律 -O0（按用户要求，禁用优化）。
set(_TI_ARCH_FLAGS
  "-march=thumbv6m -mcpu=cortex-m0plus -mfloat-abi=soft -mlittle-endian -mthumb")
set(CMAKE_C_FLAGS_INIT   "${_TI_ARCH_FLAGS} -O0 -g -Wall")
set(CMAKE_CXX_FLAGS_INIT "${_TI_ARCH_FLAGS} -O0 -g -Wall")
unset(_TI_ARCH_FLAGS)

# 交叉编译时 find_* 只在目标侧查找；程序（工具）仍在主机侧找
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)

# 供 CMakeLists.txt 使用（-Wl,-i<toolchain>/lib 搜索 libc.a）
set(TIARMCLANG_LIB_DIR "${TIARMCLANG_ROOT}/lib" CACHE INTERNAL "")
