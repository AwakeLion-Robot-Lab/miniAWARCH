--[[
███╗   ███╗██╗███╗   ██╗██╗ █████╗ ██╗    ██╗ █████╗ ██████╗  ██████╗██╗  ██╗
████╗ ████║██║████╗  ██║██║██╔══██╗██║    ██║██╔══██╗██╔══██╗██╔════╝██║  ██║
██╔████╔██║██║██╔██╗ ██║██║███████║██║ █╗ ██║███████║██████╔╝██║     ███████║
██║╚██╔╝██║██║██║╚██╗██║██║██╔══██║██║███╗██║██╔══██║██╔══██╗██║     ██╔══██║
██║ ╚═╝ ██║██║██║ ╚████║██║██║  ██║╚███╔███╔╝██║  ██║██║  ██║╚██████╗██║  ██║
╚═╝     ╚═╝╚═╝╚═╝  ╚═══╝╚═╝╚═╝  ╚═╝ ╚══╝╚══╝ ╚═╝  ╚═╝╚═╝  ╚═╝ ╚═════╝╚═╝  ╚═╝
]]--
set_project("miniAWARCH")
set_version("0.0.1-alpha")
set_xmakever("2.9.8")

set_languages("gnu17", "gnuxx20")

option("target_cpu")
    set_default("")
    set_showmenu(true)
    set_description("Target ARM64 CPU for -mcpu (empty uses generic -march=armv8-a)")
option_end()

option("sysroot")
    set_default("")
    set_showmenu(true)
    set_description("Optional explicit --sysroot path for cross-compilation")
option_end()

option("static_link")
    set_default(false)
    set_showmenu(true)
    set_description("Link executables statically (-static)")
option_end()

add_rules("mode.debug", "mode.release")
add_cxflags("-Wall", "-Wextra")
if is_mode("debug") then
    set_symbols("debug")
    set_optimize("none")
    add_cxflags("-g")
elseif is_mode("release") then
    set_optimize("fastest")
end

if is_arch("arm64", "aarch64") then
    local cpu = get_config("target_cpu")
    local cpu_flag = (cpu and #cpu > 0) and ("-mcpu=" .. cpu) or "-march=armv8-a"
    add_cxflags(cpu_flag)
    add_asflags(cpu_flag)
end

local sysroot = get_config("sysroot")
if sysroot and #sysroot > 0 then
    add_cxflags("--sysroot=" .. sysroot)
    add_asflags("--sysroot=" .. sysroot)
    add_ldflags("--sysroot=" .. sysroot)
    add_shflags("--sysroot=" .. sysroot)
end

if get_config("static_link") then
    add_ldflags("-static")
end

add_repositories("awakelion https://github.com/AwakeLion-Robot-Lab/awakelion-xmake-repo.git")
add_requires("eigen 5.0.0", "rapidyaml 0.16.0", "nanopb 0.4.9.3")
add_requires("gtest 1.17.0", {configs = {main = true}})

namespace("fosu-awakelion")
    -- communication library for zero-copy IPC
    target("miniawarch-comm")
        set_kind("static")
        add_includedirs("include", {public = true})
        add_packages("nanopb", {public = true})

    -- core runtime for node lifecycle, executors, and diagnostics
    target("miniawarch-core")
        set_kind("headeronly")
        add_includedirs("include", {public = true})

    -- hardware and OS abstraction layer (HAL/OSAL) for cross-platform portability
    target("miniawarch-al")
        set_kind("headeronly")
        add_includedirs("include", {public = true})

    -- lock-free primitives, logger, config parser, and SIMD math utilities
    target("miniawarch-utils")
        set_kind("headeronly")
        add_includedirs("include", {public = true})
        add_packages("eigen", "rapidyaml", {public = true})

    for _, file in ipairs(os.files("test/*.cpp")) do
        local name = path.basename(file)
        target("miniawarch-test-" .. name)
            set_kind("binary")
            set_default(false)
            set_group("tests")
            add_includedirs("include", "test")
            add_deps("miniawarch-al", "miniawarch-utils", "miniawarch-core")
            add_packages("gtest")
            add_files(file)
            add_syslinks("pthread", "rt", "m", "dl")
            set_rundir("$(projectdir)")
            add_tests("miniawarch-test", {runargs = {"--gtest_color=yes"}})
    end

namespace_end() -- namespace fosu-awakelion
