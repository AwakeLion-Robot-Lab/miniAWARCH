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
    set_description("Target CPU for -mcpu (ARM64, empty uses -march=armv8-a) or -march (x86_64)")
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

local target_cpu = get_config("target_cpu")
if is_arch("arm64", "aarch64") then
    local cpu_flag = (target_cpu and #target_cpu > 0) and ("-mcpu=" .. target_cpu) or "-march=armv8-a"
    add_cxflags(cpu_flag)
    add_asflags(cpu_flag)
elseif is_arch("x86_64", "x64") then
    if target_cpu and #target_cpu > 0 then
        local march_flag = "-march=" .. target_cpu
        add_cxflags(march_flag)
        add_asflags(march_flag)
    end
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

add_requires("eigen 5.0.1", {system = false})
add_requires("manif 0.0.5", "rapidyaml 0.16.0", "flatbuffers v25.12.19", "zenoh-pico 1.10.2",
    "tinyxml2 11.0.0")
add_requires("gtest 1.17.0", {configs = {main = true}})
add_requireconfs("*.eigen", {version = "5.0.1", system = false, override = true})

includes("xmake/rules/*.lua")

add_requires("tinyxml2_host 11.0.0", {host = true})
if is_cross() then
    add_requires("flatbuffers~host v25.12.19", {host = true, kind = "binary", alias = "flatbuffers_host"})
end

namespace("fosu-awakelion")
    -- communication library for zero-copy IPC
    target("miniawarch-comm-ipc")
        set_kind("headeronly")
        add_rules("miniawarch.install_export")
        add_deps("miniawarch-al", "miniawarch-utils")
        add_includedirs("include", {public = true})
        add_headerfiles(
            "include/(miniawarch/comm/*.hpp)",
            "include/(miniawarch/comm/ipc/*.hpp)",
            "include/(miniawarch/impl/comm/*.hpp)",
            "include/(miniawarch/impl/comm/ipc/*.hpp)"
        )
        remove_headerfiles("include/(miniawarch/comm/ipc/bridge.hpp)")
        add_packages("flatbuffers", {public = true})

    -- remote communication wrappers over zenoh-pico
    target("miniawarch-comm-web")
        set_kind("headeronly")
        add_rules("miniawarch.install_export")
        add_deps("miniawarch-comm-ipc")
        add_includedirs("include", {public = true})
        add_headerfiles(
            "include/(miniawarch/comm/web/*.hpp)",
            "include/(miniawarch/impl/comm/web/*.hpp)"
        )
        add_packages("zenoh-pico", {public = true})

    -- built-in standard FlatBuffers message headers and compile-time traits
    target("miniawarch-comm-msgs")
        set_kind("headeronly")
        add_rules("miniawarch.install_export")
        add_rules("miniawarch.flatbuffers", {
            header_prefix = "miniawarch/comm/msg",
            install_headers = true,
        })
        add_deps("miniawarch-comm-ipc")
        add_headerfiles("include/(miniawarch/comm/msg/*.fbs)")
        add_files("include/miniawarch/comm/msg/*.fbs")

    -- core runtime for node lifecycle, executors, and diagnostics
    target("miniawarch-core")
        set_kind("headeronly")
        add_rules("miniawarch.install_export")
        add_deps("miniawarch-al", "miniawarch-utils", "miniawarch-comm-ipc")
        add_includedirs("include", {public = true})
        add_headerfiles(
            "include/(miniawarch/miniawarch.hpp)",
            "include/(miniawarch/core/*.hpp)",
            "include/(miniawarch/impl/core/*.hpp)"
        )

    -- hardware and OS abstraction layer (HAL/OSAL) for cross-platform portability
    target("miniawarch-al")
        set_kind("headeronly")
        add_rules("miniawarch.install_export")
        add_includedirs("include", {public = true})
        add_headerfiles(
            "include/(miniawarch/osal/*.hpp)",
            "include/(miniawarch/hal/*.hpp)",
            "include/(miniawarch/impl/osal/*.hpp)",
            "include/(miniawarch/impl/hal/*.hpp)"
        )

    -- common utilities and building blocks
    target("miniawarch-utils")
        set_kind("headeronly")
        add_rules("miniawarch.install_export")
        add_includedirs("include", {public = true})
        add_headerfiles(
            "include/(miniawarch/utils/*.hpp)",
            "include/(miniawarch/impl/utils/*.hpp)"
        )
        add_defines("EIGEN_DONT_PARALLELIZE", {public = true})
        if is_mode("debug") then
            add_defines("EIGEN_RUNTIME_NO_MALLOC", {public = true})
        end
        add_packages("eigen", "manif", "rapidyaml", "tinyxml2", {public = true})

    for _, file in ipairs(os.files("test/*.cpp")) do
        local name = path.basename(file)
        target("miniawarch-test-" .. name)
            set_kind("binary")
            set_default(false)
            set_group("tests")
            add_includedirs("include", "test")
            add_deps(
                "miniawarch-al",
                "miniawarch-utils",
                "miniawarch-comm-ipc",
                "miniawarch-core"
            )
            add_packages("gtest")
            if name == "test_fbs_pubsub" then
                add_deps("miniawarch-comm-msgs")
                add_rules("miniawarch.flatbuffers")
                add_files("test/fbs/*.fbs")
            end
            if name == "test_urdf_tf" then
                add_deps("miniawarch-comm-msgs")
                add_rules("miniawarch.urdf_tf")
                add_files("test/urdf/*.urdf")
                if not is_cross() then
                    on_load(function (target)
                        if not target:is_plat("cross") and target:arch() == os.arch() then
                            local exe_ext = is_host("windows") and ".exe" or ""
                            local tool_bin = path.join(target:autogendir(), "rules", "urdf_tf", "urdf_tf_gen" .. exe_ext)
                            target:add("defines", 'MINIAWARCH_URDF_TF_GEN_BIN="' .. tool_bin:gsub("\\", "/") .. '"')
                        end
                    end)
                end
            end
            if name == "test_ipc_service" or name == "test_tf" then
                add_deps("miniawarch-comm-msgs")
            end
            if name:startswith("test_zenoh") then
                add_deps("miniawarch-comm-web", "miniawarch-comm-msgs")
            end
            add_files(file)
            add_syslinks("pthread", "rt", "m", "dl")
            set_rundir("$(projectdir)")
            add_tests("miniawarch-test", {runargs = {"--gtest_color=yes"}})
    end

namespace_end() -- namespace fosu-awakelion
