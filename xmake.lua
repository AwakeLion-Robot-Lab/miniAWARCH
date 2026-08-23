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

set_defaultplat("linux")
set_defaultarchs("arm64")
set_languages("gnu17", "gnuxx20")

toolchain("aarch64-none-linux-gnu")
    set_kind("standalone")
    set_description("Arm GNU Toolchain for the SG2002 Cortex-A53 core (arm64).")

    set_toolset("cc", "aarch64-none-linux-gnu-gcc")
    set_toolset("cxx", "aarch64-none-linux-gnu-g++")
    set_toolset("ld", "aarch64-none-linux-gnu-g++")
    set_toolset("as", "aarch64-none-linux-gnu-gcc")
    set_toolset("ar", "aarch64-none-linux-gnu-ar")
    set_toolset("strip", "aarch64-none-linux-gnu-strip")

    on_check(function (toolchain)
        local cxx = toolchain:tool("cxx")
        if not cxx or not cxx:find("aarch64-none-linux-gnu", 1, true) then
            os.raise("Arm GNU Toolchain (aarch64-none-linux-gnu) not found in PATH")
        end
        return cxx
    end)

    on_load(function (toolchain)
        toolchain:add("ldflags", "-static")
        toolchain:add("cxflags", "-mcpu=cortex-a53")
        toolchain:add("asflags", "-mcpu=cortex-a53")
        toolchain:add("syslinks", "pthread", "m", "rt", "dl")
        if is_mode("release") then
            toolchain:add("cxflags", "-flto")
            toolchain:add("ldflags", "-flto")
        end
    end)
toolchain_end()

if is_plat("cross") then
    add_cxflags("-mcpu=cortex-a53")
    add_asflags("-mcpu=cortex-a53")
    add_ldflags("-static")
    add_syslinks("pthread", "m", "rt", "dl")
    if is_mode("release") then
        add_cxflags("-flto")
        add_ldflags("-flto")
    end
end

add_rules("mode.debug", "mode.release")
if is_mode("debug") then
    set_symbols("debug")
    set_optimize("none")
    add_cxflags("-g")
elseif is_mode("release") then
    set_optimize("fastest")
    add_cxflags("-w")
end 

add_repositories("awakelion https://github.com/AwakeLion-Robot-Lab/awakelion-xmake-repo.git")

add_requires("eigen 5.0.0", "nanopb 0.4.9", "rapidyaml 0.10.0")

namespace("fosu-awakelion")
    -- communication library includes ipc and web communication
    target("miniawarch-comm")
        set_kind("static")
        add_packages("nanopb")
        add_includedirs("msg")
        add_files("msg/*.pb.c")

    -- core for node and their lifecycle        
    target("miniawarch-core")
        set_kind("headeronly")
             
    -- abstract layer include hal and osal
    target("miniawarch-al")
        set_kind("headeronly")

    -- maths, data structure and other useful utils are here
    target("miniawarch-utils")
        set_kind("headeronly")
        add_packages("eigen", "rapidyaml")

    for _, file in ipairs(os.files("test/*.cpp")) do
        local name = path.basename(file)
        target("miniawarch-test-" .. name)
            set_kind("binary")
            set_default(false)
            add_includedirs("include")
            add_files(file)
    end

namespace_end() --namespace fosu-awakelion
