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
set_defaultarchs("riscv64")
set_languages("gnu11", "gnuxx20")

-- 
toolchain("ruyi-sg2002")
    set_kind("gnu")
    set_description("gnu-plct-xthead toolchain with T-Head extensions for sg2002.")

    set_toolset("cc", "riscv64-plctxthead-linux-gnu-gcc")
    set_toolset("cxx", "riscv64-plctxthead-linux-gnu-g++")
    set_toolset("ld", "riscv64-plctxthead-linux-gnu-g++")
    set_toolset("as", "riscv64-plctxthead-linux-gnu-gcc")
    set_toolset("ar", "riscv64-plctxthead-linux-gnu-ar")
    set_toolset("strip", "riscv64-plctxthead-linux-gnu-strip")

    on_load(function (toolchain)
        toolchain:add("ldflags", "-static")
        local march = "-march=rv64gc_xtheadc"
        local mabi = "-mabi=lp64d"
        toolchain:add("cxflags", march, mabi)
        toolchain:add("asflags", march, mabi)
        toolchain:add("syslinks", "pthread", "m", "rt", "dl")
        if is_mode("release") then
            toolchain:add("cxflags", "-funroll-loops", "-finline-functions")
        end
    end)
toolchain_end()

add_rules("mode.debug", "mode.release")
if is_mode("debug") then
    set_symbols("debug")
    set_optimize("none")
    add_cxflags("-g")
elseif is_mode("release") then
    set_optimize("fastest")
    add_cxflags("-w")
end 

add_repositories("awakelion-xmake-repo https://github.com/AwakeLion-Robot-Lab/awakelion-xmake-repo.git")
add_requires("eigen 5.0.0", "nanopb 0.4.9", "rapidyaml 0.10.0")

namespace("fosu-awakelion")
    target("miniawarch-comm")
        set_kind("static")
        set_description("communication library includes ipc and web communication.")
        add_packages("nanopb")   

    target("miniawarch-core")
        set_kind("headeronly")
        set_description("core for node and their lifecycle.")
             
    target("miniawarch-al")
        set_kind("headeronly")
        set_description("abstract layer include hal and osal.")

    target("miniawarch-utils")
        set_kind("headeronly")
        set_description("maths, data structure and other utils are useful here.")
        add_packages("eigen")
        add_packages("eigen", "rapidyaml")

    for _, file in ipairs(os.files("test/*.cpp")) do
        local name = path.basename(file)
        target("miniawarch-test-" .. name)
            set_kind("binary")
            set_default(false)
            add_files(file)
    end

namespace_end() --namespace fosu-awakelion