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
add_requires("eigen 5.0.0", "rapidyaml 0.16.0", "flatbuffers v25.12.19")
if is_cross() then
    add_requires("flatbuffers v25.12.19", {host = true, alias = "flatbuffers_host"})
end
add_requires("gtest 1.17.0", {configs = {main = true}})

-- Compile `.fbs` schemas with `flatc` and generate paired `*_traits.hpp` from `.bfbs` reflection
local miniawarch_root = os.scriptdir()
rule("miniawarch.flatbuffers")
    set_extensions(".fbs")

    on_load(function (target)
        local outdir = path.join(target:autogendir(), "rules", "flatbuffers")
        local header_prefix = target:extraconf("rules", "miniawarch.flatbuffers", "header_prefix")
        local gendest = (header_prefix and #header_prefix > 0)
            and path.join(outdir, header_prefix) or outdir
        os.mkdir(outdir)
        os.mkdir(gendest)
        target:add("packages", "flatbuffers", {public = true})
        target:add("includedirs", outdir, {public = true})
        -- Ensure downstream targets wait for generated headers before compiling `.cpp` files
        target:set("policy", "build.fence", true)
    end)

    before_build(function (target, opt)
        import("core.project.depend")
        import("core.project.project")
        import("lib.detect.find_tool")
        import("utils.progress")

        local sourcebatch = target:sourcebatches()["miniawarch.flatbuffers"]
        local sourcefiles = sourcebatch and sourcebatch.sourcefiles or {}
        if #sourcefiles == 0 then
            return
        end

        local cross = not (target:is_plat(os.host()) and target:is_arch(os.arch()))
        local fb_pkg = cross and project.required_package("flatbuffers_host")
            or (target:pkg("flatbuffers") or project.required_package("flatbuffers"))
        assert(fb_pkg, "miniawarch.flatbuffers: required flatbuffers package not found")

        local fb_bin_dir = fb_pkg:installdir("bin")
        local fb_inc_dir = table.wrap(fb_pkg:get("sysincludedirs"))[1]
            or table.wrap(fb_pkg:get("includedirs"))[1]
            or fb_pkg:installdir("include")
        assert(fb_inc_dir and os.isdir(fb_inc_dir), "miniawarch.flatbuffers: include dir not found")

        local flatc_tool = find_tool("flatc", {paths = {fb_bin_dir}, norun = true})
        assert(flatc_tool, "miniawarch.flatbuffers: flatc not found in " .. tostring(fb_bin_dir))
        local flatc = flatc_tool.program

        local outdir = path.join(target:autogendir(), "rules", "flatbuffers")
        local header_prefix = target:extraconf("rules", "miniawarch.flatbuffers", "header_prefix")
        local gendest = (header_prefix and #header_prefix > 0)
            and path.join(outdir, header_prefix) or outdir
        os.mkdir(outdir)
        os.mkdir(gendest)

        local tool_src = path.join(miniawarch_root, "tools", "fbs_traits_gen.cpp")
        local exe_ext = is_host("windows") and ".exe" or ""
        local tool_bin = path.join(outdir, "fbs_traits_gen" .. exe_ext)
        depend.on_changed(function ()
            progress.show(opt.progress, "${color.build.object}building host fbs_traits_gen")
            local msvc_envs
            local host_cl
            if is_host("windows") then
                import("core.tool.toolchain")
                local msvc = toolchain.load("msvc")
                if msvc and msvc:check() then
                    host_cl = msvc:tool("cxx")
                    msvc_envs = msvc:runenvs()
                end
            end
            if host_cl then
                local obj_file = path.join(outdir, "fbs_traits_gen.obj")
                os.vrunv(host_cl, {
                    "/nologo",
                    "/std:c++20",
                    "/EHsc",
                    "/O2",
                    "/W4",
                    "/WX",
                    "/external:W0",
                    "/external:I" .. fb_inc_dir,
                    "/Fo:" .. obj_file,
                    "/Fe:" .. tool_bin,
                    tool_src,
                }, {envs = msvc_envs})
            else
                local host_cxx = find_tool("c++") or find_tool("g++") or find_tool("clang++")
                assert(host_cxx, "miniawarch.flatbuffers: host C++ compiler not found")
                os.vrunv(host_cxx.program, {
                    "-std=c++20",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-isystem",
                    fb_inc_dir,
                    tool_src,
                    "-o",
                    tool_bin,
                })
            end
        end, {
            files = {tool_src},
            dependfile = tool_bin .. ".d",
            values = {fb_inc_dir, tool_bin},
            changed = not os.isfile(tool_bin),
        })

        local inc_seen = {}
        local inc_dirs = {}
        local inc_flags = {}
        local function add_inc_dir(dir)
            if dir and #dir > 0 and not inc_seen[dir] then
                inc_seen[dir] = true
                table.insert(inc_dirs, dir)
                table.insert(inc_flags, "-I")
                table.insert(inc_flags, dir)
            end
        end

        local stem_seen = {}
        for _, f in ipairs(sourcefiles) do
            local stem = path.basename(f)
            assert(
                not stem_seen[stem],
                "miniawarch.flatbuffers: duplicate schema basename '" .. stem .. ".fbs'"
            )
            stem_seen[stem] = f
            add_inc_dir(path.directory(f))
        end
        local extra_incs = target:extraconf("rules", "miniawarch.flatbuffers", "includedirs")
        if extra_incs then
            for _, d in ipairs(table.wrap(extra_incs)) do
                add_inc_dir(d)
            end
        end
        add_inc_dir(os.projectdir())

        -- Track all `.fbs` schemas in include directories so edited imports trigger regeneration
        local dep_inputs = {tool_src}
        local dep_seen = {[tool_src] = true}
        for _, f in ipairs(sourcefiles) do
            if not dep_seen[f] then
                dep_seen[f] = true
                table.insert(dep_inputs, f)
            end
        end
        for _, d in ipairs(inc_dirs) do
            if d ~= os.projectdir() then
                for _, f in ipairs(os.files(path.join(d, "*.fbs"))) do
                    if not dep_seen[f] then
                        dep_seen[f] = true
                        table.insert(dep_inputs, f)
                    end
                end
            end
        end

        for _, sourcefile in ipairs(sourcefiles) do
            local stem = path.basename(sourcefile)
            local gen_hdr = path.join(gendest, stem .. "_generated.h")
            local bfbs_file = path.join(outdir, stem .. ".bfbs")
            local traits_hdr = path.join(gendest, stem .. "_traits.hpp")
            local rel_source = path.relative(sourcefile, os.projectdir()):gsub("\\", "/")

            depend.on_changed(function ()
                progress.show(opt.progress, "${color.build.object}flatbuffers %s", rel_source)
                os.vrunv(flatc, table.join(
                    {"--cpp", "--gen-object-api", "--gen-name-strings"},
                    inc_flags,
                    {"-o", gendest, sourcefile}
                ))
                os.vrunv(flatc, table.join(
                    {"-b", "--schema", "--bfbs-filenames", os.projectdir()},
                    inc_flags,
                    {"-o", outdir, sourcefile}
                ))
                os.vrunv(tool_bin, {
                    "--bfbs", bfbs_file,
                    "--source", rel_source,
                    "--generated-header", stem .. "_generated.h",
                    "--output", traits_hdr,
                })
            end, {
                files = dep_inputs,
                dependfile = path.join(outdir, stem .. ".fbs.d"),
                values = {flatc, rel_source, header_prefix or "", inc_flags},
                changed = (not os.isfile(gen_hdr)) or (not os.isfile(traits_hdr)),
            })
        end
    end)

    on_build_files(function (target, sourcebatch, opt)
    end)
rule_end()

namespace("fosu-awakelion")
    -- communication library for zero-copy IPC
    target("miniawarch-comm")
        set_kind("headeronly")
        add_includedirs("include", {public = true})
        add_packages("flatbuffers", {public = true})

    -- built-in standard FlatBuffers message headers and compile-time traits
    target("miniawarch-comm-msgs")
        set_kind("headeronly")
        add_rules("miniawarch.flatbuffers", {header_prefix = "miniawarch/comm/msg"})
        add_deps("miniawarch-comm")
        add_files("include/miniawarch/comm/msg/*.fbs")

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
            add_deps(
                "miniawarch-al",
                "miniawarch-utils",
                "miniawarch-comm",
                "miniawarch-comm-msgs",
                "miniawarch-core"
            )
            add_packages("gtest")
            if name == "test_fbs_pubsub" then
                add_rules("miniawarch.flatbuffers")
                add_files("test/fbs/*.fbs")
            end
            add_files(file)
            add_syslinks("pthread", "rt", "m", "dl")
            set_rundir("$(projectdir)")
            add_tests("miniawarch-test", {runargs = {"--gtest_color=yes"}})
    end

namespace_end() -- namespace fosu-awakelion
