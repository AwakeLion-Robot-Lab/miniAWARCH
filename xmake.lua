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
add_requires("eigen 5.0.0", "manif 0.0.5", "rapidyaml 0.16.0", "flatbuffers v25.12.19", "zenoh-pico 1.10.2")
if is_cross() then
    add_requires("flatbuffers v25.12.19", {host = true, alias = "flatbuffers_host"})
end
add_requires("gtest 1.17.0", {configs = {main = true}})
add_requireconfs("manif.eigen", {override = true})  -- use eigen from xmake package

-- Compile `.fbs` schemas with `flatc` and generate paired `*_traits.hpp` from `.bfbs` reflection
local miniawarch_root = os.scriptdir()
rule("miniawarch.flatbuffers")
    set_extensions(".fbs")

    on_load(function (target)
        local outdir = path.join(target:autogendir(), "rules", "flatbuffers")
        local header_prefix = target:extraconf("rules", "miniawarch.flatbuffers", "header_prefix")
        local gendest = (header_prefix and #header_prefix > 0)
            and path.join(outdir, header_prefix) or outdir
        local paths = {
            outdir = outdir,
            header_prefix = header_prefix or "",
            gendest = gendest,
        }
        target:data_set("miniawarch.flatbuffers.paths", paths)
        target:data_set("miniawarch.flatbuffers.generate", function (t, opt)
            import("core.project.depend")
            import("core.project.project")
            import("lib.detect.find_tool")
            import("utils.progress")

            local sourcebatch = t:sourcebatches()["miniawarch.flatbuffers"]
            local sourcefiles = sourcebatch and sourcebatch.sourcefiles or {}
            if #sourcefiles == 0 then
                return {}
            end

            local fb_pkg = project.required_package("flatbuffers_host")
                or t:pkg("flatbuffers")
                or project.required_package("flatbuffers")
            assert(fb_pkg, "miniawarch.flatbuffers: required flatbuffers package not found")

            local fb_bin_dir = fb_pkg:installdir("bin")
            local fb_inc_dir = table.wrap(fb_pkg:get("sysincludedirs"))[1]
                or table.wrap(fb_pkg:get("includedirs"))[1]
                or fb_pkg:installdir("include")
            assert(
                fb_inc_dir and os.isdir(fb_inc_dir),
                "miniawarch.flatbuffers: include dir not found"
            )

            local flatc_tool = find_tool("flatc", {paths = {fb_bin_dir}, norun = true})
            assert(
                flatc_tool,
                "miniawarch.flatbuffers: flatc not found in " .. tostring(fb_bin_dir)
            )
            local flatc = flatc_tool.program

            os.mkdir(paths.outdir)
            os.mkdir(paths.gendest)

            local tool_src = path.join(miniawarch_root, "tools", "fbs_traits_gen.cpp")
            local exe_ext = is_host("windows") and ".exe" or ""
            local tool_bin = path.join(paths.outdir, "fbs_traits_gen" .. exe_ext)
            local prog = opt and opt.progress or 0
            depend.on_changed(function ()
                progress.show(prog, "${color.build.object}building host fbs_traits_gen")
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
                    local obj_file = path.join(paths.outdir, "fbs_traits_gen.obj")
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
            local extra_incs = t:extraconf("rules", "miniawarch.flatbuffers", "includedirs")
            if extra_incs then
                for _, d in ipairs(table.wrap(extra_incs)) do
                    add_inc_dir(d)
                end
            end
            add_inc_dir(os.projectdir())

            -- Track all `.fbs` schemas in include directories so edited imports trigger rebuild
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

            local generated_headers = {}
            for _, sourcefile in ipairs(sourcefiles) do
                local stem = path.basename(sourcefile)
                local gen_hdr = path.join(paths.gendest, stem .. "_generated.h")
                local bfbs_file = path.join(paths.outdir, stem .. ".bfbs")
                local traits_hdr = path.join(paths.gendest, stem .. "_traits.hpp")
                local rel_source = path.relative(sourcefile, os.projectdir()):gsub("\\", "/")

                depend.on_changed(function ()
                    progress.show(prog, "${color.build.object}flatbuffers %s", rel_source)
                    os.vrunv(flatc, table.join(
                        {"--cpp", "--gen-object-api", "--gen-name-strings"},
                        inc_flags,
                        {"-o", paths.gendest, sourcefile}
                    ))
                    os.vrunv(flatc, table.join(
                        {"-b", "--schema", "--bfbs-filenames", os.projectdir()},
                        inc_flags,
                        {"-o", paths.outdir, sourcefile}
                    ))
                    os.vrunv(tool_bin, {
                        "--bfbs", bfbs_file,
                        "--source", rel_source,
                        "--generated-header", stem .. "_generated.h",
                        "--output", traits_hdr,
                    })
                end, {
                    files = dep_inputs,
                    dependfile = path.join(paths.outdir, stem .. ".fbs.d"),
                    values = {flatc, rel_source, paths.header_prefix, inc_flags},
                    changed = (not os.isfile(gen_hdr)) or (not os.isfile(traits_hdr)),
                })
                table.insert(generated_headers, gen_hdr)
                table.insert(generated_headers, traits_hdr)
            end
            return generated_headers
        end)
        os.mkdir(outdir)
        os.mkdir(gendest)
        target:add("packages", "flatbuffers", {public = true})
        target:add("includedirs", outdir, {public = true})
        -- Ensure downstream targets wait for generated headers before compiling `.cpp` files
        target:set("policy", "build.fence", true)
    end)

    before_build(function (target, opt)
        target:data("miniawarch.flatbuffers.generate")(target, opt)
    end)

    on_build_files(function (target, sourcebatch, opt)
    end)

    after_install(function (target, opt)
        if not target:extraconf("rules", "miniawarch.flatbuffers", "install_headers") then
            return
        end
        if not target:installdir() then
            return
        end
        local generated = target:data("miniawarch.flatbuffers.generate")(target, opt)
        if #generated == 0 then
            return
        end
        local paths = target:data("miniawarch.flatbuffers.paths")
        local install_inc = (#paths.header_prefix > 0)
            and path.join(target:includedir(), paths.header_prefix)
            or target:includedir()
        os.mkdir(install_inc)
        for _, hdr in ipairs(generated) do
            assert(os.isfile(hdr), "miniawarch.flatbuffers: missing " .. hdr)
            os.cp(hdr, install_inc)
        end
    end)
rule_end()

-- Export CMake targets (aggregating all installed headeronly targets) and pkg-config files
rule("miniawarch.install_export")
    after_install(function (target, opt)
        import("core.project.project")
        import("target.action.install.cmake_importfiles")
        import("target.action.install.pkgconfig_importfiles")
        assert(
            target:is_library(),
            "miniawarch.install_export: only supports library target " .. target:name()
        )
        local installdir = target:installdir()
        if not installdir then
            return
        end
        installdir = path.normalize(installdir)
        local libdir = path.normalize(target:libdir())
        local libsubdir = path.relative(libdir, installdir)
        local export_opt = table.join(opt or {}, {libdir = libsubdir})
        cmake_importfiles(target, export_opt)
        pkgconfig_importfiles(target, export_opt)

        local projectname = project.name() or target:name()
        local cmake_dir = path.join(libdir, "cmake", projectname)
        local rel_prefix = path.relative(installdir, cmake_dir):gsub("\\", "/")
        local target_cmake = path.join(cmake_dir, target:name() .. "Targets.cmake")
        if os.isfile(target_cmake) then
            local content = io.readfile(target_cmake):gsub("\r\n", "\n")
            local old_prefix_block = table.concat({
                "get_filename_component(_IMPORT_PREFIX \"${CMAKE_CURRENT_LIST_FILE}\" PATH)",
                "get_filename_component(_IMPORT_PREFIX \"${_IMPORT_PREFIX}\" PATH)",
                "get_filename_component(_IMPORT_PREFIX \"${_IMPORT_PREFIX}\" PATH)",
                "get_filename_component(_IMPORT_PREFIX \"${_IMPORT_PREFIX}\" PATH)",
            }, "\n")
            local ppos = content:find(old_prefix_block, 1, true)
            if ppos then
                local new_prefix = "get_filename_component("
                    .. "_IMPORT_PREFIX \"${CMAKE_CURRENT_LIST_DIR}/"
                    .. rel_prefix .. "\" ABSOLUTE)"
                content = content:sub(1, ppos - 1)
                    .. new_prefix
                    .. content:sub(ppos + #old_prefix_block)
            end
            local dep_links = {}
            for _, dep in ipairs(target:orderdeps()) do
                if dep:is_library() then
                    table.insert(dep_links, projectname .. "::" .. dep:name())
                end
            end
            local extra = {
                "",
                "set_property(TARGET " .. projectname .. "::" .. target:name()
                    .. " APPEND PROPERTY INTERFACE_COMPILE_FEATURES cxx_std_20)",
            }
            if #dep_links > 0 then
                table.insert(
                    extra,
                    "set_property(TARGET " .. projectname .. "::" .. target:name()
                        .. " APPEND PROPERTY INTERFACE_LINK_LIBRARIES \""
                        .. table.concat(dep_links, ";") .. "\")"
                )
            end
            local marker = "# Cleanup temporary variables."
            local pos = content:find(marker, 1, true)
            if pos then
                content = content:sub(1, pos - 1)
                    .. table.concat(extra, "\n") .. "\n\n"
                    .. content:sub(pos)
            end
            io.writefile(target_cmake, content)
        end

        local version = target:get("version") or project.version() or "0.0.1"
        local version_lines = {
            "set(PACKAGE_VERSION \"" .. version .. "\")",
            "",
            "if(PACKAGE_VERSION VERSION_LESS PACKAGE_FIND_VERSION)",
            "  set(PACKAGE_VERSION_COMPATIBLE FALSE)",
            "else()",
            "  set(PACKAGE_VERSION_COMPATIBLE TRUE)",
            "  if(PACKAGE_FIND_VERSION STREQUAL PACKAGE_VERSION)",
            "    set(PACKAGE_VERSION_EXACT TRUE)",
            "  endif()",
            "endif()",
        }
        io.writefile(
            path.join(cmake_dir, projectname .. "ConfigVersion.cmake"),
            table.concat(version_lines, "\n") .. "\n"
        )

        local target_files = os.files(path.join(cmake_dir, "*Targets.cmake"))
        table.sort(target_files)
        local lines = {
            "get_filename_component("
                .. "PACKAGE_PREFIX_DIR \"${CMAKE_CURRENT_LIST_DIR}/"
                .. rel_prefix .. "\" ABSOLUTE)",
            "",
            "macro(set_and_check _var _file)",
            "  set(${_var} \"${_file}\")",
            "  if(NOT EXISTS \"${_file}\")",
            "    message(FATAL_ERROR"
                .. " \"File or directory ${_file} referenced by variable ${_var}"
                .. " does not exist !\")",
            "  endif()",
            "endmacro()",
            "",
            "macro(check_required_components _NAME)",
            "  set(_missing_components)",
            "  foreach(comp ${${_NAME}_FIND_COMPONENTS})",
            "    if(NOT ${_NAME}_${comp}_FOUND)",
            "      if(${_NAME}_FIND_REQUIRED_${comp})",
            "        set(${_NAME}_FOUND FALSE)",
            "        list(APPEND _missing_components ${comp})",
            "      endif()",
            "    endif()",
            "  endforeach()",
            "  if(_missing_components)",
            "    string(JOIN \", \" _missing_str ${_missing_components})",
            "    set(${_NAME}_NOT_FOUND_MESSAGE"
                .. " \"Missing required ${_NAME} components: ${_missing_str}\")",
            "  endif()",
            "endmacro()",
            "",
        }
        for _, filepath in ipairs(target_files) do
            local fname = path.filename(filepath)
            local comp = fname:gsub("Targets%.cmake$", "")
            table.insert(lines, "include(\"${CMAKE_CURRENT_LIST_DIR}/" .. fname .. "\")")
            table.insert(lines, "set(" .. projectname .. "_" .. comp .. "_FOUND TRUE)")
        end
        table.insert(lines, "")
        table.insert(lines, "check_required_components(\"" .. projectname .. "\")")
        io.writefile(
            path.join(cmake_dir, projectname .. "Config.cmake"),
            table.concat(lines, "\n") .. "\n"
        )
    end)
rule_end()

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
        add_includedirs("include", {public = true})
        add_headerfiles(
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

    -- lock-free primitives, logger, config parser, and math utilities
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
                "miniawarch-comm-ipc",
                "miniawarch-comm-msgs",
                "miniawarch-core"
            )
            add_packages("gtest")
            if name == "test_fbs_pubsub" then
                add_rules("miniawarch.flatbuffers")
                add_files("test/fbs/*.fbs")
            end
            if name:startswith("test_zenoh") then
                add_deps("miniawarch-comm-web")
            end
            add_files(file)
            add_syslinks("pthread", "rt", "m", "dl")
            set_rundir("$(projectdir)")
            add_tests("miniawarch-test", {runargs = {"--gtest_color=yes"}})
    end

namespace_end() -- namespace fosu-awakelion
