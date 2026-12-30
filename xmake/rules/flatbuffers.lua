-- Compile `.fbs` schemas with `flatc` and generate paired `*_traits.hpp` from `.bfbs` reflection
local miniawarch_root = path.directory(path.directory(os.scriptdir()))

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

            local fb_lib_pkg = t:pkg("flatbuffers")
                or project.required_package("flatbuffers")
            local fb_tool_pkg = project.required_package("flatbuffers_host")
                or fb_lib_pkg
            assert(fb_tool_pkg, "miniawarch.flatbuffers: required flatbuffers tool package not found")
            assert(fb_lib_pkg, "miniawarch.flatbuffers: required flatbuffers library package not found")

            local fb_bin_dir = path.join(fb_tool_pkg:installdir(), "bin")
            local fb_inc_dir = table.wrap(fb_lib_pkg:get("sysincludedirs"))[1]
                or table.wrap(fb_lib_pkg:get("includedirs"))[1]
                or path.join(fb_lib_pkg:installdir(), "include")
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

            local extra_incs = t:extraconf("rules", "miniawarch.flatbuffers", "includedirs")
            if extra_incs then
                for _, d in ipairs(table.wrap(extra_incs)) do
                    add_inc_dir(d)
                end
            end
            local builtin_inc_dir = path.join(miniawarch_root, "include")
            if os.isdir(builtin_inc_dir) then
                add_inc_dir(builtin_inc_dir)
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
            add_inc_dir(os.projectdir())

            local include_root_flags = {}
            local proj_dir = path.normalize(os.projectdir())
            for _, d in ipairs(inc_dirs) do
                local norm_d = path.normalize(d)
                local rel_d = path.relative(norm_d, proj_dir):gsub("\\", "/")
                if rel_d ~= "." and not rel_d:startswith("..") then
                    table.insert(include_root_flags, "--include-root")
                    table.insert(include_root_flags, rel_d)
                elseif norm_d ~= proj_dir then
                    table.insert(include_root_flags, "--include-root")
                    table.insert(include_root_flags, norm_d:gsub("\\", "/"))
                end
            end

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
                    for _, f in ipairs(os.files(path.join(d, "**.fbs"))) do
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
                        {"--cpp", "--gen-object-api", "--gen-name-strings", "--keep-prefix"},
                        inc_flags,
                        {"-o", paths.gendest, sourcefile}
                    ))
                    os.vrunv(flatc, table.join(
                        {"-b", "--schema", "--bfbs-filenames", os.projectdir()},
                        inc_flags,
                        {"-o", paths.outdir, sourcefile}
                    ))
                    os.vrunv(tool_bin, table.join(
                        {
                            "--bfbs", bfbs_file,
                            "--source", rel_source,
                            "--generated-header", stem .. "_generated.h",
                            "--output", traits_hdr,
                        },
                        include_root_flags
                    ))
                end, {
                    files = dep_inputs,
                    dependfile = path.join(paths.outdir, stem .. ".fbs.d"),
                    values = {flatc, rel_source, paths.header_prefix, inc_flags, include_root_flags},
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
            and path.join(target:installdir("include"), paths.header_prefix)
            or target:installdir("include")
        -- Fall back to target:includedir() when installdir("include") differs from custom --includedir
        if target:includedir() then
            install_inc = (#paths.header_prefix > 0)
                and path.join(target:includedir(), paths.header_prefix)
                or target:includedir()
        end
        os.mkdir(install_inc)
        for _, hdr in ipairs(generated) do
            assert(os.isfile(hdr), "miniawarch.flatbuffers: missing " .. hdr)
            os.cp(hdr, install_inc)
        end
    end)
rule_end()
