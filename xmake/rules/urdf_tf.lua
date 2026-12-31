-- Generate compile-time `*_tf_generated.hpp` TF topologies from `.urdf` models using `urdf_tf_gen`
local miniawarch_root = path.directory(path.directory(os.scriptdir()))

package("tinyxml2_host")
    set_kind("binary")
    set_homepage("https://github.com/leethomason/tinyxml2")
    set_description("Host-built tinyxml2 static library for cross-build urdf_tf_gen")
    set_license("zlib")
    add_urls("https://github.com/leethomason/tinyxml2/archive/refs/tags/$(version).tar.gz")
    add_versions("11.0.0", "5556deb5081fb246ee92afae73efd943c889cef0cafea92b0b82422d6a18f289")
    add_deps("cmake")
    on_install(function (package)
        import("package.tools.cmake").install(package, {
            "-DBUILD_TESTING=OFF",
            "-DBUILD_SHARED_LIBS=OFF",
            "-DCMAKE_BUILD_TYPE=Release",
        })
    end)
    on_test(function (package)
        assert(os.isfile(path.join(package:installdir("include"), "tinyxml2.h")))
    end)
package_end()

rule("miniawarch.urdf_tf")
    set_extensions(".urdf")

    on_load(function (target)
        local outdir = path.join(target:autogendir(), "rules", "urdf_tf")
        local header_prefix = target:extraconf("rules", "miniawarch.urdf_tf", "header_prefix")
        local gendest = (header_prefix and #header_prefix > 0)
            and path.join(outdir, header_prefix) or outdir
        local paths = {
            outdir = outdir,
            header_prefix = header_prefix or "",
            gendest = gendest,
        }
        target:data_set("miniawarch.urdf_tf.paths", paths)
        target:data_set("miniawarch.urdf_tf.generate", function (t, opt)
            import("core.project.config")
            import("core.project.depend")
            import("core.project.project")
            import("lib.detect.find_tool")
            import("utils.progress")

            local sourcebatch = t:sourcebatches()["miniawarch.urdf_tf"]
            local sourcefiles = sourcebatch and sourcebatch.sourcefiles or {}
            if #sourcefiles == 0 then
                return {}
            end

            local tinyxml_pkg = project.required_package("tinyxml2_host")
                or t:pkg("tinyxml2")
                or project.required_package("tinyxml2")
            local eigen_pkg = t:pkg("eigen") or project.required_package("eigen")
            local manif_pkg = t:pkg("manif") or project.required_package("manif")
            assert(tinyxml_pkg, "miniawarch.urdf_tf: required tinyxml2 package not found")
            assert(eigen_pkg, "miniawarch.urdf_tf: required eigen package not found")
            assert(manif_pkg, "miniawarch.urdf_tf: required manif package not found")

            local function pkg_incdirs(pkg)
                local dirs = {}
                for _, d in ipairs(table.wrap(pkg:get("sysincludedirs"))) do
                    if os.isdir(d) then table.insert(dirs, d) end
                end
                for _, d in ipairs(table.wrap(pkg:get("includedirs"))) do
                    if os.isdir(d) then table.insert(dirs, d) end
                end
                if #dirs == 0 then
                    local fallback = path.join(pkg:installdir(), "include")
                    if os.isdir(fallback) then table.insert(dirs, fallback) end
                end
                return dirs
            end

            local sys_incs = {}
            for _, pkg in ipairs({tinyxml_pkg, eigen_pkg, manif_pkg}) do
                for _, d in ipairs(pkg_incdirs(pkg)) do
                    table.insert(sys_incs, d)
                end
            end

            local tinyxml_libdirs = table.wrap(tinyxml_pkg:get("linkdirs"))
            if #tinyxml_libdirs == 0 then
                local libdir = path.join(tinyxml_pkg:installdir(), "lib")
                if os.isdir(libdir) then
                    tinyxml_libdirs = {libdir}
                end
            end
            local tinyxml_links = table.wrap(tinyxml_pkg:get("links"))
            if #tinyxml_links == 0 then
                tinyxml_links = {"tinyxml2"}
            end

            os.mkdir(paths.outdir)
            os.mkdir(paths.gendest)

            local inc_root = path.join(miniawarch_root, "include")
            local tool_src = path.join(miniawarch_root, "tools", "urdf_tf_gen.cpp")
            local tool_deps = {
                tool_src,
                path.join(inc_root, "miniawarch", "utils", "urdf_parser.hpp"),
                path.join(inc_root, "miniawarch", "impl", "utils", "urdf_parser_impl.hpp"),
                path.join(inc_root, "miniawarch", "utils", "urdf_tf.hpp"),
                path.join(inc_root, "miniawarch", "impl", "utils", "urdf_tf_impl.hpp"),
            }
            local exe_ext = is_host("windows") and ".exe" or ""
            local tool_bin = path.join(paths.outdir, "urdf_tf_gen" .. exe_ext)
            local prog = opt and opt.progress or 0
            local cross_build = t:is_plat("cross") or (t:plat() ~= os.host()) or (t:arch() ~= os.arch())
            local cxx_prog
            local extra_flags = {}
            if not cross_build then
                cxx_prog = t:tool("cxx")
                if t:policy("build.sanitizer.address") then
                    table.insert(extra_flags, "-fsanitize=address")
                end
                if t:policy("build.sanitizer.undefined") then
                    table.insert(extra_flags, "-fsanitize=undefined")
                end
                if t:policy("build.sanitizer.thread") then
                    table.insert(extra_flags, "-fsanitize=thread")
                end
                local cfg_ldflags = tostring(config.get("ldflags") or "")
                if cfg_ldflags:find("%-%-coverage") then
                    table.insert(extra_flags, "--coverage")
                end
            end
            if not cxx_prog then
                local host_cxx = find_tool("c++") or find_tool("g++") or find_tool("clang++")
                assert(host_cxx, "miniawarch.urdf_tf: host C++ compiler not found")
                cxx_prog = host_cxx.program
            end
            depend.on_changed(function ()
                progress.show(prog, "${color.build.object}building host urdf_tf_gen")
                local args = {
                    "-std=c++20",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-DEIGEN_DONT_PARALLELIZE",
                    "-I", inc_root,
                }
                for _, f in ipairs(extra_flags) do
                    table.insert(args, f)
                end
                for _, d in ipairs(sys_incs) do
                    table.insert(args, "-isystem")
                    table.insert(args, d)
                end
                table.insert(args, tool_src)
                for _, d in ipairs(tinyxml_libdirs) do
                    table.insert(args, "-L" .. d)
                end
                for _, l in ipairs(tinyxml_links) do
                    table.insert(args, "-l" .. l)
                end
                if not is_host("windows") then
                    table.insert(args, "-lpthread")
                end
                table.insert(args, "-o")
                table.insert(args, tool_bin)
                os.vrunv(cxx_prog, args)
            end, {
                files = tool_deps,
                dependfile = tool_bin .. ".d",
                values = {cxx_prog, extra_flags, sys_incs, tinyxml_libdirs, tinyxml_links, tool_bin},
                changed = not os.isfile(tool_bin),
            })

            local rule_ns = t:extraconf("rules", "miniawarch.urdf_tf", "namespace")
            local rule_scalar = t:extraconf("rules", "miniawarch.urdf_tf", "scalar")

            local stem_seen = {}
            local generated_headers = {}
            for _, sourcefile in ipairs(sourcefiles) do
                local stem = path.basename(sourcefile)
                assert(
                    not stem_seen[stem],
                    "miniawarch.urdf_tf: duplicate URDF basename '" .. stem .. ".urdf'"
                )
                stem_seen[stem] = sourcefile

                local gen_hdr = path.join(paths.gendest, stem .. "_tf_generated.hpp")
                local rel_source = path.relative(sourcefile, os.projectdir()):gsub("\\", "/")
                local gen_args = {
                    "--urdf", sourcefile,
                    "--output", gen_hdr,
                }
                if rule_ns and #rule_ns > 0 then
                    table.insert(gen_args, "--namespace")
                    table.insert(gen_args, rule_ns)
                end
                if rule_scalar and #rule_scalar > 0 then
                    table.insert(gen_args, "--scalar")
                    table.insert(gen_args, rule_scalar)
                end

                depend.on_changed(function ()
                    progress.show(prog, "${color.build.object}urdf_tf %s", rel_source)
                    os.vrunv(tool_bin, gen_args)
                end, {
                    files = {tool_bin, sourcefile},
                    dependfile = path.join(paths.outdir, stem .. ".urdf.d"),
                    values = {rel_source, paths.header_prefix, rule_ns or "", rule_scalar or ""},
                    changed = not os.isfile(gen_hdr),
                })
                table.insert(generated_headers, gen_hdr)
            end
            return generated_headers
        end)
        os.mkdir(outdir)
        os.mkdir(gendest)
        target:add("includedirs", outdir, {public = true})
        target:set("policy", "build.fence", true)
    end)

    before_build(function (target, opt)
        target:data("miniawarch.urdf_tf.generate")(target, opt)
    end)

    on_build_files(function (target, sourcebatch, opt)
    end)

    after_install(function (target, opt)
        if not target:extraconf("rules", "miniawarch.urdf_tf", "install_headers") then
            return
        end
        if not target:installdir() then
            return
        end
        local generated = target:data("miniawarch.urdf_tf.generate")(target, opt)
        if #generated == 0 then
            return
        end
        local paths = target:data("miniawarch.urdf_tf.paths")
        local install_inc = (#paths.header_prefix > 0)
            and path.join(target:installdir("include"), paths.header_prefix)
            or target:installdir("include")
        if target:includedir() then
            install_inc = (#paths.header_prefix > 0)
                and path.join(target:includedir(), paths.header_prefix)
                or target:includedir()
        end
        os.mkdir(install_inc)
        for _, hdr in ipairs(generated) do
            assert(os.isfile(hdr), "miniawarch.urdf_tf: missing " .. hdr)
            os.cp(hdr, install_inc)
        end
    end)
rule_end()
