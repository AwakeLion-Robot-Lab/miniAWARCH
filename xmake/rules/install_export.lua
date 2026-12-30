-- Export CMake targets (component-scoped with upstream find_dependency) and pkg-config files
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

        local pkg_cmake_map = {
            eigen = {
                find_args = "Eigen3 CONFIG",
                link = "Eigen3::Eigen",
            },
            manif = {
                find_args = "manif CONFIG",
                link = "MANIF::manif",
            },
            rapidyaml = {
                find_args = "ryml CONFIG",
                link = "ryml::ryml",
            },
            tinyxml2 = {
                find_args = "tinyxml2 CONFIG",
                link = "tinyxml2::tinyxml2",
            },
            flatbuffers = {
                find_args = "flatbuffers CONFIG",
                link = "$<IF:$<TARGET_EXISTS:flatbuffers::flatbuffers>,flatbuffers::flatbuffers,flatbuffers::flatbuffers_shared>",
            },
            ["zenoh-pico"] = {
                find_args = "zenohpico CONFIG",
                link = "zenohpico::lib",
            },
        }

        installdir = path.normalize(installdir)
        local libdir = path.normalize(target:libdir())
        local libsubdir = path.relative(libdir, installdir)
        local export_opt = table.join(opt or {}, {libdir = libsubdir})
        cmake_importfiles(target, export_opt)
        pkgconfig_importfiles(target, export_opt)

        local projectname = project.name() or target:name()
        local cmake_dir = path.join(libdir, "cmake", projectname)
        local rel_prefix = path.relative(installdir, cmake_dir):gsub("\\", "/")
        local target_name = target:name()

        -- Collect direct internal library dependencies
        local direct_dep_names = {}
        local direct_dep_seen = {}
        for _, depname in ipairs(table.wrap(target:get("deps"))) do
            local dep = target:dep(depname)
            if dep and dep:is_library() and not direct_dep_seen[dep:name()] then
                direct_dep_seen[dep:name()] = true
                table.insert(direct_dep_names, dep:name())
            end
        end
        table.sort(direct_dep_names)

        -- Collect direct upstream CMake package dependencies declared on this target
        local direct_pkgs = {}
        local direct_pkg_seen = {}
        for _, raw_name in ipairs(table.wrap(target:get("packages"))) do
            local clean_name = raw_name:gsub("^[^:]+::", "")
            local info = pkg_cmake_map[clean_name]
            if info and not direct_pkg_seen[clean_name] then
                direct_pkg_seen[clean_name] = true
                table.insert(direct_pkgs, {name = clean_name, info = info})
            end
        end
        table.sort(direct_pkgs, function (a, b) return a.name < b.name end)

        -- Patch <target>Targets.cmake with relocatable prefix, C++20, defines, and link deps
        local target_cmake = path.join(cmake_dir, target_name .. "Targets.cmake")
        if os.isfile(target_cmake) then
            local content = io.readfile(target_cmake):gsub("\r\n", "\n")
            local old_prefix_block = table.concat({
                "get_filename_component(_IMPORT_PREFIX \"${CMAKE_CURRENT_LIST_FILE}\" PATH)",
                "get_filename_component(_IMPORT_PREFIX \"${_IMPORT_PREFIX}\" PATH)",
                "get_filename_component(_IMPORT_PREFIX \"${_IMPORT_PREFIX}\" PATH)",
                "get_filename_component(_IMPORT_PREFIX \"${_IMPORT_PREFIX}\" PATH)",
            }, "\n")
            local ppos = content:find(old_prefix_block, 1, true)
            assert(
                ppos,
                "miniawarch.install_export: expected _IMPORT_PREFIX anchor missing in "
                    .. target_cmake
            )
            local new_prefix = "get_filename_component("
                .. "_IMPORT_PREFIX \"${CMAKE_CURRENT_LIST_DIR}/"
                .. rel_prefix .. "\" ABSOLUTE)"
            content = content:sub(1, ppos - 1)
                .. new_prefix
                .. content:sub(ppos + #old_prefix_block)

            local link_items = {}
            for _, dep_name in ipairs(direct_dep_names) do
                table.insert(link_items, projectname .. "::" .. dep_name)
            end
            if target_name == "miniawarch-al" then
                table.insert(link_items, "Threads::Threads")
                table.insert(link_items, "$<$<PLATFORM_ID:Linux>:rt>")
            end
            for _, item in ipairs(direct_pkgs) do
                table.insert(link_items, item.info.link)
            end

            local extra = {
                "",
                "set_property(TARGET " .. projectname .. "::" .. target_name
                    .. " APPEND PROPERTY INTERFACE_COMPILE_FEATURES cxx_std_20)",
            }

            local export_defs = {}
            local def_seen = {}
            for _, def in ipairs(table.wrap(target:get("defines"))) do
                if def ~= "EIGEN_RUNTIME_NO_MALLOC" and not def_seen[def] then
                    def_seen[def] = true
                    table.insert(export_defs, def)
                end
            end
            if def_seen["EIGEN_DONT_PARALLELIZE"] then
                table.insert(export_defs, "$<$<CONFIG:Debug>:EIGEN_RUNTIME_NO_MALLOC>")
            end
            if #export_defs > 0 then
                table.insert(
                    extra,
                    "set_property(TARGET " .. projectname .. "::" .. target_name
                        .. " APPEND PROPERTY INTERFACE_COMPILE_DEFINITIONS \""
                        .. table.concat(export_defs, ";") .. "\")"
                )
            end

            if #link_items > 0 then
                table.insert(
                    extra,
                    "set_property(TARGET " .. projectname .. "::" .. target_name
                        .. " APPEND PROPERTY INTERFACE_LINK_LIBRARIES \""
                        .. table.concat(link_items, ";") .. "\")"
                )
            end

            local marker = "# Cleanup temporary variables."
            local pos = content:find(marker, 1, true)
            assert(
                pos,
                "miniawarch.install_export: expected cleanup anchor missing in " .. target_cmake
            )
            content = content:sub(1, pos - 1)
                .. table.concat(extra, "\n") .. "\n\n"
                .. content:sub(pos)
            io.writefile(target_cmake, content)
        end

        local pc_dir = path.join(libdir, "pkgconfig")
        local pc_file = path.join(pc_dir, target_name .. ".pc")
        if os.isfile(pc_file) then
            local pc_rel_prefix = path.relative(installdir, pc_dir):gsub("\\", "/")
            local version = target:get("version") or project.version() or "0.0.1"
            local cflags = {"-I${includedir}", "-std=c++20"}
            if target_name == "miniawarch-comm-web" then
                table.insert(cflags, "-DZENOH_LINUX")
            end
            local def_seen_pc = {}
            for _, def in ipairs(table.wrap(target:get("defines"))) do
                if def ~= "EIGEN_RUNTIME_NO_MALLOC" and not def_seen_pc[def] then
                    def_seen_pc[def] = true
                    table.insert(cflags, "-D" .. def)
                end
            end
            local libs = {"-L${libdir}"}
            if target_name == "miniawarch-al" then
                table.insert(libs, "-lpthread")
                table.insert(libs, "-lrt")
            end
            local pc_lines = {
                "prefix=${pcfiledir}/" .. pc_rel_prefix,
                "exec_prefix=${prefix}",
                "libdir=${exec_prefix}/" .. libsubdir:gsub("\\", "/"),
                "includedir=${prefix}/include",
                "",
                "Name: " .. target_name,
                "Description: " .. projectname .. " " .. target_name .. " component",
                "Version: " .. version,
            }
            if #direct_dep_names > 0 then
                table.insert(pc_lines, "Requires: " .. table.concat(direct_dep_names, " "))
            end
            table.insert(pc_lines, "Libs: " .. table.concat(libs, " "))
            table.insert(pc_lines, "Cflags: " .. table.concat(cflags, " "))
            io.writefile(pc_file, table.concat(pc_lines, "\n") .. "\n")
        end

        -- Write component descriptor resolving transitive internal components & upstream deps
        local comp_lines = {
            "if(" .. projectname .. "_" .. target_name .. "_FOUND)",
            "  return()",
            "endif()",
            "",
            "include(CMakeFindDependencyMacro)",
        }
        for _, dep_name in ipairs(direct_dep_names) do
            table.insert(
                comp_lines,
                "include(\"${CMAKE_CURRENT_LIST_DIR}/" .. dep_name .. "Component.cmake\")"
            )
        end
        if target_name == "miniawarch-al" then
            table.insert(comp_lines, "find_dependency(Threads)")
        end
        for _, item in ipairs(direct_pkgs) do
            table.insert(comp_lines, "find_dependency(" .. item.info.find_args .. ")")
        end
        table.insert(
            comp_lines,
            "include(\"${CMAKE_CURRENT_LIST_DIR}/" .. target_name .. "Targets.cmake\")"
        )
        table.insert(comp_lines, "set(" .. projectname .. "_" .. target_name .. "_FOUND TRUE)")
        io.writefile(
            path.join(cmake_dir, target_name .. "Component.cmake"),
            table.concat(comp_lines, "\n") .. "\n"
        )

        -- Write ConfigVersion.cmake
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

        -- Write component-aware <Project>Config.cmake aggregating installed components
        local comp_files = os.files(path.join(cmake_dir, "*Component.cmake"))
        table.sort(comp_files)
        local installed_comps = {}
        for _, filepath in ipairs(comp_files) do
            local fname = path.filename(filepath)
            table.insert(installed_comps, (fname:gsub("Component%.cmake$", "")))
        end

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
            "set(_" .. projectname .. "_installed_components "
                .. table.concat(installed_comps, " ") .. ")",
            "if(" .. projectname .. "_FIND_COMPONENTS)",
            "  set(_" .. projectname .. "_requested_components ${"
                .. projectname .. "_FIND_COMPONENTS})",
            "else()",
            "  set(_" .. projectname .. "_requested_components ${_"
                .. projectname .. "_installed_components})",
            "endif()",
            "",
            "foreach(_comp ${_" .. projectname .. "_requested_components})",
            "  if(EXISTS \"${CMAKE_CURRENT_LIST_DIR}/${_comp}Component.cmake\")",
            "    include(\"${CMAKE_CURRENT_LIST_DIR}/${_comp}Component.cmake\")",
            "  endif()",
            "endforeach()",
            "unset(_comp)",
            "unset(_" .. projectname .. "_requested_components)",
            "unset(_" .. projectname .. "_installed_components)",
            "",
            "check_required_components(\"" .. projectname .. "\")",
        }
        io.writefile(
            path.join(cmake_dir, projectname .. "Config.cmake"),
            table.concat(lines, "\n") .. "\n"
        )
    end)
rule_end()
