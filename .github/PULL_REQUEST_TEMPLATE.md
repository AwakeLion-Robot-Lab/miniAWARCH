## Summary

<!-- Describe what this PR changes and why. Keep PR titles in Conventional Commits format, e.g. `feat(utils): add URDF 1.0 parser`. -->

### Related Issues

<!-- Link related issues, e.g. `Closes #123` or `Refs #456`. -->

## Real-Time & Compatibility Impact

- [ ] No changes to hot-path real-time guarantees (lock-free, zero heap allocation, `noexcept`, 64-byte cache-line isolation)
- [ ] Modifies hot-path concurrency, atomics, or OSAL primitives (`rt-safety` review required)
- [ ] Modifies `/dev/shm` binary layout, magic words, or FlatBuffers schemas (`wire-format` review required; mark PR title with `!:` if breaking)
- [ ] Adds or updates pinned dependencies in `xmake.lua` / `xmake/rules/install_export.lua`

## Verification

<!-- Paste the commands executed and observed results (architecture, compiler version, build modes). -->

- [ ] Release build and tests: `xmake f -m release -y && xmake build -g tests && xmake test -g tests -v`
- [ ] Debug build and tests (`-g -O0`, `EIGEN_RUNTIME_NO_MALLOC`): `xmake f -m debug -y && xmake build -g tests && xmake test -g tests -v`
- [ ] Sanitizers (ASan + UBSan): `xmake f -m debug --policies=build.sanitizer.address,build.sanitizer.undefined -y && xmake build -g tests && xmake test -g tests -v`
- [ ] ThreadSanitizer (required for concurrent/atomic changes) or standalone header compilation under `-std=c++20 -pedantic-errors -Wall -Wextra -Werror`

## Author Checklist

- [ ] PR title follows Conventional Commits (`<type>(<scope>): <subject>`)
- [ ] Modified C/C++ files are formatted with `clang-format` and pass `pre-commit`
- [ ] Unit tests cover new behavior, edge cases, and failure paths
- [ ] Updated bilingual documentation (`docs/design/*.md`, `README.md`, `docs/README.zh_CN.md`, `docs/PRD*.md`) where applicable
- [ ] Updated `[Unreleased]` in `CHANGELOG.md` and `docs/CHANGELOG.zh_CN.md` for user-visible changes
