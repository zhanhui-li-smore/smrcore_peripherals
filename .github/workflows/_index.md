> DIR: .github/workflows/

- ci.yml: push/PR/manual 构建 Ubuntu 22.04 C++ 读取/SDK bridge、3 个 Python ABI wheel 及双语说明书；标签且全部成功后发布 Release。PR 只读权限，release 单任务写权限。
- release-smoke.yml: 手动验证既有版本制品/SDK。

- docs.yml: 构建 MkDocs 文档，PR 仅构建，main 或指定 Fork 开发分支部署 Pages。

- ci.yml: numpy dependency and Zhonglin Python regression tests.

- ci.yml: includes Python Pico launcher regression tests.

- ci.yml: weekly Monday 01:17 UTC or manual weekly_release; default-branch tag planning and same-run artifact publication, no recursive push dependency.

- ci.yml: stage wheels and archives under dist before upload so merged release artifacts have a flat layout.

- ci.yml: manual job installs texlive-latex-extra for the vendored Eisvogel template.

- ci.yml: release notes generated from shared bilingual guides; commit summaries appended by GitHub.

- Full Git history feeds version notes; successful default-branch builds refresh Pages after automatic tags.
- docs.yml / ci.yml manual job: explicit bilingual version-note generation
  validates retained fragments before site/manual tooling; website job uploads
  version-notes Markdown previews. All outputs share version_history.py.

- codex-release-notes.yml: prepare → read-only Codex → fresh-runner validation/artifacts; optional API key, default branch only.

- Codex API workflow is manual-only; CI excludes automation/release-notes documents-only branch.

- ci.yml: test documentation packaging and publish only curated release text, without generated commit diaries.

- ci.yml: collects all offline Python tests, including single-arm mapping,
  nonfinite input and FDCC/impedance workers; installs Eigen headers for the
  C++ fault-injection harnesses without requiring robot hardware.

- ci.yml: SDK bridge Linux build includes keyboard teleoperation; --help checks built executable loading without input or robot access.

- ci.yml / release-smoke.yml: Linux SDK keyboard builds use libxcb1-dev; reader CI compiles offline input/cleanup tests without a desktop or robot.

- 个人 fork 的 Pages 发布分支可用 `docs/personal-pages-source.txt` 指定完整源码提交 SHA，文档和版本说明从该提交构建。
