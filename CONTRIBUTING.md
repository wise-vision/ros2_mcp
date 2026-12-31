# Contributing to ROS2 MCP

Contributions are welcome: bug reports, fixes, new tools, docs and examples. By participating you agree to our [Code of Conduct](CODE_OF_CONDUCT.md).

## Branches

This project follows the WiseVision release workflow with three kinds of branches.

| Branch | What lives there |
|---|---|
| `dev` | All new work. **Open your pull request against `dev`.** |
| `stabilization/<version>` | A release in preparation, cut from `dev`. Bug fixes, polish and docs only; no new features. |
| `main` | Released code only. |

A release goes like this:

1. `stabilization/<version>` is cut from `dev`.
2. The branch is tested. Fixes go into it by pull request and are brought back to `dev`.
3. When it is stable, it is merged into `main` and the merge is tagged with the version.
4. `main` is merged back into `dev` (the `Sync Main to Dev` workflow does this).

A critical fix for a version that is already released is made on a branch from `main`, merged to `main`, tagged as a point release, and brought back to `dev`.

## Versions

Versions are [calendar versions](https://calver.org/) in the form `YYMM`: `2612` is December 2026. A second release in the same month is `YYMM.N`, for example `2612.1`.

Pushing a version tag publishes the Docker images and creates the GitHub Release; CI refuses tags whose files do not match. Release prep, in order:

1. Set the version in `pyproject.toml` and `server.json` (including its OCI image tag), rename `## Unreleased` in `CHANGELOG.md` to `## <version> (<date>)`, run `uv lock`, and commit.
2. Run `python3 scripts/gen_tool_docs.py` to re-stamp `docs/generated/` and commit.
3. Merge to `main`, then tag and push: `git tag <version> && git push origin <version>`.

## Before you open a pull request

- **Setup and tests:** see [`AGENTS.md`](AGENTS.md). Tests need a sourced ROS 2 environment.
- **CI** runs on pull requests to `dev`, `main` and `stabilization/**`: the test suite on every supported ROS 2 distribution, a Docker build with an end-to-end smoke test, the license-header check and the generated-docs check.
- **Tool descriptions changed?** Regenerate the tool reference with `python3 scripts/gen_tool_docs.py` and commit the result.
- **New source file?** Add the MPL-2.0 header (copy it from a neighbouring file with the current year).
- **Changelog:** add a line under `## Unreleased` in [`CHANGELOG.md`](CHANGELOG.md) for anything a user would notice.
- Keep the diff small and on one topic.

## Questions

Open an [issue](https://github.com/wise-vision/ros2_mcp/issues) or ask on [Discord](https://discord.gg/9aSw6HbUaw).
