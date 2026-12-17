# Contributing to Embodive

Keep the root short enough to see the README without scrolling through source files. Put each change next to the code, data or documentation it belongs to.

| Change | Location |
| :--- | :--- |
| Agent interface, local control and commands | [embodive/](../embodive/) |
| Simulator or model experiment | A named directory under [experiments/](../experiments/) |
| Tests | [tests/](../tests/), using `test_*.py` |
| Verification and reporting | [tools/](../tools/), with renderers in [tools/media/](../tools/media/) |
| Reviewed results, videos and documentation | [evidence/](../evidence/), [media/](../media/) and [docs/](./) |

## Before a change

Use a separate lab workspace for simulator installations, weights, raw traces and scratch runs. Keep credentials out of the checkout. Select the smallest evidence set needed to reproduce a claim. Record failures, the observation source, action budget, simulator version and timing boundaries.

Some original scripts are bound to published hashes. For a changed controller, create a new versioned experiment and keep its records separate. Preserve earlier scripts and manifests so existing results stay verifiable. See the [experiment map](../experiments/README.md).

## Before publishing

1. Check `git status --short` and review the staged files. Keep changes to the framework, experiments and results in separate commits when they are independent.
2. Keep [English](../README.md) and [简体中文](../README.zh-CN.md) commands and headline results in sync. Link detailed results to the relevant experiment.
3. Run the following commands in a clean checkout with [verification dependencies](../requirements-verify.txt) installed.

```sh
python -m unittest discover -q
python -m embodive verify
python -m embodive timing
git diff --cached --check
```

The [layout tests](../tests/test_layout.py) check the root, local documentation links, command entry points and simulator workspace export. For video changes, decode the full file and review the first frame, key events and final state.

[GitHub Actions](../.github/workflows/verify.yml) runs the portable checks on pushes and pull requests to `main`. The job has read-only repository access. It runs without a simulator or a cloud account. Review any failing check before publishing results.
