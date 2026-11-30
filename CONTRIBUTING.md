# Contributing

## Branches and pull requests

Use a short branch name that describes the change. For subsystem changes, use
`system/sub-system-fix`, replacing the parts with the affected system,
subsystem, and fix. Examples: `autonomy/navigator-fix` and
`simulation/gazebo-fix`. For changes without a clear subsystem, use a concise
name such as `issue-6-qgc`. Pull request titles should describe the change in
the same way. Do not include the name of an assistant, tool, or automation
system in branch names or pull request titles.

## Before committing

Run `./stack lint` and `./stack format` before every commit. `./stack lint`
requires the simulator container to be running and the workspace to have been
built first.
