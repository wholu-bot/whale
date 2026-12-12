#pragma once

#include <string>

#include "whale/core/Config.h"

namespace whale::core {

// Result of one bounded shell command.
struct BoundedProcessResult {
    // The child was spawned. False means the command never ran (CreateProcess/fork failed).
    bool started = false;
    // The child was still running at the deadline and was killed. `exit_code` is then -1.
    bool timed_out = false;
    // The child's exit code; -1 when it did not start or had to be killed.
    int exit_code = -1;
};

// Runs `command` through the platform shell - `cmd.exe /c` on Windows, `/bin/sh -c` elsewhere - so
// a caller can use the shell's redirection and PATH resolution, and waits at most `timeout_seconds`
// before killing the child.
//
// std::system() blocks with no deadline, which turns a wedged external tool into a permanently
// parked thread: live coding hung on a stuck Roslyn compiler server, and an ffmpeg export or the
// safety auditor can wedge the same way. Callers that can wait forever should use std::system();
// anything that cannot should come through here. A non-finite or non-positive timeout falls back to
// a 600 second budget.
[[nodiscard]] BoundedProcessResult run_shell_command_bounded(const std::string& command,
                                                             f64 timeout_seconds);

} // namespace whale::core
