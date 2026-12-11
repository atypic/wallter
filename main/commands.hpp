#pragma once

namespace wallter {

// Keep numeric values stable to preserve behavior.
enum Command {
    CMD_STOP = 0,
    CMD_EXTEND = 1,
    CMD_RETRACT = 2,
    CMD_HOME = 3,
    // Manual drive from the app: all motors get the same command, encoders ignored.
    CMD_JOG_OUT = 4,
    CMD_JOG_IN = 5,
};

} // namespace wallter
