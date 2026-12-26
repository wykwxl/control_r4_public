// R5 motor-stop interlock. Fixed system path, independent of the uploaded configuration.
#pragma once
#include <cerrno>
#include <sys/stat.h>

namespace r4 {
inline bool motorStopEntryBlocks(const char* path) noexcept {
    struct stat info{};
    // A dangling link, unreadable path or unexpected filesystem error blocks motion too.
    return ::lstat(path,&info)==0||errno!=ENOENT;
}
inline bool r5MotorStopLatched() noexcept {
    return motorStopEntryBlocks("/var/lib/im6014-r5-motor-stop");
}
} // namespace r4
