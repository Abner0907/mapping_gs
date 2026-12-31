#include "core.h"
#ifdef Q_OS_WIN
#include <io.h>
#include <windows.h>
#else
#include <sys/file.h>
#endif

// Keep the existing lock-file naming and non-blocking semantics. Closing the
// owning QFile releases the OS lock, including when the worker exits early.
bool mg::tryFileLock(QFile &file) {
#ifdef Q_OS_WIN
    const auto handle = _get_osfhandle(file.handle());
    if (handle == -1)
        return false;
    OVERLAPPED offset{};
    return LockFileEx(reinterpret_cast<HANDLE>(handle),
                      LOCKFILE_EXCLUSIVE_LOCK | LOCKFILE_FAIL_IMMEDIATELY, 0, 1, 0, &offset) != 0;
#else
    return flock(file.handle(), LOCK_EX | LOCK_NB) == 0;
#endif
}
