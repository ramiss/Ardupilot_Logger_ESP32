// Tiny POSIX portability shim: the writer uses plain open/lseek/write/fsync,
// which ESP-IDF's VFS (FATFS on the SD card) and desktop OSes both provide.
#pragma once
#include <errno.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>

#if defined(_WIN32)
#include <direct.h>
#include <io.h>
static inline int lc_fsync(int fd) { return _commit(fd); }
static inline int lc_mkdir(const char* p) { return _mkdir(p); }
#else
#include <unistd.h>
static inline int lc_fsync(int fd) { return fsync(fd); }
static inline int lc_mkdir(const char* p) { return mkdir(p, 0777); }
#endif

#ifndef O_BINARY
#define O_BINARY 0
#endif
