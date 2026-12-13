// newlib-nano references these even when the only stream is snprintf's memory buffer.
#include <errno.h>
#include <sys/types.h>
static int unavailable(void) {
    errno = EBADF;
    return -1;
}
int _close(int fd) {
    (void)fd;
    return unavailable();
}
off_t _lseek(int fd, off_t offset, int whence) {
    (void)fd;
    (void)offset;
    (void)whence;
    return unavailable();
}
ssize_t _read(int fd, void *buf, size_t n) {
    (void)fd;
    (void)buf;
    (void)n;
    return unavailable();
}
ssize_t _write(int fd, const void *buf, size_t n) {
    (void)fd;
    (void)buf;
    (void)n;
    return unavailable();
}
