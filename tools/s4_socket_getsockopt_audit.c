/* Read-only, opt-in Linux socket audit for the actual DDS node processes.
 * Interpose successful bind/SO_RCVBUF calls, then query the SAME descriptor.
 * No socket option, address, message, clock or return value is changed.
 */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static int (*original_bind)(int, const struct sockaddr *, socklen_t);
static int (*original_setsockopt)(int, int, int, const void *, socklen_t);
static pthread_once_t resolve_once = PTHREAD_ONCE_INIT;

static void resolve_originals(void) {
    original_bind = dlsym(RTLD_NEXT, "bind");
    original_setsockopt = dlsym(RTLD_NEXT, "setsockopt");
}

static void record_socket(int fd, const char *event) {
    int saved_errno = errno;
    const char *directory = getenv("EDGENODE_SOCKET_AUDIT_DIRECTORY");
    if (!directory || !*directory) return;
    int domain = 0, type = 0, receive = 0;
    socklen_t size = sizeof(int);
    struct stat info;
    if (getsockopt(fd, SOL_SOCKET, SO_DOMAIN, &domain, &size) ||
        (domain != AF_INET && domain != AF_INET6)) goto done;
    size = sizeof(int);
    if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &size) || type != SOCK_DGRAM) goto done;
    size = sizeof(int);
    if (getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &receive, &size) || fstat(fd, &info)) goto done;
    char path[4096], line[512];
    struct timespec stamp;
    if (clock_gettime(CLOCK_REALTIME, &stamp)) goto done;
    int path_size = snprintf(path, sizeof(path), "%s/%ld.jsonl", directory, (long)getpid());
    if (path_size < 0 || (size_t)path_size >= sizeof(path)) goto done;
    int count = snprintf(line, sizeof(line),
        "{\"pid\":%ld,\"fd\":%d,\"inode\":%llu,\"event\":\"%s\","
        "\"family\":%d,\"type\":%d,\"getsockopt_so_rcvbuf\":%d,"
        "\"utc_sec\":%lld,\"utc_nsec\":%ld}\n",
        (long)getpid(), fd, (unsigned long long)info.st_ino, event,
        domain, type, receive, (long long)stamp.tv_sec, stamp.tv_nsec);
    if (count <= 0 || (size_t)count >= sizeof(line)) goto done;
    int log = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0660);
    if (log >= 0) {
        ssize_t written = write(log, line, (size_t)count);
        (void)written; /* Missing/partial audit rows fail the external verifier. */
        close(log);
    }
done:
    errno = saved_errno;
}

int bind(int fd, const struct sockaddr *address, socklen_t size) {
    pthread_once(&resolve_once, resolve_originals);
    int result = original_bind(fd, address, size);
    if (result == 0) record_socket(fd, "bind");
    return result;
}

int setsockopt(int fd, int level, int option, const void *value, socklen_t size) {
    pthread_once(&resolve_once, resolve_originals);
    int result = original_setsockopt(fd, level, option, value, size);
    if (result == 0 && level == SOL_SOCKET && option == SO_RCVBUF)
        record_socket(fd, "setsockopt_completed");
    return result;
}
