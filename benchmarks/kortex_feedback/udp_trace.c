#define _GNU_SOURCE
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

/* Collect syscall timing only. Payloads are never stored. */
#define CAPACITY 500000
struct event {
  uint64_t start_ns, end_ns, kernel_arrival_ns;
  int fd, error;
  ssize_t bytes;
  char direction;
};
static struct event events[CAPACITY];
static _Atomic size_t count;
static int enabled;
static int timestamp_fd = -1;
static const char *output;
static ssize_t (*real_sendto)(int, const void *, size_t, int, const struct sockaddr *, socklen_t);
static ssize_t (*real_recvfrom)(int, void *, size_t, int, struct sockaddr *, socklen_t *);
static ssize_t (*real_send)(int, const void *, size_t, int);
static ssize_t (*real_recv)(int, void *, size_t, int);
static ssize_t (*real_recvmsg)(int, struct msghdr *, int);

static uint64_t now_ns(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (uint64_t)t.tv_sec * 1000000000ULL + t.tv_nsec;
}

static int cyclic_socket(int fd, const struct sockaddr *address) {
  if (!enabled) return 0;
  struct sockaddr_storage peer;
  socklen_t length = sizeof(peer);
  if (!address) {
    if (getpeername(fd, (struct sockaddr *)&peer, &length) != 0) return 0;
    address = (const struct sockaddr *)&peer;
  }
  return address->sa_family == AF_INET && ntohs(((const struct sockaddr_in *)address)->sin_port) == 10001;
}

static void record(char direction, int fd, uint64_t start, ssize_t bytes, int error, uint64_t arrival) {
  size_t index = atomic_fetch_add_explicit(&count, 1, memory_order_relaxed);
  if (index < CAPACITY) events[index] = (struct event){start, now_ns(), arrival, fd, error, bytes, direction};
}

__attribute__((constructor)) static void init_trace(void) {
  real_sendto = dlsym(RTLD_NEXT, "sendto");
  real_recvfrom = dlsym(RTLD_NEXT, "recvfrom");
  real_send = dlsym(RTLD_NEXT, "send");
  real_recv = dlsym(RTLD_NEXT, "recv");
  real_recvmsg = dlsym(RTLD_NEXT, "recvmsg");
  output = getenv("KORTEX_UDP_TRACE_FILE");
  enabled = output && (!strcmp(program_invocation_short_name, "mc_kortex") ||
                       !strcmp(program_invocation_short_name, "kinova-feedback-probe"));
}

__attribute__((destructor)) static void finish_trace(void) {
  if (!enabled) return;
  FILE *file = fopen(output, "w");
  if (!file) return;
  fprintf(file, "direction,fd,start_ns,end_ns,bytes,error,kernel_arrival_ns\n");
  size_t n = atomic_load_explicit(&count, memory_order_relaxed);
  for (size_t i = 0; i < n && i < CAPACITY; ++i) {
    const struct event *e = &events[i];
    fprintf(file, "%c,%d,%llu,%llu,%zd,%d,%llu\n", e->direction, e->fd,
            (unsigned long long)e->start_ns, (unsigned long long)e->end_ns, e->bytes, e->error, (unsigned long long)e->kernel_arrival_ns);
  }
  fclose(file);
}

ssize_t sendto(int fd, const void *buf, size_t len, int flags, const struct sockaddr *addr, socklen_t addrlen) {
  int saved = errno;
  int trace = cyclic_socket(fd, addr);
  errno = saved;
  uint64_t start = trace ? now_ns() : 0;
  ssize_t result = real_sendto(fd, buf, len, flags, addr, addrlen);
  saved = errno;
  if (trace) record('S', fd, start, result, result < 0 ? saved : 0, 0);
  errno = saved;
  return result;
}

/* Receive the same datagram and capture its kernel software timestamp. */
static ssize_t timed_receive(int fd, void *buf, size_t len, int flags,
                             struct sockaddr *addr, socklen_t *addrlen, uint64_t *arrival) {
  if (timestamp_fd != fd) {
    int on = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) == 0) timestamp_fd = fd;
  }
  struct iovec iov = {buf, len};
  char control[CMSG_SPACE(sizeof(struct timespec))];
  struct msghdr msg = {0};
  msg.msg_name = addr;
  msg.msg_namelen = addr && addrlen ? *addrlen : 0;
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;
  msg.msg_control = control;
  msg.msg_controllen = sizeof(control);
  ssize_t result = real_recvmsg(fd, &msg, flags);
  int saved = errno;
  if (addr && addrlen) *addrlen = msg.msg_namelen;
  if (result >= 0) {
    for (struct cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
      if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS &&
          c->cmsg_len >= CMSG_LEN(sizeof(struct timespec))) {
        struct timespec kernel, real;
        memcpy(&kernel, CMSG_DATA(c), sizeof(kernel));
        clock_gettime(CLOCK_REALTIME, &real);
        uint64_t mono = now_ns();
        uint64_t age = ((uint64_t)real.tv_sec * 1000000000ULL + real.tv_nsec) -
                       ((uint64_t)kernel.tv_sec * 1000000000ULL + kernel.tv_nsec);
        if (age <= mono) *arrival = mono - age;
        break;
      }
    }
  }
  errno = saved;
  return result;
}

ssize_t recvfrom(int fd, void *buf, size_t len, int flags, struct sockaddr *addr, socklen_t *addrlen) {
  int saved = errno;
  int trace = cyclic_socket(fd, NULL);
  errno = saved;
  uint64_t start = trace ? now_ns() : 0;
  uint64_t arrival = 0;
  ssize_t result = trace ? timed_receive(fd, buf, len, flags, addr, addrlen, &arrival) : real_recvfrom(fd, buf, len, flags, addr, addrlen);
  saved = errno;
  if (trace) record('R', fd, start, result, result < 0 ? saved : 0, arrival);
  errno = saved;
  return result;
}

ssize_t send(int fd, const void *buf, size_t len, int flags) {
  int saved = errno;
  int trace = cyclic_socket(fd, NULL);
  errno = saved;
  uint64_t start = trace ? now_ns() : 0;
  ssize_t result = real_send(fd, buf, len, flags);
  saved = errno;
  if (trace) record('S', fd, start, result, result < 0 ? saved : 0, 0);
  errno = saved;
  return result;
}

ssize_t recv(int fd, void *buf, size_t len, int flags) {
  int saved = errno;
  int trace = cyclic_socket(fd, NULL);
  errno = saved;
  uint64_t start = trace ? now_ns() : 0;
  uint64_t arrival = 0;
  ssize_t result = trace ? timed_receive(fd, buf, len, flags, NULL, NULL, &arrival) : real_recv(fd, buf, len, flags);
  saved = errno;
  if (trace) record('R', fd, start, result, result < 0 ? saved : 0, arrival);
  errno = saved;
  return result;
}
