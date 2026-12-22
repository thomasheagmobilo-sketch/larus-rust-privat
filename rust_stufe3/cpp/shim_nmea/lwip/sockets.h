#pragma once
#include "Arduino.h"
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#ifndef TCP_KEEPIDLE
#define TCP_KEEPIDLE 0x100
#endif
ssize_t sim_send (int fd, const void *buf, size_t len, int flags);
int sim_setsockopt (int fd, int level, int opt, const void *v, socklen_t l);
#define send sim_send
#define setsockopt sim_setsockopt
