#pragma once
#include "Arduino.h"
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
ssize_t sim_send (int fd, const void *buf, size_t len, int flags);
ssize_t sim_recv (int fd, void *buf, size_t len, int flags);
#define send sim_send
#define recv sim_recv
