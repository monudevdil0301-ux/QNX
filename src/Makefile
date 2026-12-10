# Makefile for NeuroSurg-RT
# Supports QNX SDP 8.0 cross-compilation (qcc) and host POSIX / MinGW (gcc)

TARGET = neurosurg_rt
SRCS = main.c resmgr_actuator.c rt_controller.c ai_sentinel.c chaos_injector.c \
       rcm_kinematics.c safety_filters.c cia402.c state_table.c ipc_server.c hal_robot.c
OBJS = $(SRCS:.c=.o)

ifeq ($(shell which qcc 2>/dev/null),)
    CC = gcc
    CFLAGS = -Wall -Wextra -O2 -pthread -std=gnu11 -lm
    ifeq ($(OS),Windows_NT)
        LDFLAGS = -pthread -lm -lws2_32
    else
        LDFLAGS = -pthread -lm
    endif
else
    CC = qcc
    CFLAGS = -Vgcc_ntox86_64 -Wall -O2
    LDFLAGS = -Vgcc_ntox86_64 -lsocket
endif

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(OBJS) -o $(TARGET) $(LDFLAGS)

%.o: %.c common.h rcm_kinematics.h safety_filters.h cia402.h state_table.h ipc_server.h hal_robot.h
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET) neurosurg_rt.exe

.PHONY: all clean
