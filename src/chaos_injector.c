/**
 * @file chaos_injector.c
 * @brief Controlled Fault Injection & Separate-Process CPU Stress Suite.
 * Never injects faults that bypass Safety Supervisor protections.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <stdatomic.h>
#include <unistd.h>
#include "common.h"

#ifdef _WIN32
#include <windows.h>
static HANDLE g_stress_proc = NULL;
static DWORD  g_stress_pid  = 0;
#else
#include <sys/types.h>
#include <sys/wait.h>
#include <signal.h>
static pid_t g_stress_pid = -1;
#endif

bool ai_kill_worker(void);
bool ai_recover_worker(void);
bool ai_trigger_worker_crash(void);
bool rt_submit_command_int(int cmd_type, int int_val, const char *str_val);
int  rt_inject_queue_overflow_test(void);

static atomic_bool g_stress_active = false;
static atomic_int  g_stress_pid_atomic = 0;

bool chaos_is_stress_active(int *pid_out) {
#ifdef _WIN32
    if (g_stress_proc != NULL) {
        DWORD code = 0;
        if (GetExitCodeProcess(g_stress_proc, &code) && code == STILL_ACTIVE) {
            if (pid_out) *pid_out = (int)g_stress_pid;
            return true;
        }
        CloseHandle(g_stress_proc);
        g_stress_proc = NULL;
        g_stress_pid = 0;
        atomic_store(&g_stress_active, false);
        atomic_store(&g_stress_pid_atomic, 0);
    }
#else
    if (g_stress_pid > 0) {
        int st = 0;
        if (waitpid(g_stress_pid, &st, WNOHANG) == 0) {
            if (pid_out) *pid_out = (int)g_stress_pid;
            return true;
        }
        g_stress_pid = -1;
        atomic_store(&g_stress_active, false);
        atomic_store(&g_stress_pid_atomic, 0);
    }
#endif
    if (pid_out) *pid_out = 0;
    return false;
}

bool trigger_chaos_cpu_stress(double duration_sec) {
    int cur_pid = 0;
    if (chaos_is_stress_active(&cur_pid)) return true;
    if (duration_sec < 0.5) duration_sec = 0.5;
    if (duration_sec > 30.0) duration_sec = 30.0;

#ifdef _WIN32
    char cmd_line[160];
    snprintf(cmd_line, sizeof(cmd_line), "py scripts/cpu_stress_worker.py %.1f", duration_sec);
    STARTUPINFOA si;
    PROCESS_INFORMATION pi;
    memset(&si, 0, sizeof(si));
    si.cb = sizeof(si);
    BOOL ok = CreateProcessA(NULL, cmd_line, NULL, NULL, FALSE, CREATE_NO_WINDOW, NULL, NULL, &si, &pi);
    if (!ok) {
        snprintf(cmd_line, sizeof(cmd_line), "py ../scripts/cpu_stress_worker.py %.1f", duration_sec);
        ok = CreateProcessA(NULL, cmd_line, NULL, NULL, FALSE, CREATE_NO_WINDOW, NULL, NULL, &si, &pi);
    }
    if (!ok) return false;
    CloseHandle(pi.hThread);
    g_stress_proc = pi.hProcess;
    g_stress_pid = pi.dwProcessId;
    atomic_store(&g_stress_pid_atomic, (int)g_stress_pid);
    atomic_store(&g_stress_active, true);
    return true;
#else
    pid_t pid = fork();
    if (pid == 0) {
        char dur_str[16];
        snprintf(dur_str, sizeof(dur_str), "%.1f", duration_sec);
        execlp("python3", "python3", "scripts/cpu_stress_worker.py", dur_str, NULL);
        execlp("python3", "python3", "../scripts/cpu_stress_worker.py", dur_str, NULL);
        _exit(127);
    }
    if (pid < 0) return false;
    g_stress_pid = pid;
    atomic_store(&g_stress_pid_atomic, (int)pid);
    atomic_store(&g_stress_active, true);
    return true;
#endif
}

void stop_chaos_cpu_stress(void) {
#ifdef _WIN32
    if (g_stress_proc != NULL) {
        TerminateProcess(g_stress_proc, 1);
        WaitForSingleObject(g_stress_proc, 500);
        CloseHandle(g_stress_proc);
        g_stress_proc = NULL;
    }
    g_stress_pid = 0;
#else
    if (g_stress_pid > 0) {
        kill(g_stress_pid, SIGTERM);
        waitpid(g_stress_pid, NULL, 0);
        g_stress_pid = -1;
    }
#endif
    atomic_store(&g_stress_active, false);
    atomic_store(&g_stress_pid_atomic, 0);
}

/* Intentional worker process termination */
void trigger_chaos_terminate_ai_worker(void) {
    ai_kill_worker();
}

/* Spontaneous child-process crash (exit code 139) */
bool trigger_chaos_spontaneous_ai_crash(void) {
    return ai_trigger_worker_crash();
}

bool trigger_chaos_recover(void) {
    stop_chaos_cpu_stress();
    rt_submit_command_int(10 /* CMD_CLEAR_INJECTORS */, 0, NULL);
    return ai_recover_worker();
}

bool trigger_chaos_invalid_telemetry(void) {
    return rt_submit_command_int(11 /* CMD_INJECT_NAN */, 1, NULL);
}

bool trigger_chaos_stale_sensor(void) {
    return rt_submit_command_int(12 /* CMD_INJECT_STALE */, 1, NULL);
}

bool trigger_chaos_comm_timeout(void) {
    return rt_submit_command_int(13 /* CMD_INJECT_COMM_TIMEOUT */, 1, NULL);
}

bool trigger_chaos_watchdog_timeout(void) {
    return rt_submit_command_int(14 /* CMD_INJECT_WATCHDOG */, 1, NULL);
}

bool trigger_chaos_deadline_violation(void) {
    return rt_submit_command_int(15 /* CMD_INJECT_DEADLINE */, 1, NULL);
}

int trigger_chaos_queue_overflow(void) {
    return rt_inject_queue_overflow_test();
}
