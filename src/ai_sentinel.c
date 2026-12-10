/**
 * @file ai_sentinel.c
 * @brief Modular AI Perception Supervisor Interface (Isolated Worker Process).
 * Spawns and monitors the external AI perception worker process, parses real
 * timestamped JSON detections over pipe IPC, and detects process crash/staleness.
 * Never fabricates camera detections; remains decoupled from core safety supervisor.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include "common.h"

extern system_telemetry_t g_telemetry;
extern volatile bool g_system_running;

#ifdef _WIN32
#include <windows.h>
static HANDLE g_ai_proc_handle = NULL;
static HANDLE g_ai_stdout_rd   = NULL;
static HANDLE g_ai_stdin_wr    = NULL;
static DWORD  g_ai_pid         = 0;
#else
#include <sys/types.h>
#include <sys/wait.h>
#include <signal.h>
#include <fcntl.h>
static pid_t g_ai_pid       = -1;
static int   g_ai_stdout_rd = -1;
static int   g_ai_stdin_wr  = -1;
#endif

static volatile bool g_allow_respawn = true;

static bool parse_json_bool(const char *json, const char *key, bool def_val) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(json, pat);
    if (!p) return def_val;
    p += strlen(pat);
    while (*p == ' ') p++;
    if (strncmp(p, "true", 4) == 0) return true;
    if (strncmp(p, "false", 5) == 0) return false;
    return def_val;
}

static double parse_json_double(const char *json, const char *key, double def_val) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(json, pat);
    if (!p) return def_val;
    p += strlen(pat);
    return strtod(p, NULL);
}

static void parse_json_string(const char *json, const char *key, char *out, size_t out_len) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(json, pat);
    if (!p) return;
    p = strchr(p + strlen(pat), '"');
    if (!p) return;
    p++;
    const char *end = strchr(p, '"');
    if (!end) return;
    size_t len = (size_t)(end - p);
    if (len >= out_len) len = out_len - 1;
    memcpy(out, p, len);
    out[len] = '\0';
}

bool ai_spawn_worker(void) {
#ifdef _WIN32
    if (g_ai_proc_handle != NULL) {
        DWORD code = 0;
        if (GetExitCodeProcess(g_ai_proc_handle, &code) && code == STILL_ACTIVE) {
            return true; /* Already running */
        }
        CloseHandle(g_ai_proc_handle);
        g_ai_proc_handle = NULL;
    }
    if (g_ai_stdout_rd) { CloseHandle(g_ai_stdout_rd); g_ai_stdout_rd = NULL; }
    if (g_ai_stdin_wr)  { CloseHandle(g_ai_stdin_wr);  g_ai_stdin_wr  = NULL; }

    SECURITY_ATTRIBUTES sa = { sizeof(SECURITY_ATTRIBUTES), NULL, TRUE };
    HANDLE out_rd = NULL, out_wr = NULL, in_rd = NULL, in_wr = NULL;
    if (!CreatePipe(&out_rd, &out_wr, &sa, 0) || !CreatePipe(&in_rd, &in_wr, &sa, 0)) {
        return false;
    }
    SetHandleInformation(out_rd, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(in_wr, HANDLE_FLAG_INHERIT, 0);

    STARTUPINFOA si;
    PROCESS_INFORMATION pi;
    memset(&si, 0, sizeof(si));
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = out_wr;
    si.hStdError  = out_wr;
    si.hStdInput  = in_rd;

    /* Try relative path from repo root or src/ */
    char cmd_line[] = "py scripts/ai_vision_worker.py";
    BOOL ok = CreateProcessA(NULL, cmd_line, NULL, NULL, TRUE, CREATE_NO_WINDOW, NULL, NULL, &si, &pi);
    if (!ok) {
        char cmd_line_alt[] = "py ../scripts/ai_vision_worker.py";
        ok = CreateProcessA(NULL, cmd_line_alt, NULL, NULL, TRUE, CREATE_NO_WINDOW, NULL, NULL, &si, &pi);
    }

    CloseHandle(out_wr);
    CloseHandle(in_rd);

    if (!ok) {
        CloseHandle(out_rd);
        CloseHandle(in_wr);
        g_telemetry.ai.worker_alive = false;
        g_telemetry.ai.worker_pid = 0;
        snprintf(g_telemetry.ai.source_label, sizeof(g_telemetry.ai.source_label), "WORKER_SPAWN_FAILED");
        return false;
    }

    CloseHandle(pi.hThread);
    g_ai_proc_handle = pi.hProcess;
    g_ai_pid = pi.dwProcessId;
    g_ai_stdout_rd = out_rd;
    g_ai_stdin_wr  = in_wr;

    g_telemetry.ai.worker_alive = true;
    g_telemetry.ai.worker_pid = (int)g_ai_pid;
    g_telemetry.ai.heartbeat_age_ms = 0;
    return true;
#else
    if (g_ai_pid > 0) return true;
    int out_p[2], in_p[2];
    if (pipe(out_p) != 0 || pipe(in_p) != 0) return false;

    pid_t pid = fork();
    if (pid == 0) {
        dup2(out_p[1], STDOUT_FILENO);
        dup2(in_p[0], STDIN_FILENO);
        close(out_p[0]); close(out_p[1]);
        close(in_p[0]);  close(in_p[1]);
        execlp("python3", "python3", "scripts/ai_vision_worker.py", NULL);
        execlp("python3", "python3", "../scripts/ai_vision_worker.py", NULL);
        _exit(127);
    }
    close(out_p[1]);
    close(in_p[0]);
    if (pid < 0) {
        close(out_p[0]); close(in_p[1]);
        return false;
    }
    g_ai_pid = pid;
    g_ai_stdout_rd = out_p[0];
    g_ai_stdin_wr = in_p[1];
    g_telemetry.ai.worker_alive = true;
    g_telemetry.ai.worker_pid = (int)g_ai_pid;
    return true;
#endif
}

bool ai_kill_worker(void) {
    g_allow_respawn = false;
#ifdef _WIN32
    if (g_ai_proc_handle != NULL) {
        TerminateProcess(g_ai_proc_handle, 137);
        WaitForSingleObject(g_ai_proc_handle, 500);
        CloseHandle(g_ai_proc_handle);
        g_ai_proc_handle = NULL;
    }
    if (g_ai_stdout_rd) { CloseHandle(g_ai_stdout_rd); g_ai_stdout_rd = NULL; }
    if (g_ai_stdin_wr)  { CloseHandle(g_ai_stdin_wr);  g_ai_stdin_wr  = NULL; }
    g_ai_pid = 0;
#else
    if (g_ai_pid > 0) {
        kill(g_ai_pid, SIGKILL);
        waitpid(g_ai_pid, NULL, 0);
        g_ai_pid = -1;
    }
    if (g_ai_stdout_rd >= 0) { close(g_ai_stdout_rd); g_ai_stdout_rd = -1; }
    if (g_ai_stdin_wr >= 0)  { close(g_ai_stdin_wr);  g_ai_stdin_wr  = -1; }
#endif
    g_telemetry.ai.worker_alive = false;
    g_telemetry.ai.worker_pid = 0;
    g_telemetry.ai.object_detected = false;
    g_telemetry.ai.confidence = 0.0;
    snprintf(g_telemetry.ai.source_label, sizeof(g_telemetry.ai.source_label), "WORKER_TERMINATED");
    return true;
}

bool ai_recover_worker(void) {
    g_allow_respawn = true;
    return ai_spawn_worker();
}

bool ai_set_test_frame(const char *frame_key) {
    if (!frame_key) return false;
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "FRAME %s\n", frame_key);
#ifdef _WIN32
    if (!g_ai_stdin_wr) return false;
    DWORD written = 0;
    return WriteFile(g_ai_stdin_wr, cmd, (DWORD)strlen(cmd), &written, NULL) != 0;
#else
    if (g_ai_stdin_wr < 0) return false;
    return write(g_ai_stdin_wr, cmd, strlen(cmd)) > 0;
#endif
}

static void process_ai_json_line(const char *line) {
    if (!line || line[0] != '{') return;
    g_telemetry.ai.last_frame_ts_ns = neurosurg_monotonic_ns();
    g_telemetry.ai.heartbeat_age_ms = 0;
    g_telemetry.ai.frames_processed++;
    g_telemetry.ai.object_detected = parse_json_bool(line, "object_detected", false);
    g_telemetry.ai.confidence = parse_json_double(line, "confidence", 0.0);
    g_telemetry.ai.detected_x_mm = parse_json_double(line, "x_mm", 0.0);
    g_telemetry.ai.detected_y_mm = parse_json_double(line, "y_mm", 0.0);
    g_telemetry.ai.detected_z_mm = parse_json_double(line, "z_mm", 120.0);
    g_telemetry.ai.obstacle_distance_mm = parse_json_double(line, "obstacle_distance_mm", 999.0);
    g_telemetry.ai.restricted_zone_intrusion = parse_json_bool(line, "restricted_zone_intrusion", false);
    parse_json_string(line, "source_label", g_telemetry.ai.source_label, sizeof(g_telemetry.ai.source_label));
    parse_json_string(line, "hazard_event", g_telemetry.ai.last_hazard_event, sizeof(g_telemetry.ai.last_hazard_event));
}

void* ai_sentinel_thread(void* arg) {
    (void)arg;
    snprintf(g_telemetry.ai.source_label, sizeof(g_telemetry.ai.source_label), "INITIALIZING");
    ai_spawn_worker();

    char line_buf[1024];
    size_t line_len = 0;

    while (g_system_running) {
#ifdef _WIN32
        if (g_ai_proc_handle != NULL && g_ai_stdout_rd != NULL) {
            DWORD avail = 0;
            if (PeekNamedPipe(g_ai_stdout_rd, NULL, 0, NULL, &avail, NULL) && avail > 0) {
                char chunk[512];
                DWORD to_read = (avail < sizeof(chunk) - 1) ? avail : (DWORD)(sizeof(chunk) - 1);
                DWORD nread = 0;
                if (ReadFile(g_ai_stdout_rd, chunk, to_read, &nread, NULL) && nread > 0) {
                    for (DWORD i = 0; i < nread; i++) {
                        if (chunk[i] == '\n') {
                            line_buf[line_len] = '\0';
                            process_ai_json_line(line_buf);
                            line_len = 0;
                        } else if (line_len < sizeof(line_buf) - 1) {
                            line_buf[line_len++] = chunk[i];
                        }
                    }
                }
            } else {
                DWORD exit_code = 0;
                if (GetExitCodeProcess(g_ai_proc_handle, &exit_code) && exit_code != STILL_ACTIVE) {
                    g_telemetry.ai.worker_alive = false;
                    g_telemetry.ai.worker_pid = 0;
                    snprintf(g_telemetry.ai.source_label, sizeof(g_telemetry.ai.source_label), "WORKER_CRASHED");
                }
            }
        }
#else
        if (g_ai_stdout_rd >= 0) {
            char chunk[512];
            int flags = fcntl(g_ai_stdout_rd, F_GETFL, 0);
            fcntl(g_ai_stdout_rd, F_SETFL, flags | O_NONBLOCK);
            ssize_t nread = read(g_ai_stdout_rd, chunk, sizeof(chunk) - 1);
            if (nread > 0) {
                for (ssize_t i = 0; i < nread; i++) {
                    if (chunk[i] == '\n') {
                        line_buf[line_len] = '\0';
                        process_ai_json_line(line_buf);
                        line_len = 0;
                    } else if (line_len < sizeof(line_buf) - 1) {
                        line_buf[line_len++] = chunk[i];
                    }
                }
            }
        }
#endif
        if (g_telemetry.ai.last_frame_ts_ns > 0) {
            uint64_t now = neurosurg_monotonic_ns();
            if (now > g_telemetry.ai.last_frame_ts_ns) {
                g_telemetry.ai.heartbeat_age_ms = (uint32_t)((now - g_telemetry.ai.last_frame_ts_ns) / 1000000ULL);
            }
        }
        usleep(20000); /* 50 Hz non-blocking pipe poll */
    }

    ai_kill_worker();
    return NULL;
}
