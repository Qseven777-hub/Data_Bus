/*
 * MiiVii DO0 1PPS Generator from Linux CLOCK_REALTIME to SYNC_IN_A.
 *
 * Keeps MiiVii R5 30 Hz GMSL camera hardware trigger PWM phase-locked to
 * CLOCK_REALTIME whole seconds without external GPS/1PPS hardware.
 *
 * Protocol notes (verified against /usr/local/bin/sync_auto on APEX AD10):
 *   - sync.cfg sync_type=0 (GPS 1PPS lock) maps to send_sync_type(1):
 *       0xFD 0x05 0x01 0x01 0xF8  (enables R5 SYNC_IN_A 1PPS phase lock + /dev/pps0)
 *   - sync.cfg sync_type=1/2 maps to send_sync_type(2):
 *       0xFD 0x05 0x01 0x02 0xFB  (disables R5 1PPS phase lock)
 *   - On each 1PPS edge, GpsSyncTime2R5 sends a 19-byte flag=0x01 calibration frame:
 *       [0xFE, sys_ns(uint64 LE), shared_tick(uint64 LE), 0x01, xor]
 *
 * Requires physical wiring: DO_0 (5-ch GPIO DB9 Pin 3) -> SYNC_IN_A (Pin 1) + GND.
 * Ensure chrony does NOT consume /dev/pps0 to avoid feedback oscillation.
 */

#define _GNU_SOURCE
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static inline int64_t ts_to_ns(const struct timespec *ts) {
    return (int64_t)ts->tv_sec * 1000000000LL + (int64_t)ts->tv_nsec;
}

static inline struct timespec ns_to_ts(int64_t ns) {
    struct timespec ts;
    ts.tv_sec = (time_t)(ns / 1000000000LL);
    ts.tv_nsec = (long)(ns % 1000000000LL);
    if (ts.tv_nsec < 0) {
        ts.tv_sec -= 1;
        ts.tv_nsec += 1000000000L;
    }
    return ts;
}

static int pwrite_str(int fd, const char *buf, size_t len) {
    ssize_t n = pwrite(fd, buf, len, 0);
    if (n != (ssize_t)len) {
        return -1;
    }
    return 0;
}

static int wait_for_path(const char *path, int timeout_s) {
    for (int i = 0; i < timeout_s * 10 && !g_stop; ++i) {
        if (access(path, R_OK | W_OK) == 0) {
            return 0;
        }
        usleep(100000);
    }
    return access(path, R_OK | W_OK) == 0 ? 0 : -1;
}

static int move_self_to_root_cpu_cgroup(void) {
    const char *candidates[] = {
        "/sys/fs/cgroup/cpu/tasks",
        "/sys/fs/cgroup/cpu/cgroup.procs",
        "/sys/fs/cgroup/cgroup.procs",
    };
    char pid_buf[32];
    int len = snprintf(pid_buf, sizeof(pid_buf), "%ld\n", (long)getpid());
    if (len <= 0) {
        return -1;
    }
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        int fd = open(candidates[i], O_WRONLY);
        if (fd < 0) {
            continue;
        }
        ssize_t n = write(fd, pid_buf, (size_t)len);
        int saved = errno;
        close(fd);
        if (n == len) {
            return 0;
        }
        errno = saved;
    }
    return -1;
}

static void enable_realtime(int rt_prio) {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        fprintf(stderr, "[miivii-do0-1pps] mlockall warning: %s\n", strerror(errno));
    }
    if (rt_prio <= 0) {
        printf("[miivii-do0-1pps] realtime FIFO disabled (--rt-prio=%d)\n", rt_prio);
        return;
    }
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = rt_prio;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
        printf("[miivii-do0-1pps] enabled SCHED_FIFO priority=%d\n", rt_prio);
        return;
    }
    if (errno == EPERM && move_self_to_root_cpu_cgroup() == 0) {
        if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
            printf("[miivii-do0-1pps] moved to root cpu cgroup and enabled SCHED_FIFO priority=%d\n", rt_prio);
            return;
        }
    }
    fprintf(stderr,
            "[miivii-do0-1pps] SCHED_FIFO unavailable (%s), running with normal nice priority\n",
            strerror(errno));
}

static int send_r5_enable_1pps_lock(const char *sync_config_path) {
    /*
     * send_sync_type(1): enables R5 SYNC_IN_A 1PPS hardware phase lock
     * (sync.cfg sync_type=0 -> sync_auto sends 0x01; sync_type=1/2 -> sends 0x02).
     */
    const uint8_t pkt[5] = {0xFD, 0x05, 0x01, 0x01, (uint8_t)(0xFD ^ 0x05 ^ 0x01 ^ 0x01)};
    int fd = open(sync_config_path, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "[miivii-do0-1pps] open %s failed: %s\n", sync_config_path, strerror(errno));
        return -1;
    }
    ssize_t n = write(fd, pkt, sizeof(pkt));
    int saved = errno;
    close(fd);
    if (n != (ssize_t)sizeof(pkt)) {
        fprintf(stderr, "[miivii-do0-1pps] write %s short/failed: %zd (%s)\n",
                sync_config_path, n, strerror(saved));
        return -1;
    }
    printf("[miivii-do0-1pps] sent R5 send_sync_type(1) [enable 1PPS lock] to %s\n", sync_config_path);
    fflush(stdout);
    return 0;
}

static int sample_best_time_pair(int fd_timer, int samples, uint64_t *out_sys_ns, uint64_t *out_tick) {
    if (fd_timer < 0 || !out_sys_ns || !out_tick) {
        return -1;
    }
    int n_samples = samples > 0 ? samples : 8;
    int64_t best_win_ns = -1;
    uint64_t best_sys_ns = 0;
    uint64_t best_tick = 0;

    for (int i = 0; i < n_samples; ++i) {
        uint8_t raw[8] = {0};
        struct timespec t0, t1;
        clock_gettime(CLOCK_REALTIME, &t0);
        /* MiiVii /dev/miivii-sync-timer copies 8 bytes into buffer while returning rc=1; only < 0 is error. */
        ssize_t rc = read(fd_timer, raw, sizeof(raw));
        clock_gettime(CLOCK_REALTIME, &t1);
        if (rc < 0) {
            return -1;
        }
        int64_t ns0 = ts_to_ns(&t0);
        int64_t ns1 = ts_to_ns(&t1);
        int64_t win_ns = ns1 - ns0;
        uint64_t tick = 0;
        memcpy(&tick, raw, sizeof(tick));
        if (best_win_ns < 0 || win_ns < best_win_ns) {
            best_win_ns = win_ns;
            best_sys_ns = (uint64_t)((ns0 + ns1) / 2);
            best_tick = tick;
        }
    }
    if (best_win_ns < 0) {
        return -1;
    }
    *out_sys_ns = best_sys_ns;
    *out_tick = best_tick;
    return 0;
}

static int send_r5_sync_time_flag1(const char *sync_config_path, int fd_timer) {
    uint64_t sys_ns = 0;
    uint64_t shared_tick = 0;
    if (sample_best_time_pair(fd_timer, 8, &sys_ns, &shared_tick) != 0) {
        return -1;
    }
    uint8_t frame[19];
    frame[0] = 0xFE;
    memcpy(&frame[1], &sys_ns, sizeof(sys_ns));
    memcpy(&frame[9], &shared_tick, sizeof(shared_tick));
    frame[17] = 0x01;
    uint8_t chk = 0;
    for (size_t i = 0; i < 18; ++i) {
        chk ^= frame[i];
    }
    frame[18] = chk;

    int fd = open(sync_config_path, O_RDWR);
    if (fd < 0) {
        return -1;
    }
    ssize_t n = write(fd, frame, sizeof(frame));
    close(fd);
    return n == (ssize_t)sizeof(frame) ? 0 : -1;
}

static pid_t find_sync_auto_pid(void) {
    DIR *dir = opendir("/proc");
    if (!dir) {
        return -1;
    }
    pid_t found = -1;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        const char *name = ent->d_name;
        if (!isdigit((unsigned char)name[0])) {
            continue;
        }
        int all_digits = 1;
        for (const char *p = name; *p; ++p) {
            if (!isdigit((unsigned char)*p)) {
                all_digits = 0;
                break;
            }
        }
        if (!all_digits) {
            continue;
        }
        char comm_path[280];
        snprintf(comm_path, sizeof(comm_path), "/proc/%s/comm", name);
        int fd = open(comm_path, O_RDONLY);
        if (fd < 0) {
            continue;
        }
        char buf[64];
        ssize_t n = read(fd, buf, sizeof(buf) - 1);
        close(fd);
        if (n > 0) {
            buf[n] = '\0';
            char *nl = strchr(buf, '\n');
            if (nl) {
                *nl = '\0';
            }
            if (strcmp(buf, "sync_auto") == 0) {
                found = (pid_t)strtol(name, NULL, 10);
                break;
            }
        }
    }
    closedir(dir);
    return found;
}

static void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s [--gpio-value PATH] [--sync-config PATH] [--sync-timer PATH]\n"
            "          [--pulse-ms MS] [--lead-us US] [--spin-us US] [--rt-prio PRIO]\n"
            "          [--sync-auto-delay-s SEC] [--no-r5-lock]\n",
            prog);
}

int main(int argc, char **argv) {
    const char *gpio_value = "/dev/gpio/do0/value";
    const char *sync_config = "/dev/miivii-sync-config";
    const char *sync_timer = "/dev/miivii-sync-timer";
    int pulse_ms = 50;
    int lead_us = 95;
    int spin_us = 300;
    int rt_prio = 80;
    int sync_auto_delay_s = 6;
    int enable_r5_lock = 1;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--gpio-value") == 0 && i + 1 < argc) {
            gpio_value = argv[++i];
        } else if (strcmp(argv[i], "--sync-config") == 0 && i + 1 < argc) {
            sync_config = argv[++i];
        } else if (strcmp(argv[i], "--sync-timer") == 0 && i + 1 < argc) {
            sync_timer = argv[++i];
        } else if (strcmp(argv[i], "--pulse-ms") == 0 && i + 1 < argc) {
            pulse_ms = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--lead-us") == 0 && i + 1 < argc) {
            lead_us = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--spin-us") == 0 && i + 1 < argc) {
            spin_us = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--rt-prio") == 0 && i + 1 < argc) {
            rt_prio = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--sync-auto-delay-s") == 0 && i + 1 < argc) {
            sync_auto_delay_s = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--no-r5-lock") == 0) {
            enable_r5_lock = 0;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            print_usage(argv[0]);
            return 2;
        }
    }

    if (pulse_ms < 10 || pulse_ms > 500) {
        fprintf(stderr, "Invalid --pulse-ms=%d (expected 10..500)\n", pulse_ms);
        return 2;
    }
    if (lead_us < 0 || lead_us > 5000 || spin_us < 0 || spin_us > 5000) {
        fprintf(stderr, "Invalid --lead-us=%d or --spin-us=%d (expected 0..5000)\n", lead_us, spin_us);
        return 2;
    }
    if (sync_auto_delay_s < 0) {
        sync_auto_delay_s = 0;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (wait_for_path(gpio_value, 30) != 0) {
        fprintf(stderr, "[miivii-do0-1pps] timeout waiting for %s\n", gpio_value);
        return 1;
    }

    int fd_gpio = open(gpio_value, O_WRONLY);
    if (fd_gpio < 0) {
        fprintf(stderr, "[miivii-do0-1pps] open %s failed: %s\n", gpio_value, strerror(errno));
        return 1;
    }
    if (pwrite_str(fd_gpio, "0", 1) != 0) {
        fprintf(stderr, "[miivii-do0-1pps] init write 0 to %s failed: %s\n", gpio_value, strerror(errno));
    }

    int fd_timer = -1;
    if (enable_r5_lock) {
        fd_timer = open(sync_timer, O_RDONLY | O_NONBLOCK);
        if (fd_timer < 0) {
            fprintf(stderr, "[miivii-do0-1pps] open %s warning: %s\n", sync_timer, strerror(errno));
        }
    }

    enable_realtime(rt_prio);

    pid_t tracked_sync_auto_pid = -1;
    int initial_lock_done = 0;
    int64_t pending_lock_sec = -1;
    if (enable_r5_lock) {
        tracked_sync_auto_pid = find_sync_auto_pid();
        if (tracked_sync_auto_pid > 0) {
            struct timespec ts_init;
            clock_gettime(CLOCK_REALTIME, &ts_init);
            pending_lock_sec = (int64_t)ts_init.tv_sec + (int64_t)sync_auto_delay_s;
            printf("[miivii-do0-1pps] detected sync_auto pid=%ld, will re-assert 1PPS lock in %ds\n",
                   (long)tracked_sync_auto_pid, sync_auto_delay_s);
        } else {
            printf("[miivii-do0-1pps] sync_auto not running yet, watching for startup\n");
        }
    }

    struct timespec now;
    clock_gettime(CLOCK_REALTIME, &now);
    int64_t next_sec_ns = ((int64_t)now.tv_sec + 1) * 1000000000LL;
    if (now.tv_nsec > 850000000L) {
        next_sec_ns += 1000000000LL;
    }

    printf("[miivii-do0-1pps] started: gpio=%s pulse_ms=%d lead_us=%d spin_us=%d r5_lock=%d first_sec=%lld\n",
           gpio_value, pulse_ms, lead_us, spin_us, enable_r5_lock, (long long)(next_sec_ns / 1000000000LL));
    fflush(stdout);

    uint64_t pulse_count = 0;
    while (!g_stop) {
        int64_t target_ns = next_sec_ns - (int64_t)lead_us * 1000LL;
        int64_t wake_ns = target_ns - (int64_t)spin_us * 1000LL;
        struct timespec wake_ts = ns_to_ts(wake_ns);

        while (clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME, &wake_ts, NULL) == EINTR) {
            if (g_stop) {
                break;
            }
        }
        if (g_stop) {
            break;
        }

        clock_gettime(CLOCK_REALTIME, &now);
        int64_t now_ns = ts_to_ns(&now);
        /* If system clock jumped by >= 0.5s after sleep, resynchronize to next integer second. */
        if (now_ns - target_ns > 500000000LL || target_ns - now_ns > 1500000000LL) {
            next_sec_ns = ((int64_t)now.tv_sec + 1) * 1000000000LL;
            continue;
        }

        while (!g_stop && ts_to_ns(&now) < target_ns) {
            clock_gettime(CLOCK_REALTIME, &now);
        }
        if (g_stop) {
            break;
        }

        if (pwrite_str(fd_gpio, "1", 1) != 0) {
            fprintf(stderr, "[miivii-do0-1pps] pwrite 1 failed: %s\n", strerror(errno));
        }
        clock_gettime(CLOCK_REALTIME, &now);
        int64_t edge_offset_us = (ts_to_ns(&now) - next_sec_ns) / 1000LL;

        /* 5 ms into the 50 ms high pulse, send GpsSyncTime2R5-equivalent flag=0x01 frame. */
        struct timespec sync_ts = ns_to_ts(next_sec_ns + 5000000LL);
        while (clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME, &sync_ts, NULL) == EINTR) {
            if (g_stop) {
                break;
            }
        }
        if (!g_stop && enable_r5_lock) {
            if (fd_timer < 0 && access(sync_timer, R_OK) == 0) {
                fd_timer = open(sync_timer, O_RDONLY | O_NONBLOCK);
            }
            if (fd_timer >= 0 && access(sync_config, R_OK | W_OK) == 0) {
                send_r5_sync_time_flag1(sync_config, fd_timer);
            }
        }

        struct timespec fall_ts = ns_to_ts(next_sec_ns + (int64_t)pulse_ms * 1000000LL);
        while (clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME, &fall_ts, NULL) == EINTR) {
            if (g_stop) {
                break;
            }
        }
        if (pwrite_str(fd_gpio, "0", 1) != 0) {
            fprintf(stderr, "[miivii-do0-1pps] pwrite 0 failed: %s\n", strerror(errno));
        }
        ++pulse_count;

        if (enable_r5_lock) {
            if (!initial_lock_done && pulse_count >= 2 && access(sync_config, R_OK | W_OK) == 0) {
                if (send_r5_enable_1pps_lock(sync_config) == 0) {
                    initial_lock_done = 1;
                }
            }
            pid_t cur_pid = find_sync_auto_pid();
            if (cur_pid > 0 && cur_pid != tracked_sync_auto_pid) {
                tracked_sync_auto_pid = cur_pid;
                pending_lock_sec = (next_sec_ns / 1000000000LL) + (int64_t)sync_auto_delay_s;
                printf("[miivii-do0-1pps] sync_auto pid=%ld active, scheduled 1PPS lock in %ds\n",
                       (long)cur_pid, sync_auto_delay_s);
                fflush(stdout);
            } else if (cur_pid <= 0 && tracked_sync_auto_pid > 0) {
                tracked_sync_auto_pid = -1;
            }
            if (pending_lock_sec > 0 && pulse_count >= 2 &&
                (next_sec_ns / 1000000000LL) >= pending_lock_sec) {
                if (access(sync_config, R_OK | W_OK) == 0) {
                    send_r5_enable_1pps_lock(sync_config);
                }
                pending_lock_sec = -1;
            }
        }

        if (pulse_count == 1 || (pulse_count % 60 == 0)) {
            printf("[miivii-do0-1pps] pulses=%llu sec=%lld post_write_offset=%+lldus\n",
                   (unsigned long long)pulse_count,
                   (long long)(next_sec_ns / 1000000000LL),
                   (long long)edge_offset_us);
            fflush(stdout);
        }

        next_sec_ns += 1000000000LL;
        clock_gettime(CLOCK_REALTIME, &now);
        if (ts_to_ns(&now) > next_sec_ns - 100000000LL) {
            next_sec_ns = ((int64_t)now.tv_sec + 1) * 1000000000LL;
        }
    }

    pwrite_str(fd_gpio, "0", 1);
    close(fd_gpio);
    if (fd_timer >= 0) {
        close(fd_timer);
    }
    printf("[miivii-do0-1pps] stopped cleanly after %llu pulses\n", (unsigned long long)pulse_count);
    return 0;
}
