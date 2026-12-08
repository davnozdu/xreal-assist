/*
 * xreal-assistd - Temple-tap & button gesture daemon for xreal-assist on XREAL One Pro.
 *
 * Watches:
 *   1. /dev/shm/xreal_pose (phost 1 kHz temple-tap detector):
 *      - Idle:  3 taps Right -> xreal-assist screen  (DP screenshot + voice)
 *               3 taps Left  -> xreal-assist photo   (IMX681 camera + voice)
 *      - While recording (/tmp/xrealdict.pid alive):
 *               any 2+ taps  -> xreal-assist stop    (confirm & send!)
 *   2. /dev/input/event0 (main button code 373, non-blocking alongside keytrigger.sh):
 *      - Idle:  2 clicks -> xreal-assist screen
 *               3 clicks -> xreal-assist photo
 *               (4 clicks = menu, 6 clicks = reboot in keytrigger.sh — no conflict!)
 *      - While recording:
 *               1 click  -> xreal-assist stop (confirm & send!)
 */
#define _GNU_SOURCE
#define _POSIX_C_SOURCE 200809L
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define ASSIST_BIN  "/usrdata/opt/var/assist/xreal-assist"
#define CAP_BIN     "/usrdata/opt/var/assist/xreal-cap"
#define ASSIST_CONF "/usrdata/opt/var/assist.conf"
#define LAST_IMG    "/tmp/xreal_assist_last.jpg"
#define HIST_JSON   "/tmp/xreal_assist_hist.json"
#define LAST_DIALOG "/tmp/xreal_assist_last_dialog.json"
#define HTTP_PORT   8771
#define POSE_SHM    "/dev/shm/xreal_pose"
#define KEY_DEV     "/dev/input/event0"
#define DICT_CONF   "/usrdata/opt/var/dictation.conf"
#define KEY_MAIN    373 /* 0x175 */
#define HOLD_SEC    0.45 /* matches xreal-kbd long-press threshold */

struct tap_pose_shm {
    volatile uint32_t seq;
    volatile uint32_t valid;
    volatile uint64_t t_ns;
    volatile uint64_t mono_ns;
    volatile float    q[4];
    volatile float    pos[3];
    volatile uint64_t packets;
    volatile uint32_t tap_seq;
    volatile uint32_t tap_count;
    volatile uint32_t tap_side;
    volatile float    tap_peak;
    volatile float    tap_hx;
};

static volatile int g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

/* Read dictation mode from keyboard's /usrdata/opt/var/dictation.conf:
 *   mode=hold   (1, default): hold button >= 0.45s to speak, release to recognize & send
 *   mode=toggle (0):          press to start/stop */
static int dict_hold_mode(void) {
    FILE *f = fopen(DICT_CONF, "r");
    int hold = 1;
    if (!f) return hold;
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, "mode=", 5) == 0) {
            hold = (strncmp(line + 5, "toggle", 6) != 0);
        }
    }
    fclose(f);
    return hold;
}

/* Query unified xrealdict daemon (@xrealdict abstract socket) to see if mic is actively listening. */
static int dict_is_recording(void) {
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return 0;
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    /* abstract socket "\0xrealdict" */
    memcpy(addr.sun_path + 1, "xrealdict", 9);
    socklen_t alen = (socklen_t)(offsetof(struct sockaddr_un, sun_path) + 1 + 9);
    if (connect(fd, (struct sockaddr *)&addr, alen) != 0) { close(fd); return 0; }
    if (write(fd, "status\n", 7) != 7) { close(fd); return 0; }
    char buf[256];
    struct pollfd p = { fd, POLLIN, 0 };
    int rec = 0;
    if (poll(&p, 1, 100) > 0) {
        ssize_t n = read(fd, buf, sizeof(buf) - 1);
        if (n > 0) {
            buf[n] = 0;
            if (strstr(buf, "state=listening") || strstr(buf, "state listening")) rec = 1;
        }
    }
    close(fd);
    return rec;
}

/* Double fork: the assist run is re-parented to init, so the main loop never has to reap with
 * waitpid(-1), which used to steal the xreal-cap child that run_cap_sync() (HTTP thread) waits for. */
static void spawn_assist(const char *arg) {
    pid_t pid = fork();
    if (pid == 0) {
        if (fork() == 0) {
            setsid();
            execl(ASSIST_BIN, "xreal-assist", arg, (char *)NULL);
            _exit(127);
        }
        _exit(0);
    }
    if (pid > 0) while (waitpid(pid, NULL, 0) < 0 && errno == EINTR) {}
}

/* ---------------- Companion HTTP API (port 8771 over USB 169.254.1.1) ---------------- */
static void send_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    while (len > 0) {
        ssize_t w = write(fd, p, len);
        if (w <= 0) break;
        p += w; len -= (size_t)w;
    }
}

static void http_send_resp(int fd, const char *status, const char *ctype, const void *body, size_t blen) {
    char hdr[256];
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
        status, ctype, blen);
    send_all(fd, hdr, (size_t)hlen);
    if (body && blen > 0) send_all(fd, body, blen);
}

static void http_send_file(int fd, const char *path, const char *ctype, const char *fallback) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        if (fallback) http_send_resp(fd, "200 OK", ctype, fallback, strlen(fallback));
        else http_send_resp(fd, "404 Not Found", "text/plain", "Not Found\n", 10);
        return;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz < 0 || sz > 8 * 1024 * 1024) {
        fclose(f);
        http_send_resp(fd, "500 Internal Server Error", "text/plain", "Too large\n", 10);
        return;
    }
    uint8_t *buf = (uint8_t *)malloc((size_t)sz + 1);
    if (!buf) {
        fclose(f);
        http_send_resp(fd, "500 Internal Server Error", "text/plain", "OOM\n", 4);
        return;
    }
    size_t n = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    http_send_resp(fd, "200 OK", ctype, buf, n);
    free(buf);
}

static int run_cap_sync(const char *mode) {
    pid_t pid = fork();
    if (pid == 0) {
        execl(CAP_BIN, "xreal-cap", mode, LAST_IMG, (char *)NULL);
        _exit(127);
    }
    if (pid < 0) return -1;
    int st = 0;
    while (waitpid(pid, &st, 0) < 0) if (errno != EINTR) return -1;
    return (WIFEXITED(st) && WEXITSTATUS(st) == 0) ? 0 : -1;
}

static void handle_http_client(int cfd) {
    char req[8192];
    size_t total = 0;
    struct pollfd p = { cfd, POLLIN, 0 };
    while (total < sizeof(req) - 1 && poll(&p, 1, 1500) > 0) {
        ssize_t n = read(cfd, req + total, sizeof(req) - 1 - total);
        if (n <= 0) break;
        total += (size_t)n;
        req[total] = 0;
        char *hend = strstr(req, "\r\n\r\n");
        if (hend) {
            size_t hlen = (size_t)(hend - req) + 4;
            size_t clen = 0;
            char *cl = strcasestr(req, "Content-Length:");
            if (cl) clen = (size_t)strtoul(cl + 15, NULL, 10);
            if (total >= hlen + clen) break;
        }
    }
    if (total == 0) { close(cfd); return; }

    char method[16] = {0}, path[128] = {0};
    sscanf(req, "%15s %127s", method, path);

    if (strcmp(method, "GET") == 0 && strcmp(path, "/shot.jpg") == 0) {
        http_send_file(cfd, LAST_IMG, "image/jpeg", NULL);
    } else if (strcmp(method, "GET") == 0 && strcmp(path, "/capture/photo") == 0) {
        if (run_cap_sync("photo") == 0) http_send_file(cfd, LAST_IMG, "image/jpeg", NULL);
        else http_send_resp(cfd, "500 Internal Server Error", "text/plain", "capture failed\n", 15);
    } else if (strcmp(method, "GET") == 0 && strcmp(path, "/capture/screen") == 0) {
        if (run_cap_sync("screen") == 0) http_send_file(cfd, LAST_IMG, "image/jpeg", NULL);
        else http_send_resp(cfd, "500 Internal Server Error", "text/plain", "capture failed\n", 15);
    } else if (strcmp(method, "GET") == 0 && strcmp(path, "/dialog.json") == 0) {
        const char *src = (access(HIST_JSON, R_OK) == 0) ? HIST_JSON : LAST_DIALOG;
        http_send_file(cfd, src, "application/json; charset=utf-8", "[]");
    } else if (strcmp(method, "GET") == 0 && strcmp(path, "/config") == 0) {
        http_send_file(cfd, ASSIST_CONF, "text/plain; charset=utf-8", "");
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/config") == 0) {
        char *body = strstr(req, "\r\n\r\n");
        if (body) {
            body += 4;
            size_t blen = total - (size_t)(body - req);
            FILE *f = fopen(ASSIST_CONF, "wb");
            if (f) {
                fwrite(body, 1, blen, f);
                fclose(f);
                chmod(ASSIST_CONF, 0600);
                http_send_resp(cfd, "200 OK", "text/plain", "OK\n", 3);
            } else {
                http_send_resp(cfd, "500 Internal Server Error", "text/plain", "write failed\n", 13);
            }
        } else {
            http_send_resp(cfd, "400 Bad Request", "text/plain", "no body\n", 8);
        }
    } else {
        http_send_resp(cfd, "200 OK", "text/plain", "xreal-assistd ok\n", 17);
    }
    close(cfd);
}

static void *http_server_thread(void *arg) {
    (void)arg;
    int sfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sfd < 0) return NULL;
    int one = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(HTTP_PORT);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(sfd, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(sfd, 4) != 0) {
        close(sfd);
        return NULL;
    }
    fprintf(stderr, "[xreal-assistd] companion HTTP API listening on :%d\n", HTTP_PORT);
    while (!g_stop) {
        struct pollfd pf = { sfd, POLLIN, 0 };
        if (poll(&pf, 1, 500) <= 0) continue;
        int cfd = accept(sfd, NULL, NULL);
        if (cfd >= 0) handle_http_client(cfd);
    }
    close(sfd);
    return NULL;
}

int main(void) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    pthread_t http_th;
    if (pthread_create(&http_th, NULL, http_server_thread, NULL) == 0) {
        pthread_detach(http_th);
    }

    int kfd = open(KEY_DEV, O_RDONLY | O_NONBLOCK);
    struct tap_pose_shm *sh = NULL;
    uint32_t last_tap_seq = 0;
    int tap_inited = 0;

    int clicks = 0;
    double last_click_t = 0.0;
    int btn_down = 0;
    double btn_down_t = 0.0;
    int ptt_active = 0; /* 1 while user is holding button to talk (mode=hold) */

    fprintf(stderr, "[xreal-assistd] started (dictation.conf mode=%s; 3xR/2xClick=screen, 3xL/3xClick=photo, hold=PTT)\n",
            dict_hold_mode() ? "hold" : "toggle");

    while (!g_stop) {
        /* Try opening pose shm if not yet mapped */
        if (!sh) {
            int pfd = open(POSE_SHM, O_RDONLY);
            if (pfd >= 0) {
                void *m = mmap(NULL, 4096, PROT_READ, MAP_SHARED, pfd, 0);
                close(pfd);
                if (m != MAP_FAILED) sh = (struct tap_pose_shm *)m;
            }
        }

        /* 1. Poll temple-tap from /dev/shm/xreal_pose */
        if (sh) {
            uint32_t s1, s2, tseq, cnt, side;
            int tries = 0;
            do {
                s1 = sh->seq; __sync_synchronize();
                tseq = sh->tap_seq;
                cnt  = sh->tap_count;
                side = sh->tap_side;
                __sync_synchronize(); s2 = sh->seq;
            } while ((s1 != s2 || (s1 & 1)) && ++tries < 8);

            if (tries < 8) {
                if (!tap_inited) {
                    last_tap_seq = tseq;
                    tap_inited = 1;
                } else if (tseq != last_tap_seq) {
                    last_tap_seq = tseq;
                    if (dict_is_recording()) {
                        if (cnt >= 2) {
                            fprintf(stderr, "[xreal-assistd] tap %u%c while recording -> confirm/send\n", cnt, (char)side);
                            spawn_assist("stop");
                        }
                    } else if (cnt == 3 && side == 'R') {
                        fprintf(stderr, "[xreal-assistd] 3x Right tap -> screen\n");
                        spawn_assist("screen");
                    } else if (cnt == 3 && side == 'L') {
                        fprintf(stderr, "[xreal-assistd] 3x Left tap -> photo\n");
                        spawn_assist("photo");
                    } else if (cnt == 2 && side == 'R' && access("/tmp/xreal_assist_hist.json", F_OK) == 0) {
                        fprintf(stderr, "[xreal-assistd] 2x Right tap (dialog active) -> followup\n");
                        spawn_assist("followup");
                    } else if (cnt == 2 && side == 'L' && access("/tmp/xreal_assist_hist.json", F_OK) == 0) {
                        fprintf(stderr, "[xreal-assistd] 2x Left tap (dialog active) -> end dialog\n");
                        spawn_assist("end");
                    }
                }
            }
        }

        /* 2. Poll main temple button (40 ms timeout so temple-tap stays responsive) */
        struct pollfd pfd = { kfd, POLLIN, 0 };
        int pr = (kfd >= 0) ? poll(&pfd, 1, 40) : 0;
        if (kfd < 0) {
            struct timespec ts = { 0, 40000000L };
            nanosleep(&ts, NULL);
        }
        double now = now_sec();
        if (pr > 0 && (pfd.revents & POLLIN)) {
            struct input_event ev;
            while (read(kfd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
                if (ev.type == EV_KEY && ev.code == KEY_MAIN) {
                    if (ev.value == 1) {
                        btn_down = 1;
                        btn_down_t = now;
                        if (dict_is_recording()) {
                            fprintf(stderr, "[xreal-assistd] button click while recording -> confirm/send\n");
                            clicks = 0;
                            ptt_active = 0;
                            spawn_assist("stop");
                        } else {
                            if (now - last_click_t <= 0.6) clicks++;
                            else clicks = 1;
                            last_click_t = now;
                        }
                    } else if (ev.value == 0) {
                        btn_down = 0;
                        if (ptt_active) {
                            ptt_active = 0;
                            clicks = 0;
                            fprintf(stderr, "[xreal-assistd] button release (hold mode) -> stop & send\n");
                            spawn_assist("stop");
                        }
                    }
                }
            }
        }

        /* Keyboard-unified hold-to-talk (mode=hold in /usrdata/opt/var/dictation.conf):
         * holding main button >= 0.45s starts voice capture and releasing sends it! */
        if (btn_down && !ptt_active && (now - btn_down_t) >= HOLD_SEC && dict_hold_mode()) {
            if (clicks == 2) {
                ptt_active = 1; clicks = 0;
                fprintf(stderr, "[xreal-assistd] 2x click + hold (PTT) -> screen\n");
                spawn_assist("screen");
            } else if (clicks == 3) {
                ptt_active = 1; clicks = 0;
                fprintf(stderr, "[xreal-assistd] 3x click + hold (PTT) -> photo\n");
                spawn_assist("photo");
            } else if (clicks == 1 && access("/tmp/xreal_assist_hist.json", F_OK) == 0) {
                ptt_active = 1; clicks = 0;
                fprintf(stderr, "[xreal-assistd] hold (PTT, dialog active) -> followup\n");
                spawn_assist("followup");
            }
        }

        /* Settle short button click series after 0.75s (matches keytrigger.sh so 4/6 clicks are ignored) */
        if (!btn_down && clicks > 0 && (now - last_click_t) >= 0.75) {
            int n = clicks;
            clicks = 0;
            if (n == 2) {
                fprintf(stderr, "[xreal-assistd] 2 clicks -> screen\n");
                spawn_assist("screen");
            } else if (n == 3) {
                fprintf(stderr, "[xreal-assistd] 3 clicks -> photo\n");
                spawn_assist("photo");
            }
        }
    }

    if (kfd >= 0) close(kfd);
    if (sh) munmap(sh, 4096);
    return 0;
}
