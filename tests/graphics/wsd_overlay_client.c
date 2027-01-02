/*
 * wsd_overlay_client.c - a client presents to the overlay plane (PRESENT_REGION) of a window another client created.
 *
 * A browser embedded in a game (CEF) does that: the window is the game's, the frames come from the browser's own GPU
 * process. Sea of Thieves shows the Xbox sign-in this way; wsd answered -ENOENT and the page stayed black.
 *
 * Checks that the events of the frame go to the client that presented it, and that a window id no client has (-ENOENT)
 * or that two other clients have (-EEXIST) is refused. Ends with "RESULT PASS|FAIL".
 *
 * Build: clang -O2 -Wall -o wsd_overlay_client wsd_overlay_client.c
 * Run:   WSD_ARGS=--headless tests/graphics/run-wsd-client.sh ./wsd_overlay_client
 */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "../../wsd/wsd_protocol.h"

enum { W = 640, H = 360 };

struct client {
    int sock, presented, released, errors, last_error;
    uint8_t in[1 << 16];
    size_t inlen;
};

static uint64_t now_ns(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW); }

static void die(const char *m)
{
    printf("FATAL: %s (errno %d)\nRESULT FAIL\n", m, errno);
    exit(1);
}

static void send_msg(struct client *c, uint32_t type, const void *p, uint32_t n, int fd)
{
    struct wsd_hdr h = {type, n};
    struct iovec iov[2] = {{&h, sizeof h}, {(void *)p, n}};
    struct msghdr m = {.msg_iov = iov, .msg_iovlen = 2};
    char ctl[CMSG_SPACE(sizeof(int))];
    if (fd >= 0) {
        m.msg_control = ctl;
        m.msg_controllen = sizeof ctl;
        struct cmsghdr *cm = CMSG_FIRSTHDR(&m);
        cm->cmsg_level = SOL_SOCKET;
        cm->cmsg_type = SCM_RIGHTS;
        cm->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(cm), &fd, sizeof(int));
    }
    if (sendmsg(c->sock, &m, 0) != (ssize_t)(sizeof h + n)) die("sendmsg");
}

/* Handles the events that arrive within timeout_ms. */
static void pump(struct client *c, int timeout_ms)
{
    uint64_t end = now_ns() + (uint64_t)timeout_ms * 1000000ull;
    for (uint64_t t; (t = now_ns()) < end;) {
        struct pollfd p = {c->sock, POLLIN, 0};
        if (poll(&p, 1, (int)((end - t) / 1000000) + 1) <= 0) continue;
        ssize_t n = read(c->sock, c->in + c->inlen, sizeof c->in - c->inlen);
        if (n <= 0) die("server closed the connection");
        c->inlen += (size_t)n;
        for (struct wsd_hdr h; c->inlen >= sizeof h;) {
            memcpy(&h, c->in, sizeof h);
            if (h.len > WSD_MAX_PAYLOAD) die("oversized event");
            if (c->inlen < sizeof h + h.len) break;
            if (h.type == WSD_EV_PRESENTED) c->presented++;
            if (h.type == WSD_EV_RELEASE) c->released++;
            if (h.type == WSD_EV_ERROR) {
                struct wsd_ev_error e;
                memcpy(&e, c->in + sizeof h, sizeof e);
                c->errors++;
                c->last_error = e.code;
            }
            c->inlen -= sizeof h + h.len;
            memmove(c->in, c->in + sizeof h + h.len, c->inlen);
        }
    }
}

static void open_client(struct client *c, const char *path)
{
    struct sockaddr_un sa = {.sun_family = AF_UNIX};
    if (strlen(path) >= sizeof sa.sun_path) die("socket path too long");
    strcpy(sa.sun_path, path);
    c->sock = socket(AF_UNIX, SOCK_STREAM, 0);
    if (connect(c->sock, (struct sockaddr *)&sa, sizeof sa) != 0) die("connect");
    struct wsd_hello hello = {WSD_PROTOCOL_VERSION, (uint32_t)getpid()};
    send_msg(c, WSD_HELLO, &hello, sizeof hello, -1);
}

static void open_window(struct client *c, uint32_t id)
{
    struct wsd_window_create wc = {id, W, H, 0};
    struct wsd_window_flag show = {id, 1};
    send_msg(c, WSD_WINDOW_CREATE, &wc, sizeof wc, -1);
    send_msg(c, WSD_WINDOW_SHOW, &show, sizeof show, -1);
}

static void present(struct client *c, uint32_t window)
{
    static uint64_t serial;
    struct wsd_present_region r = {{window, 1, ++serial, now_ns()}, 0, 0, W, H};
    c->presented = c->released = c->errors = c->last_error = 0;
    send_msg(c, WSD_PRESENT_REGION, &r, sizeof r, -1);
    pump(c, 300);
}

int main(int argc, char **argv)
{
    static struct client game, other, browser;
    if (argc < 2) { fprintf(stderr, "usage: %s <socket>\n", argv[0]); return 2; }
    open_client(&game, argv[1]);
    open_client(&other, argv[1]);
    open_client(&browser, argv[1]);
    open_window(&game, 1);
    open_window(&game, 2);
    open_window(&other, 2);

    char name[64];
    snprintf(name, sizeof name, "/wsdoc.%d", (int)getpid());
    int fd = shm_open(name, O_RDWR | O_CREAT | O_EXCL, 0600);
    if (fd < 0) die("shm_open");
    shm_unlink(name);
    if (ftruncate(fd, W * H * 4) != 0) die("ftruncate");
    struct wsd_buffer_attach ba = {1, W, H, W * 4, WSD_FMT_BGRA8, 0, 0, W * H * 4};
    send_msg(&browser, WSD_BUFFER_ATTACH, &ba, sizeof ba, fd);
    close(fd);
    pump(&game, 500);
    pump(&other, 50);
    pump(&browser, 50);
    game.presented = game.released = 0;

    present(&browser, 1);
    pump(&game, 50);
    int shown = browser.presented == 1 && browser.errors == 0 && game.presented == 0 && game.released == 0;
    printf("another client's window: %d presented, %d errors (last %d); its owner got %d events of the frame\n",
           browser.presented, browser.errors, browser.last_error, game.presented + game.released);
    present(&browser, 3);
    int unknown = browser.errors == 1 && browser.last_error == -ENOENT;
    printf("unknown window: error %d\n", browser.last_error);
    present(&browser, 2);
    int ambiguous = browser.errors == 1 && browser.last_error == -EEXIST;
    printf("window id two clients have: error %d\n", browser.last_error);

    int ok = shown && unknown && ambiguous;
    printf("RESULT %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
