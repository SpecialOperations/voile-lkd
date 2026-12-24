// SPDX-License-Identifier: MIT
// Pure-C POSIX Unix-socket + SHM client connecting LKD's /dev/video* V4L2 driver to wsd's
// AVFoundation camera bridge. Keeps Objective-C / CoreMediaIO completely out of fexdarwin-run
// (safe across Linux guest fork() and FEX JIT signal handlers).

#define _DARWIN_C_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <lkd/lkd.h>
#include "lkd_procfs.h"
#include "wsd_protocol.h"

static pthread_mutex_t g_cam_lock = PTHREAD_MUTEX_INITIALIZER;
static char g_wsd_sock_path[PATH_MAX];
static pid_t g_cache_pid = 0;
static uint64_t g_cache_ns = 0;
static int g_cache_count = 0;
static struct lkd_v4l2_dev_info g_cache_devs[LKD_V4L2_MAX_DEVS];
static _Atomic uint32_t g_next_stream_id = 1;

void fexdarwin_camera_set_wsd_dir(const char* host_dir) {
  if (!host_dir || !*host_dir) return;
  pthread_mutex_lock(&g_cam_lock);
  snprintf(g_wsd_sock_path, sizeof g_wsd_sock_path, "%s/wsd.sock", host_dir);
  g_cache_ns = 0;
  pthread_mutex_unlock(&g_cam_lock);
}

static int resolve_wsd_socket_path(char out[PATH_MAX]) {
  const char* env_sock = getenv("OBELISK_WSD_HOST_SOCKET");
  if (env_sock && *env_sock) {
    snprintf(out, PATH_MAX, "%s", env_sock);
    return 0;
  }
  pthread_mutex_lock(&g_cam_lock);
  if (g_wsd_sock_path[0]) {
    snprintf(out, PATH_MAX, "%s", g_wsd_sock_path);
    pthread_mutex_unlock(&g_cam_lock);
    return 0;
  }
  pthread_mutex_unlock(&g_cam_lock);

  const char* bind = getenv("FEXDARWIN_BIND");
  if (bind && *bind) {
    const char* p = bind;
    while (*p) {
      const char* semi = strchr(p, ';');
      size_t len = semi ? (size_t)(semi - p) : strlen(p);
      const char* prefix = "/run/obelisk=";
      size_t plen = strlen(prefix);
      if (len > plen && strncmp(p, prefix, plen) == 0) {
        size_t hlen = len - plen;
        if (hlen > 3 && strncmp(p + plen + hlen - 3, ":ro", 3) == 0) hlen -= 3;
        if (hlen > 0 && hlen + 10 < PATH_MAX) {
          char dir[PATH_MAX];
          memcpy(dir, p + plen, hlen);
          dir[hlen] = '\0';
          snprintf(out, PATH_MAX, "%s/wsd.sock", dir);
          return 0;
        }
      }
      if (!semi) break;
      p = semi + 1;
    }
  }
  return -1;
}

static int write_all_fd(int fd, const void* buf, size_t len, int send_fd) {
  const uint8_t* p = (const uint8_t*)buf;
  size_t off = 0;
  while (off < len) {
    ssize_t r;
    if (send_fd >= 0 && off == 0) {
      struct iovec iov = { (void*)p, len };
      char ctl[CMSG_SPACE(sizeof(int))];
      memset(ctl, 0, sizeof ctl);
      struct msghdr mh;
      memset(&mh, 0, sizeof mh);
      mh.msg_iov = &iov;
      mh.msg_iovlen = 1;
      mh.msg_control = ctl;
      mh.msg_controllen = sizeof ctl;
      struct cmsghdr* cm = CMSG_FIRSTHDR(&mh);
      cm->cmsg_level = SOL_SOCKET;
      cm->cmsg_type = SCM_RIGHTS;
      cm->cmsg_len = CMSG_LEN(sizeof(int));
      memcpy(CMSG_DATA(cm), &send_fd, sizeof(int));
      r = sendmsg(fd, &mh, 0);
    } else {
      r = send(fd, p + off, len - off, 0);
    }
    if (r < 0) {
      if (errno == EINTR) continue;
      return -errno;
    }
    if (r == 0) return -EPIPE;
    off += (size_t)r;
  }
  return 0;
}

static int read_exact_timeout(int fd, void* buf, size_t len, int timeout_ms) {
  uint8_t* p = (uint8_t*)buf;
  size_t off = 0;
  while (off < len) {
    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    int pr = poll(&pfd, 1, timeout_ms);
    if (pr < 0) {
      if (errno == EINTR) continue;
      return -errno;
    }
    if (pr == 0) return -ETIMEDOUT;
    ssize_t r = recv(fd, p + off, len - off, 0);
    if (r < 0) {
      if (errno == EINTR) continue;
      if (errno == EAGAIN) continue;
      return -errno;
    }
    if (r == 0) return -EPIPE;
    off += (size_t)r;
  }
  return 0;
}

static int wsd_connect_and_hello(void) {
  char path[PATH_MAX];
  if (resolve_wsd_socket_path(path) != 0) return -ENOENT;
  struct sockaddr_un sa;
  memset(&sa, 0, sizeof sa);
  sa.sun_family = AF_UNIX;
  if (strlen(path) >= sizeof sa.sun_path) return -ENAMETOOLONG;
  snprintf(sa.sun_path, sizeof sa.sun_path, "%s", path);

  int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0) return -errno;
  int one = 1;
  (void)setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
  fcntl(fd, F_SETFD, FD_CLOEXEC);
  if (connect(fd, (struct sockaddr*)&sa, sizeof sa) != 0) {
    int e = errno;
    close(fd);
    return -e;
  }

  struct {
    struct wsd_hdr hdr;
    struct wsd_hello body;
  } msg = {
    .hdr = { WSD_HELLO, sizeof(struct wsd_hello) },
    .body = { WSD_PROTOCOL_VERSION, (uint32_t)getpid() },
  };
  int rc = write_all_fd(fd, &msg, sizeof msg, -1);
  if (rc < 0) {
    close(fd);
    return rc;
  }
  return fd;
}

static int wsd_recv_msg(int fd, uint32_t want_type, void* out_buf, size_t out_cap,
                        uint32_t* out_len, int timeout_ms) {
  uint8_t discard[4096];
  for (int guard = 0; guard < 64; guard++) {
    struct wsd_hdr hdr;
    int rc = read_exact_timeout(fd, &hdr, sizeof hdr, timeout_ms);
    if (rc < 0) return rc;
    if (hdr.len > WSD_MAX_PAYLOAD) return -EPROTO;
    if (hdr.type == want_type) {
      if (hdr.len > out_cap) return -EMSGSIZE;
      if (hdr.len > 0) {
        rc = read_exact_timeout(fd, out_buf, hdr.len, timeout_ms);
        if (rc < 0) return rc;
      }
      if (out_len) *out_len = hdr.len;
      return 0;
    }
    if (hdr.type == WSD_EV_ERROR && hdr.len == sizeof(struct wsd_ev_error)) {
      struct wsd_ev_error ev;
      rc = read_exact_timeout(fd, &ev, sizeof ev, timeout_ms);
      if (rc < 0) return rc;
      if (ev.request_type == WSD_CAMERA_LIST || ev.request_type == WSD_CAMERA_OPEN) {
        return ev.code < 0 ? ev.code : -EIO;
      }
      continue;
    }
    if (hdr.len > 0) {
      rc = read_exact_timeout(fd, discard, hdr.len, timeout_ms);
      if (rc < 0) return rc;
    }
  }
  return -EPROTO;
}

static int wsd_cam_list_devs(struct lkd_v4l2_dev_info* out, int max_devs) {
  if (!out || max_devs <= 0) return 0;
  uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
  pid_t me = getpid();

  pthread_mutex_lock(&g_cam_lock);
  if (g_cache_pid == me && g_cache_ns != 0 && now >= g_cache_ns &&
      (now - g_cache_ns) < 2000000000ULL) {
    int n = g_cache_count < max_devs ? g_cache_count : max_devs;
    if (n > 0) memcpy(out, g_cache_devs, (size_t)n * sizeof *out);
    pthread_mutex_unlock(&g_cam_lock);
    return n;
  }
  pthread_mutex_unlock(&g_cam_lock);

  int fd = wsd_connect_and_hello();
  if (fd < 0) return 0;

  struct wsd_hdr req = { WSD_CAMERA_LIST, 0 };
  int rc = write_all_fd(fd, &req, sizeof req, -1);
  if (rc < 0) {
    close(fd);
    return 0;
  }

  uint8_t payload[WSD_MAX_PAYLOAD];
  uint32_t plen = 0;
  rc = wsd_recv_msg(fd, WSD_EV_CAMERA_LIST, payload, sizeof payload, &plen, 2000);
  close(fd);
  if (rc < 0 || plen < sizeof(struct wsd_ev_camera_list)) return 0;

  struct wsd_ev_camera_list hdr;
  memcpy(&hdr, payload, sizeof hdr);
  uint32_t cnt = hdr.count;
  if (cnt > LKD_V4L2_MAX_DEVS) cnt = LKD_V4L2_MAX_DEVS;
  size_t avail = (plen - sizeof hdr) / sizeof(struct wsd_camera_info);
  if (cnt > (uint32_t)avail) cnt = (uint32_t)avail;

  struct lkd_v4l2_dev_info tmp[LKD_V4L2_MAX_DEVS];
  memset(tmp, 0, sizeof tmp);
  for (uint32_t i = 0; i < cnt; i++) {
    struct wsd_camera_info ci;
    memcpy(&ci, payload + sizeof hdr + i * sizeof ci, sizeof ci);
    tmp[i].index = i;
    snprintf(tmp[i].name, sizeof tmp[i].name, "%s", ci.name);
    uint32_t mc = ci.mode_count;
    if (mc > LKD_V4L2_MAX_MODES) mc = LKD_V4L2_MAX_MODES;
    tmp[i].mode_count = mc;
    for (uint32_t j = 0; j < mc; j++) {
      tmp[i].modes[j].width = ci.modes[j].width;
      tmp[i].modes[j].height = ci.modes[j].height;
      tmp[i].modes[j].fps_num = ci.modes[j].fps_num;
      tmp[i].modes[j].fps_den = ci.modes[j].fps_den;
    }
  }

  pthread_mutex_lock(&g_cam_lock);
  g_cache_pid = me;
  g_cache_ns = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
  g_cache_count = (int)cnt;
  if (cnt > 0) memcpy(g_cache_devs, tmp, (size_t)cnt * sizeof tmp[0]);
  pthread_mutex_unlock(&g_cam_lock);

  int ret = (int)cnt < max_devs ? (int)cnt : max_devs;
  if (ret > 0) memcpy(out, tmp, (size_t)ret * sizeof *out);
  return ret;
}

struct lkd_v4l2_stream {
  int sock_fd;
  uint32_t stream_id;
  uint32_t width;
  uint32_t height;
  size_t frame_bytes;
  void* map;
  size_t map_len;
  struct wsd_camera_shm* shm;
  uint8_t* pixels;
};

static int host_err_to_lx(int err) {
  int e = err < 0 ? -err : err;
  switch (e) {
    case EACCES: return -LX_EACCES;
    case ENOENT: return -LX_ENOENT;
    case ENODEV: return -LX_ENODEV;
    case EINVAL: return -LX_EINVAL;
    case ENOMEM: return -LX_ENOMEM;
    case EBUSY:  return -LX_EBUSY;
    default:     return -LX_EIO;
  }
}

static int wsd_cam_open_stream(uint32_t index, uint32_t width, uint32_t height, uint32_t fps_den,
                               struct lkd_v4l2_stream** out, uint32_t* actual_w, uint32_t* actual_h) {
  if (width < 16 || height < 16 || width > 1920 || height > 1080) return -LX_EINVAL;
  size_t frame_bytes = (size_t)width * (size_t)height * 3u;
  size_t shm_bytes = sizeof(struct wsd_camera_shm) + 2u * frame_bytes;
  size_t page = (size_t)getpagesize();
  size_t map_len = (shm_bytes + page - 1u) & ~(page - 1u);

  const char* tmp = getenv("TMPDIR");
  if (!tmp || !*tmp) tmp = "/tmp";
  char tmpl[PATH_MAX];
  snprintf(tmpl, sizeof tmpl, "%s/obelisk-cam-XXXXXX", tmp);
  int shm_fd = mkstemp(tmpl);
  if (shm_fd < 0) return host_err_to_lx(errno);
  unlink(tmpl);
  fcntl(shm_fd, F_SETFD, FD_CLOEXEC);
  if (ftruncate(shm_fd, (off_t)map_len) != 0) {
    int e = errno;
    close(shm_fd);
    return host_err_to_lx(e);
  }
  void* map = mmap(NULL, map_len, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
  if (map == MAP_FAILED) {
    int e = errno;
    close(shm_fd);
    return host_err_to_lx(e);
  }
  memset(map, 0, sizeof(struct wsd_camera_shm));

  int sock = wsd_connect_and_hello();
  if (sock < 0) {
    munmap(map, map_len);
    close(shm_fd);
    return host_err_to_lx(sock);
  }

  uint32_t sid = atomic_fetch_add(&g_next_stream_id, 1u);
  if (sid == 0) sid = atomic_fetch_add(&g_next_stream_id, 1u);

  struct {
    struct wsd_hdr hdr;
    struct wsd_camera_open body;
  } req = {
    .hdr = { WSD_CAMERA_OPEN, sizeof(struct wsd_camera_open) },
    .body = {
      .stream_id = sid,
      .camera_index = index,
      .width = width,
      .height = height,
      .fps_den = fps_den ? fps_den : 30u,
      .reserved = 0,
      .offset = 0,
      .size = (uint64_t)shm_bytes,
    },
  };
  int rc = write_all_fd(sock, &req, sizeof req, shm_fd);
  close(shm_fd);
  if (rc < 0) {
    close(sock);
    munmap(map, map_len);
    return host_err_to_lx(rc);
  }

  /* Wait up to 65 seconds for reply so user has time to click Allow on macOS Camera TCC dialog. */
  struct wsd_ev_camera_opened rep;
  uint32_t rlen = 0;
  rc = wsd_recv_msg(sock, WSD_EV_CAMERA_OPENED, &rep, sizeof rep, &rlen, 65000);
  if (rc < 0 || rlen < sizeof rep) {
    close(sock);
    munmap(map, map_len);
    return rc < 0 ? host_err_to_lx(rc) : -LX_EIO;
  }
  if (rep.err != 0) {
    close(sock);
    munmap(map, map_len);
    return host_err_to_lx(rep.err);
  }

  /* Set nonblocking on sock for frame wakeup draining. */
  int fl = fcntl(sock, F_GETFL);
  if (fl >= 0) fcntl(sock, F_SETFL, fl | O_NONBLOCK);

  struct lkd_v4l2_stream* s = calloc(1, sizeof *s);
  if (!s) {
    close(sock);
    munmap(map, map_len);
    return -LX_ENOMEM;
  }
  s->sock_fd = sock;
  s->stream_id = sid;
  s->width = rep.width ? rep.width : width;
  s->height = rep.height ? rep.height : height;
  s->frame_bytes = (size_t)s->width * (size_t)s->height * 3u;
  s->map = map;
  s->map_len = map_len;
  s->shm = (struct wsd_camera_shm*)map;
  s->pixels = (uint8_t*)map + sizeof(struct wsd_camera_shm);

  if (actual_w) *actual_w = s->width;
  if (actual_h) *actual_h = s->height;
  *out = s;
  return 0;
}

static void drain_socket_nonblock(int fd) {
  uint8_t tmp[512];
  for (int i = 0; i < 16; i++) {
    ssize_t r = recv(fd, tmp, sizeof tmp, 0);
    if (r <= 0) break;
  }
}

static int64_t wsd_cam_read_frame(struct lkd_v4l2_stream* s, uint64_t* seq,
                                  void* dst, size_t cap, int timeout_ms) {
  if (!s || !s->shm || !s->pixels || cap < s->frame_bytes) return -LX_EINVAL;

  uint64_t cur = atomic_load_explicit((_Atomic uint64_t*)&s->shm->frame_seq, memory_order_acquire);
  if (cur <= *seq) {
    uint32_t st = atomic_load_explicit((_Atomic uint32_t*)&s->shm->status, memory_order_acquire);
    if (st == WSD_CAMERA_STATUS_DENIED) return -LX_EACCES;
    if (st == WSD_CAMERA_STATUS_ERROR) return -LX_EIO;

    struct pollfd pfd = { .fd = s->sock_fd, .events = POLLIN };
    int pr = poll(&pfd, 1, timeout_ms);
    if (pr > 0) {
      if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) return -LX_EIO;
      if (pfd.revents & POLLIN) drain_socket_nonblock(s->sock_fd);
    }
    cur = atomic_load_explicit((_Atomic uint64_t*)&s->shm->frame_seq, memory_order_acquire);
    if (cur <= *seq) return 0; /* timed out this slice */
  }

  /* Tear-free double-buffered read: verify frame_seq did not lap our slot during memcpy. */
  for (int attempt = 0; attempt < 3; attempt++) {
    uint64_t seq1 = atomic_load_explicit((_Atomic uint64_t*)&s->shm->frame_seq, memory_order_acquire);
    const uint8_t* src = s->pixels + (size_t)(seq1 & 1ULL) * s->frame_bytes;
    memcpy(dst, src, s->frame_bytes);
    uint64_t seq2 = atomic_load_explicit((_Atomic uint64_t*)&s->shm->frame_seq, memory_order_acquire);
    if (seq2 - seq1 <= 1ULL) {
      *seq = seq1;
      return (int64_t)s->frame_bytes;
    }
  }
  *seq = atomic_load_explicit((_Atomic uint64_t*)&s->shm->frame_seq, memory_order_acquire);
  return (int64_t)s->frame_bytes;
}

static int wsd_cam_poll_fd(struct lkd_v4l2_stream* s) {
  return s ? s->sock_fd : -1;
}

static void wsd_cam_close_stream(struct lkd_v4l2_stream* s) {
  if (!s) return;
  if (s->sock_fd >= 0) {
    struct {
      struct wsd_hdr hdr;
      struct wsd_camera_stream body;
    } msg = {
      .hdr = { WSD_CAMERA_CLOSE, sizeof(struct wsd_camera_stream) },
      .body = { s->stream_id, 0 },
    };
    (void)send(s->sock_fd, &msg, sizeof msg, 0);
    close(s->sock_fd);
    s->sock_fd = -1;
  }
  if (s->map) {
    munmap(s->map, s->map_len);
    s->map = NULL;
  }
  free(s);
}

void fexdarwin_lkd_register_v4l2(void) {
  static const struct lkd_v4l2_backend ops = {
    .list_devs = wsd_cam_list_devs,
    .open_stream = wsd_cam_open_stream,
    .read_frame = wsd_cam_read_frame,
    .poll_fd = wsd_cam_poll_fd,
    .close_stream = wsd_cam_close_stream,
  };
  lkd_procfs_set_v4l2(&ops);
}
