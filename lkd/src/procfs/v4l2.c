/* v4l2.c: Linux Video4Linux2 character devices (/dev/video0..N) backed by a host camera provider.
 *
 * Implements the Linux x86-64 V4L2 ioctl + read() ABI that Wine's avicap32.so and qcap.so use for
 * DirectShow video capture (e.g. Unity WebCamTexture / VRChat Selfie Expression).
 *
 * Camera capture itself stays outside LKD (registered via lkd_procfs_set_v4l2), so LKD remains
 * pure C with no macOS framework dependencies and unit tests can drive a mock backend.
 */
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#include "procfs_priv.h"

/* ---- Linux x86-64 V4L2 ABI constants & structs ------------------------------------------------ */

#define LX_V4L2_CAP_VIDEO_CAPTURE   0x00000001u
#define LX_V4L2_CAP_READWRITE       0x01000000u
#define LX_V4L2_CAP_DEVICE_CAPS     0x80000000u

#define LX_V4L2_BUF_TYPE_VIDEO_CAPTURE 1u
#define LX_V4L2_FIELD_NONE             1u
#define LX_V4L2_COLORSPACE_SRGB        8u

#define LX_V4L2_PIX_FMT_BGR24       0x33524742u /* 'BGR3' */

#define LX_V4L2_FRMSIZE_TYPE_DISCRETE  1u
#define LX_V4L2_FRMIVAL_TYPE_DISCRETE  1u
#define LX_V4L2_CAP_TIMEPERFRAME       0x1000u

/* Linux x86-64 ioctl numbers (verified against Wine avicap32.so & qcap.so) */
#define LX_VIDIOC_QUERYCAP          0x80685600u
#define LX_VIDIOC_ENUM_FMT          0xC0405602u
#define LX_VIDIOC_G_FMT             0xC0D05604u
#define LX_VIDIOC_S_FMT             0xC0D05605u
#define LX_VIDIOC_G_PARM            0xC0CC5615u
#define LX_VIDIOC_S_PARM            0xC0CC5616u
#define LX_VIDIOC_G_CTRL            0xC008561Bu
#define LX_VIDIOC_S_CTRL            0xC008561Cu
#define LX_VIDIOC_QUERYCTRL         0xC0445624u
#define LX_VIDIOC_TRY_FMT           0xC0D05640u
#define LX_VIDIOC_ENUM_FRAMESIZES   0xC02C564Au
#define LX_VIDIOC_ENUM_FRAMEINTERVALS 0xC034564Bu

struct lx_v4l2_capability {
    uint8_t driver[16];
    uint8_t card[32];
    uint8_t bus_info[32];
    uint32_t version;
    uint32_t capabilities;
    uint32_t device_caps;
    uint32_t reserved[3];
};
_Static_assert(sizeof(struct lx_v4l2_capability) == 0x68, "v4l2_capability ABI size");

struct lx_v4l2_fmtdesc {
    uint32_t index;
    uint32_t type;
    uint32_t flags;
    uint8_t description[32];
    uint32_t pixelformat;
    uint32_t mbus_code;
    uint32_t reserved[3];
};
_Static_assert(sizeof(struct lx_v4l2_fmtdesc) == 0x40, "v4l2_fmtdesc ABI size");

struct lx_v4l2_pix_format {
    uint32_t width;
    uint32_t height;
    uint32_t pixelformat;
    uint32_t field;
    uint32_t bytesperline;
    uint32_t sizeimage;
    uint32_t colorspace;
    uint32_t priv;
    uint32_t flags;
    uint32_t ycbcr_enc;
    uint32_t quantization;
    uint32_t xfer_func;
};

struct lx_v4l2_format {
    uint32_t type;
    uint32_t pad; /* x86-64: union fmt is 8-byte aligned due to struct v4l2_window pointers */
    union {
        struct lx_v4l2_pix_format pix;
        uint8_t raw_data[200];
    } fmt;
};
_Static_assert(sizeof(struct lx_v4l2_format) == 0xD0, "v4l2_format ABI size");
_Static_assert(__builtin_offsetof(struct lx_v4l2_format, fmt.pix.pixelformat) == 0x10, "v4l2_format pix.pixelformat offset");

struct lx_v4l2_fract {
    uint32_t numerator;
    uint32_t denominator;
};

struct lx_v4l2_frmsize_discrete {
    uint32_t width;
    uint32_t height;
};

struct lx_v4l2_frmsizeenum {
    uint32_t index;
    uint32_t pixel_format;
    uint32_t type;
    union {
        struct lx_v4l2_frmsize_discrete discrete;
        uint32_t raw[6];
    } u;
    uint32_t reserved[2];
};
_Static_assert(sizeof(struct lx_v4l2_frmsizeenum) == 0x2C, "v4l2_frmsizeenum ABI size");

struct lx_v4l2_frmivalenum {
    uint32_t index;
    uint32_t pixel_format;
    uint32_t width;
    uint32_t height;
    uint32_t type;
    union {
        struct lx_v4l2_fract discrete;
        uint32_t raw[6];
    } u;
    uint32_t reserved[2];
};
_Static_assert(sizeof(struct lx_v4l2_frmivalenum) == 0x34, "v4l2_frmivalenum ABI size");

struct lx_v4l2_captureparm {
    uint32_t capability;
    uint32_t capturemode;
    struct lx_v4l2_fract timeperframe;
    uint32_t extendedmode;
    uint32_t readbuffers;
    uint32_t reserved[4];
};

struct lx_v4l2_streamparm {
    uint32_t type;
    union {
        struct lx_v4l2_captureparm capture;
        uint8_t raw_data[200];
    } parm;
};
_Static_assert(sizeof(struct lx_v4l2_streamparm) == 0xCC, "v4l2_streamparm ABI size");

/* ---- Backend registration --------------------------------------------------------------------- */

static pthread_mutex_t g_v4l2_lock = PTHREAD_MUTEX_INITIALIZER;
static struct lkd_v4l2_backend g_v4l2_ops;
static int g_v4l2_registered = 0;

void lkd_procfs_set_v4l2(const struct lkd_v4l2_backend *ops)
{
    pthread_mutex_lock(&g_v4l2_lock);
    if (ops) {
        g_v4l2_ops = *ops;
        g_v4l2_registered = 1;
    } else {
        memset(&g_v4l2_ops, 0, sizeof g_v4l2_ops);
        g_v4l2_registered = 0;
    }
    pthread_mutex_unlock(&g_v4l2_lock);
}

static int get_backend(struct lkd_v4l2_backend *out)
{
    pthread_mutex_lock(&g_v4l2_lock);
    int ok = g_v4l2_registered && g_v4l2_ops.list_devs != NULL;
    if (ok) *out = g_v4l2_ops;
    pthread_mutex_unlock(&g_v4l2_lock);
    return ok;
}

int pf_v4l2_count(void)
{
    struct lkd_v4l2_backend b;
    if (!get_backend(&b)) return 0;
    struct lkd_v4l2_dev_info devs[LKD_V4L2_MAX_DEVS];
    int n = b.list_devs(devs, LKD_V4L2_MAX_DEVS);
    if (n < 0) return 0;
    if (n > LKD_V4L2_MAX_DEVS) n = LKD_V4L2_MAX_DEVS;
    return n;
}

/* ---- Open file object ------------------------------------------------------------------------- */

struct v4l2_file {
    uint32_t index;
    struct lkd_v4l2_dev_info info;
    struct lkd_v4l2_backend ops;
    uint32_t width;
    uint32_t height;
    uint32_t fps_num;
    uint32_t fps_den;
    struct lkd_v4l2_stream *stream;
    uint64_t last_seq;
    uint8_t *frame_buf;
    size_t frame_buf_cap;
};

static void fill_pix_format(struct lx_v4l2_pix_format *pix, uint32_t w, uint32_t h)
{
    memset(pix, 0, sizeof *pix);
    pix->width = w;
    pix->height = h;
    pix->pixelformat = LX_V4L2_PIX_FMT_BGR24;
    pix->field = LX_V4L2_FIELD_NONE;
    pix->bytesperline = w * 3u;
    pix->sizeimage = w * h * 3u;
    pix->colorspace = LX_V4L2_COLORSPACE_SRGB;
}

/* Pick the best supported (width, height) from info.modes matching req_w x req_h. */
static void snap_dimensions(const struct lkd_v4l2_dev_info *info,
                            uint32_t req_w, uint32_t req_h,
                            uint32_t *out_w, uint32_t *out_h,
                            uint32_t *out_fps_num, uint32_t *out_fps_den)
{
    if (info->mode_count == 0) {
        *out_w = req_w ? req_w : 1280;
        *out_h = req_h ? req_h : 720;
        if (out_fps_num) *out_fps_num = 1;
        if (out_fps_den) *out_fps_den = 30;
        return;
    }
    uint32_t best = 0;
    uint64_t best_dist = UINT64_MAX;
    for (uint32_t i = 0; i < info->mode_count && i < LKD_V4L2_MAX_MODES; i++) {
        uint32_t mw = info->modes[i].width;
        uint32_t mh = info->modes[i].height;
        if (mw == req_w && mh == req_h) {
            best = i;
            break;
        }
        int64_t dw = (int64_t)mw - (int64_t)req_w;
        int64_t dh = (int64_t)mh - (int64_t)req_h;
        uint64_t dist = (uint64_t)(dw * dw + dh * dh);
        if (dist < best_dist) {
            best_dist = dist;
            best = i;
        }
    }
    *out_w = info->modes[best].width;
    *out_h = info->modes[best].height;
    if (out_fps_num) *out_fps_num = info->modes[best].fps_num ? info->modes[best].fps_num : 1;
    if (out_fps_den) *out_fps_den = info->modes[best].fps_den ? info->modes[best].fps_den : 30;
}

/* Collect deduplicated (width, height) pairs for VIDIOC_ENUM_FRAMESIZES. */
static uint32_t unique_sizes(const struct lkd_v4l2_dev_info *info,
                             uint32_t widths[LKD_V4L2_MAX_MODES],
                             uint32_t heights[LKD_V4L2_MAX_MODES])
{
    uint32_t count = 0;
    for (uint32_t i = 0; i < info->mode_count && i < LKD_V4L2_MAX_MODES; i++) {
        uint32_t w = info->modes[i].width;
        uint32_t h = info->modes[i].height;
        int dup = 0;
        for (uint32_t j = 0; j < count; j++) {
            if (widths[j] == w && heights[j] == h) { dup = 1; break; }
        }
        if (!dup && w > 0 && h > 0) {
            widths[count] = w;
            heights[count] = h;
            count++;
        }
    }
    return count;
}

static void stop_stream_locked(struct v4l2_file *vf)
{
    if (vf->stream && vf->ops.close_stream) {
        vf->ops.close_stream(vf->stream);
    }
    vf->stream = NULL;
    vf->last_seq = 0;
}

static int ensure_stream_started(lkd_fdobj *o, struct v4l2_file *vf)
{
    pthread_mutex_lock(&o->lock);
    if (vf->stream) {
        pthread_mutex_unlock(&o->lock);
        return 0;
    }
    uint32_t idx = vf->index;
    uint32_t w = vf->width;
    uint32_t h = vf->height;
    uint32_t fps = vf->fps_den ? vf->fps_den : 30;
    struct lkd_v4l2_backend ops = vf->ops;
    pthread_mutex_unlock(&o->lock);

    if (!ops.open_stream) return -LX_ENODEV;

    struct lkd_v4l2_stream *s = NULL;
    uint32_t actual_w = w, actual_h = h;
    int rc = ops.open_stream(idx, w, h, fps, &s, &actual_w, &actual_h);
    if (rc < 0) return rc;

    pthread_mutex_lock(&o->lock);
    if (vf->stream) {
        /* Another thread raced and opened it first. */
        pthread_mutex_unlock(&o->lock);
        if (ops.close_stream) ops.close_stream(s);
        return 0;
    }
    vf->stream = s;
    vf->last_seq = 0;
    if (actual_w > 0 && actual_h > 0) {
        vf->width = actual_w;
        vf->height = actual_h;
    }
    pthread_mutex_unlock(&o->lock);
    return 0;
}

static int64_t v4l2_ioctl(lkd_task *t, lkd_fdobj *o, uint32_t cmd, uint64_t arg)
{
    (void)t;
    struct v4l2_file *vf = o->priv;
    if (!vf) return -LX_EBADF;

    switch (cmd) {
    case LX_VIDIOC_QUERYCAP: {
        struct lx_v4l2_capability cap;
        memset(&cap, 0, sizeof cap);
        snprintf((char *)cap.driver, sizeof cap.driver, "obelisk_avf");
        snprintf((char *)cap.card, sizeof cap.card, "%s", vf->info.name[0] ? vf->info.name : "macOS Camera");
        snprintf((char *)cap.bus_info, sizeof cap.bus_info, "avf:%u", vf->index);
        cap.version = (6u << 16) | (1u << 8) | 0u;
        cap.capabilities = LX_V4L2_CAP_VIDEO_CAPTURE | LX_V4L2_CAP_READWRITE | LX_V4L2_CAP_DEVICE_CAPS;
        cap.device_caps = LX_V4L2_CAP_VIDEO_CAPTURE | LX_V4L2_CAP_READWRITE;
        if (lkd_user_write(arg, &cap, sizeof cap) < 0) return -LX_EFAULT;
        return 0;
    }

    case LX_VIDIOC_ENUM_FMT: {
        struct lx_v4l2_fmtdesc desc;
        if (lkd_user_read(arg, &desc, sizeof desc) < 0) return -LX_EFAULT;
        if (desc.type != LX_V4L2_BUF_TYPE_VIDEO_CAPTURE || desc.index != 0) return -LX_EINVAL;
        memset(&desc, 0, sizeof desc);
        desc.index = 0;
        desc.type = LX_V4L2_BUF_TYPE_VIDEO_CAPTURE;
        desc.pixelformat = LX_V4L2_PIX_FMT_BGR24;
        snprintf((char *)desc.description, sizeof desc.description, "24-bit BGR 8-8-8");
        if (lkd_user_write(arg, &desc, sizeof desc) < 0) return -LX_EFAULT;
        return 0;
    }

    case LX_VIDIOC_G_FMT: {
        struct lx_v4l2_format fmt;
        if (lkd_user_read(arg, &fmt, sizeof fmt) < 0) return -LX_EFAULT;
        if (fmt.type != LX_V4L2_BUF_TYPE_VIDEO_CAPTURE) return -LX_EINVAL;
        pthread_mutex_lock(&o->lock);
        uint32_t w = vf->width, h = vf->height;
        pthread_mutex_unlock(&o->lock);
        memset(&fmt, 0, sizeof fmt);
        fmt.type = LX_V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fill_pix_format(&fmt.fmt.pix, w, h);
        if (lkd_user_write(arg, &fmt, sizeof fmt) < 0) return -LX_EFAULT;
        return 0;
    }

    case LX_VIDIOC_TRY_FMT: {
        struct lx_v4l2_format fmt;
        if (lkd_user_read(arg, &fmt, sizeof fmt) < 0) return -LX_EFAULT;
        if (fmt.type != LX_V4L2_BUF_TYPE_VIDEO_CAPTURE) return -LX_EINVAL;
        uint32_t w = fmt.fmt.pix.width, h = fmt.fmt.pix.height;
        snap_dimensions(&vf->info, w, h, &w, &h, NULL, NULL);
        memset(&fmt, 0, sizeof fmt);
        fmt.type = LX_V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fill_pix_format(&fmt.fmt.pix, w, h);
        if (lkd_user_write(arg, &fmt, sizeof fmt) < 0) return -LX_EFAULT;
        return 0;
    }

    case LX_VIDIOC_S_FMT: {
        struct lx_v4l2_format fmt;
        if (lkd_user_read(arg, &fmt, sizeof fmt) < 0) return -LX_EFAULT;
        if (fmt.type != LX_V4L2_BUF_TYPE_VIDEO_CAPTURE) return -LX_EINVAL;
        uint32_t w = fmt.fmt.pix.width, h = fmt.fmt.pix.height;
        uint32_t fnum = 1, fden = 30;
        snap_dimensions(&vf->info, w, h, &w, &h, &fnum, &fden);

        pthread_mutex_lock(&o->lock);
        if (vf->stream && (vf->width != w || vf->height != h)) {
            stop_stream_locked(vf);
        }
        vf->width = w;
        vf->height = h;
        vf->fps_num = fnum;
        vf->fps_den = fden;
        pthread_mutex_unlock(&o->lock);

        /* Do not start the host AVCaptureSession inside VIDIOC_S_FMT: Wine's qcap.so calls
         * VIDIOC_S_FMT synchronously on the game's main thread during ConfigureStream/SetFormat,
         * and blocking there for a macOS camera TCC prompt stalls Unity and trips VRChat's
         * webcam startup watchdog. Start lazily on the first read() (capture thread). */
        memset(&fmt, 0, sizeof fmt);
        fmt.type = LX_V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fill_pix_format(&fmt.fmt.pix, w, h);
        if (lkd_user_write(arg, &fmt, sizeof fmt) < 0) return -LX_EFAULT;
        return 0;
    }

    case LX_VIDIOC_ENUM_FRAMESIZES: {
        struct lx_v4l2_frmsizeenum fs;
        if (lkd_user_read(arg, &fs, sizeof fs) < 0) return -LX_EFAULT;
        if (fs.pixel_format != LX_V4L2_PIX_FMT_BGR24) return -LX_EINVAL;
        uint32_t ws[LKD_V4L2_MAX_MODES], hs[LKD_V4L2_MAX_MODES];
        uint32_t n = unique_sizes(&vf->info, ws, hs);
        if (fs.index >= n) return -LX_EINVAL;
        fs.type = LX_V4L2_FRMSIZE_TYPE_DISCRETE;
        fs.u.discrete.width = ws[fs.index];
        fs.u.discrete.height = hs[fs.index];
        memset(fs.reserved, 0, sizeof fs.reserved);
        if (lkd_user_write(arg, &fs, sizeof fs) < 0) return -LX_EFAULT;
        return 0;
    }

    case LX_VIDIOC_ENUM_FRAMEINTERVALS: {
        struct lx_v4l2_frmivalenum fi;
        if (lkd_user_read(arg, &fi, sizeof fi) < 0) return -LX_EFAULT;
        if (fi.pixel_format != LX_V4L2_PIX_FMT_BGR24) return -LX_EINVAL;
        uint32_t match_idx = 0;
        int found = 0;
        uint32_t fnum = 1, fden = 30;
        for (uint32_t i = 0; i < vf->info.mode_count && i < LKD_V4L2_MAX_MODES; i++) {
            if (vf->info.modes[i].width == fi.width && vf->info.modes[i].height == fi.height) {
                if (match_idx == fi.index) {
                    fnum = vf->info.modes[i].fps_num ? vf->info.modes[i].fps_num : 1;
                    fden = vf->info.modes[i].fps_den ? vf->info.modes[i].fps_den : 30;
                    found = 1;
                    break;
                }
                match_idx++;
            }
        }
        if (!found) return -LX_EINVAL;
        fi.type = LX_V4L2_FRMIVAL_TYPE_DISCRETE;
        fi.u.discrete.numerator = fnum;
        fi.u.discrete.denominator = fden;
        memset(fi.reserved, 0, sizeof fi.reserved);
        if (lkd_user_write(arg, &fi, sizeof fi) < 0) return -LX_EFAULT;
        return 0;
    }

    case LX_VIDIOC_G_PARM:
    case LX_VIDIOC_S_PARM: {
        struct lx_v4l2_streamparm sp;
        if (lkd_user_read(arg, &sp, sizeof sp) < 0) return -LX_EFAULT;
        if (sp.type != LX_V4L2_BUF_TYPE_VIDEO_CAPTURE) return -LX_EINVAL;
        pthread_mutex_lock(&o->lock);
        uint32_t fnum = vf->fps_num ? vf->fps_num : 1;
        uint32_t fden = vf->fps_den ? vf->fps_den : 30;
        pthread_mutex_unlock(&o->lock);
        memset(&sp.parm, 0, sizeof sp.parm);
        sp.parm.capture.capability = LX_V4L2_CAP_TIMEPERFRAME;
        sp.parm.capture.timeperframe.numerator = fnum;
        sp.parm.capture.timeperframe.denominator = fden;
        sp.parm.capture.readbuffers = 2;
        if (lkd_user_write(arg, &sp, sizeof sp) < 0) return -LX_EFAULT;
        return 0;
    }

    case LX_VIDIOC_QUERYCTRL:
    case LX_VIDIOC_G_CTRL:
    case LX_VIDIOC_S_CTRL:
        return -LX_EINVAL;

    default:
        return -LX_ENOTTY;
    }
}

static int64_t v4l2_read(lkd_task *t, lkd_fdobj *o, uint64_t gva, uint64_t count, const int64_t *offset)
{
    (void)offset;
    struct v4l2_file *vf = o->priv;
    if (!vf) return -LX_EBADF;

    int rc = ensure_stream_started(o, vf);
    if (rc < 0) return rc;

    pthread_mutex_lock(&o->lock);
    uint32_t w = vf->width, h = vf->height;
    struct lkd_v4l2_stream *s = vf->stream;
    uint64_t seq = vf->last_seq;
    size_t frame_bytes = (size_t)w * (size_t)h * 3u;
    if (frame_bytes == 0 || !s || !vf->ops.read_frame) {
        pthread_mutex_unlock(&o->lock);
        return -LX_EIO;
    }
    if (count < frame_bytes) {
        pthread_mutex_unlock(&o->lock);
        return -LX_EINVAL;
    }
    if (vf->frame_buf_cap < frame_bytes) {
        uint8_t *nb = realloc(vf->frame_buf, frame_bytes);
        if (!nb) {
            pthread_mutex_unlock(&o->lock);
            return -LX_ENOMEM;
        }
        vf->frame_buf = nb;
        vf->frame_buf_cap = frame_bytes;
    }
    uint8_t *dst = vf->frame_buf;
    struct lkd_v4l2_backend ops = vf->ops;
    pthread_mutex_unlock(&o->lock);

    /* Wine's qcap.so opens /dev/videoN with O_NONBLOCK and tight-loops whenever read() returns -EAGAIN.
     * Wait interruptibly in 50 ms slices until the next frame arrives so we naturally pace at camera FPS
     * with 0% spin CPU and still exit promptly on signal/close. */
    int waited_ms = 0;
    const int slice_ms = 50;
    const int max_wait_ms = 10000;
    int64_t got = 0;
    for (;;) {
        got = ops.read_frame(s, &seq, dst, frame_bytes, slice_ms);
        if (got > 0) break;
        if (got < 0) return got;
        if (lkd_sig_interrupted(t)) return -LX_ERESTARTSYS;
        waited_ms += slice_ms;
        if (waited_ms >= max_wait_ms) return -LX_EIO;
    }

    pthread_mutex_lock(&o->lock);
    vf->last_seq = seq;
    pthread_mutex_unlock(&o->lock);

    if (lkd_user_write(gva, dst, (size_t)got) < 0) return -LX_EFAULT;
    return got;
}

static uint32_t v4l2_poll(lkd_fdobj *o, uint32_t want)
{
    (void)o;
    return want & LX_POLLIN;
}

static int v4l2_fstat(lkd_task *t, lkd_fdobj *o, struct lx_stat *out)
{
    struct v4l2_file *vf = o->priv;
    if (!vf) return -LX_EBADF;
    struct pf_node n;
    memset(&n, 0, sizeof n);
    n.mnt = PF_DEV;
    char name[32];
    snprintf(name, sizeof name, "video%u", vf->index);
    if (pf_dev_lookup(name, &n) < 0) {
        /* Device may have been unplugged while open; still synthesize valid chr stat. */
        n.kind = PK_DEVNODE;
        n.mode = LX_S_IFCHR | 0666;
        n.nlink = 1;
        n.rdev = ((uint64_t)81u << 8) | vf->index;
        n.ino = o->ino;
    }
    pf_stat_node(t, &n, out);
    return 0;
}

static int v4l2_describe(lkd_fdobj *o, char *buf, size_t cap)
{
    struct v4l2_file *vf = o->priv;
    int n = snprintf(buf, cap, "/dev/video%u", vf ? vf->index : 0u);
    return n < 0 ? -LX_EINVAL : ((size_t)n >= cap ? (int)cap : n);
}

static void v4l2_release(lkd_fdobj *o)
{
    struct v4l2_file *vf = o->priv;
    if (!vf) return;
    stop_stream_locked(vf);
    free(vf->frame_buf);
    free(vf);
    o->priv = NULL;
}

static const lkd_fd_ops g_v4l2_fd_ops = {
    .name = "v4l2",
    .read = v4l2_read,
    .ioctl = v4l2_ioctl,
    .poll = v4l2_poll,
    .fstat = v4l2_fstat,
    .describe = v4l2_describe,
    .release = v4l2_release,
};

int pf_v4l2_open(lkd_task *t, int index, uint32_t fl, lkd_fdobj **out)
{
    (void)t;
    struct lkd_v4l2_backend b;
    if (!get_backend(&b)) return -LX_ENOENT;
    struct lkd_v4l2_dev_info devs[LKD_V4L2_MAX_DEVS];
    int n = b.list_devs(devs, LKD_V4L2_MAX_DEVS);
    if (n <= 0 || index < 0 || index >= n) return -LX_ENOENT;

    struct v4l2_file *vf = calloc(1, sizeof *vf);
    if (!vf) return -LX_ENOMEM;
    vf->index = (uint32_t)index;
    vf->info = devs[index];
    vf->ops = b;
    if (vf->info.mode_count > 0) {
        vf->width = vf->info.modes[0].width;
        vf->height = vf->info.modes[0].height;
        vf->fps_num = vf->info.modes[0].fps_num ? vf->info.modes[0].fps_num : 1;
        vf->fps_den = vf->info.modes[0].fps_den ? vf->info.modes[0].fps_den : 30;
    } else {
        vf->width = 1280;
        vf->height = 720;
        vf->fps_num = 1;
        vf->fps_den = 30;
    }

    uint32_t status = (fl & (LX_O_ACCMODE | LX_O_NONBLOCK | LX_O_PATH)) | LX_O_LARGEFILE;
    lkd_fdobj *o = lkd_fdobj_new(LKD_FD_DEV, &g_v4l2_fd_ops, -1, status, vf);
    if (!o) {
        free(vf);
        return -LX_ENOMEM;
    }
    char gp[32];
    snprintf(gp, sizeof gp, "/dev/video%d", index);
    o->gpath = strdup(gp);
    *out = o;
    return 0;
}
