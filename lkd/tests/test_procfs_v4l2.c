/* test_procfs_v4l2.c: unit tests for /dev/video* V4L2 character devices in LKD procfs. */
#include <string.h>
#include <stdlib.h>

#include "test_procfs_util.h"

#define V_QUERYCAP            0x80685600u
#define V_ENUM_FMT            0xC0405602u
#define V_G_FMT               0xC0D05604u
#define V_S_FMT               0xC0D05605u
#define V_TRY_FMT             0xC0D05640u
#define V_ENUM_FRAMESIZES     0xC02C564Au
#define V_ENUM_FRAMEINTERVALS 0xC034564Bu
#define V_QUERYCTRL           0xC0445624u
#define V_PIX_FMT_BGR24       0x33524742u

struct t_v4l2_cap {
    uint8_t driver[16], card[32], bus_info[32];
    uint32_t version, capabilities, device_caps, reserved[3];
};
struct t_v4l2_fmtdesc {
    uint32_t index, type, flags;
    uint8_t description[32];
    uint32_t pixelformat, mbus_code, reserved[3];
};
struct t_v4l2_pix {
    uint32_t width, height, pixelformat, field, bytesperline, sizeimage, colorspace, priv, flags, ycbcr, quant, xfer;
};
struct t_v4l2_fmt {
    uint32_t type, pad;
    union { struct t_v4l2_pix pix; uint8_t raw[200]; } fmt;
};
struct t_v4l2_fsize {
    uint32_t index, pixel_format, type;
    uint32_t width, height, r[4];
    uint32_t reserved[2];
};
struct t_v4l2_fival {
    uint32_t index, pixel_format, width, height, type;
    uint32_t num, den, r[4];
    uint32_t reserved[2];
};

struct lkd_v4l2_stream {
    uint32_t w, h;
    uint64_t produced;
};

static int g_open_calls = 0;
static int g_close_calls = 0;

static int fake_list_devs(struct lkd_v4l2_dev_info *out, int max_devs)
{
    if (max_devs < 1) return 0;
    memset(&out[0], 0, sizeof out[0]);
    out[0].index = 0;
    snprintf(out[0].name, sizeof out[0].name, "FaceTime HD Camera");
    out[0].mode_count = 2;
    out[0].modes[0] = (struct lkd_v4l2_mode){ 64, 48, 1, 30 };
    out[0].modes[1] = (struct lkd_v4l2_mode){ 32, 24, 1, 60 };
    return 1;
}

static int fake_open_stream(uint32_t index, uint32_t w, uint32_t h, uint32_t fps_den,
                            struct lkd_v4l2_stream **out, uint32_t *actual_w, uint32_t *actual_h)
{
    (void)index; (void)fps_den;
    g_open_calls++;
    struct lkd_v4l2_stream *s = calloc(1, sizeof *s);
    if (!s) return -LX_ENOMEM;
    s->w = w;
    s->h = h;
    *actual_w = w;
    *actual_h = h;
    *out = s;
    return 0;
}

static int64_t fake_read_frame(struct lkd_v4l2_stream *s, uint64_t *seq, void *dst, size_t cap, int timeout_ms)
{
    (void)timeout_ms;
    size_t n = (size_t)s->w * (size_t)s->h * 3u;
    if (cap < n) return -LX_EINVAL;
    s->produced++;
    uint8_t *p = dst;
    for (size_t i = 0; i < n; i += 3) {
        p[i + 0] = (uint8_t)(s->produced & 0xff);
        p[i + 1] = 0x55;
        p[i + 2] = 0xAA;
    }
    *seq = s->produced;
    return (int64_t)n;
}

static void fake_close_stream(struct lkd_v4l2_stream *s)
{
    g_close_calls++;
    free(s);
}

LT_TEST(v4l2_device_lifecycle)
{
    struct lx_stat st;

    /* Without backend, /dev/video0 does not exist. */
    lkd_procfs_set_v4l2(NULL);
    LT_EQ(gstat("/dev/video0", &st), -LX_ENOENT);

    /* Register mock backend. */
    struct lkd_v4l2_backend ops = {
        .list_devs = fake_list_devs,
        .open_stream = fake_open_stream,
        .read_frame = fake_read_frame,
        .close_stream = fake_close_stream,
    };
    lkd_procfs_set_v4l2(&ops);
    g_open_calls = 0;
    g_close_calls = 0;

    /* stat /dev/video0: chr device 81:0; /dev/video1: ENOENT */
    memset(&st, 0, sizeof st);
    LT_EQ(gstat("/dev/video0", &st), 0);
    LT_EQ(st.st_mode & LX_S_IFMT, LX_S_IFCHR);
    LT_EQ(st.st_rdev, ((uint64_t)81 << 8) | 0);
    LT_EQ(gstat("/dev/video1", &st), -LX_ENOENT);

    /* Open /dev/video0 */
    int64_t fd = gopen("/dev/video0", LX_O_RDWR | LX_O_NONBLOCK);
    LT_CHECK(fd >= 0);
    LT_EQ(g_open_calls, 0); /* open alone must not start camera */

    /* Guest-mapped scratch area for ioctl/read structs */
    uint8_t *g = (uint8_t *)(uintptr_t)gbulk();

    /* VIDIOC_QUERYCAP */
    struct t_v4l2_cap *cap = (struct t_v4l2_cap *)g;
    memset(cap, 0, sizeof *cap);
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_QUERYCAP, P(cap)), 0);
    LT_EQ(strcmp((const char *)cap->card, "FaceTime HD Camera"), 0);
    LT_CHECK((cap->capabilities & 0x81000001u) == 0x81000001u);
    LT_CHECK((cap->device_caps & 0x01000001u) == 0x01000001u);

    /* VIDIOC_ENUM_FMT */
    struct t_v4l2_fmtdesc *fdsc = (struct t_v4l2_fmtdesc *)g;
    memset(fdsc, 0, sizeof *fdsc);
    fdsc->type = 1;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_ENUM_FMT, P(fdsc)), 0);
    LT_EQ(fdsc->pixelformat, V_PIX_FMT_BGR24);
    fdsc->index = 1;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_ENUM_FMT, P(fdsc)), -LX_EINVAL);

    /* VIDIOC_G_FMT & VIDIOC_TRY_FMT */
    struct t_v4l2_fmt *fmt = (struct t_v4l2_fmt *)g;
    memset(fmt, 0, sizeof *fmt);
    fmt->type = 1;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_G_FMT, P(fmt)), 0);
    LT_EQ(fmt->fmt.pix.width, 64u);
    LT_EQ(fmt->fmt.pix.height, 48u);
    LT_EQ(fmt->fmt.pix.pixelformat, V_PIX_FMT_BGR24);
    LT_EQ(fmt->fmt.pix.sizeimage, 64u * 48u * 3u);

    fmt->fmt.pix.width = 32;
    fmt->fmt.pix.height = 24;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_TRY_FMT, P(fmt)), 0);
    LT_EQ(fmt->fmt.pix.width, 32u);
    LT_EQ(fmt->fmt.pix.height, 24u);
    LT_EQ(g_open_calls, 0); /* TRY_FMT must not start camera */

    /* VIDIOC_ENUM_FRAMESIZES & VIDIOC_ENUM_FRAMEINTERVALS */
    struct t_v4l2_fsize *fs = (struct t_v4l2_fsize *)g;
    memset(fs, 0, sizeof *fs);
    fs->pixel_format = V_PIX_FMT_BGR24;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_ENUM_FRAMESIZES, P(fs)), 0);
    LT_EQ(fs->width, 64u);
    LT_EQ(fs->height, 48u);
    fs->index = 1;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_ENUM_FRAMESIZES, P(fs)), 0);
    LT_EQ(fs->width, 32u);
    LT_EQ(fs->height, 24u);
    fs->index = 2;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_ENUM_FRAMESIZES, P(fs)), -LX_EINVAL);

    struct t_v4l2_fival *fi = (struct t_v4l2_fival *)g;
    memset(fi, 0, sizeof *fi);
    fi->pixel_format = V_PIX_FMT_BGR24;
    fi->width = 32;
    fi->height = 24;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_ENUM_FRAMEINTERVALS, P(fi)), 0);
    LT_EQ(fi->num, 1u);
    LT_EQ(fi->den, 60u);
    fi->index = 1;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_ENUM_FRAMEINTERVALS, P(fi)), -LX_EINVAL);

    /* VIDIOC_QUERYCTRL returns -EINVAL cleanly */
    memset(g, 0, 0x44);
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_QUERYCTRL, P(g)), -LX_EINVAL);

    /* VIDIOC_S_FMT configures 32x24 without blocking/starting capture yet */
    memset(fmt, 0, sizeof *fmt);
    fmt->type = 1;
    fmt->fmt.pix.width = 32;
    fmt->fmt.pix.height = 24;
    fmt->fmt.pix.pixelformat = V_PIX_FMT_BGR24;
    LT_EQ(SC(T, ioctl, (uint64_t)fd, V_S_FMT, P(fmt)), 0);
    LT_EQ(g_open_calls, 0);

    /* read() lazily starts stream and delivers BGR24 frame */
    size_t fsz = 32 * 24 * 3;
    memset(g, 0, fsz);
    LT_EQ(SC(T, read, (uint64_t)fd, P(g), fsz), (int64_t)fsz);
    LT_EQ(g_open_calls, 1);
    LT_EQ(g[0], 1);
    LT_EQ(g[1], 0x55);
    LT_EQ(g[2], 0xAA);

    /* close() stops stream */
    LT_EQ(SC(T, close, (uint64_t)fd), 0);
    LT_EQ(g_close_calls, 1);

    lkd_procfs_set_v4l2(NULL);
}

int main(void)
{
    procfs_fixture();
    LT_RUN(v4l2_device_lifecycle);
    return lt_finish();
}
