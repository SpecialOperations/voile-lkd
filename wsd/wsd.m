/*
 * wsd.m - Obelisk window server spike: native arm64 Cocoa process that owns NSWindows,
 * presents client frames from shared memory through Metal, and forwards input events.
 * Wire format: wsd_protocol.h, PROTOCOL.md.
 *
 * Threading: everything runs on the main queue (AppKit + socket I/O through GCD sources), except the CoreAudio
 * calls (g_audio_queue) and the clock that reads the audio streams the device leaves unread (g_audio_clock_queue);
 * Metal completion/presented handlers and audio errors hop back to the main queue.
 * Present path: shm fd -> mmap(MAP_SHARED) -> newBufferWithBytesNoCopy -> linear MTLTexture
 * (no CPU pixel copy) -> one render pass per display-link tick into the CAMetalLayer drawable.
 *
 * Usage: wsd --dir <private-dir> [--exit-on-disconnect] [--render-percent N]
 */
#import <Cocoa/Cocoa.h>
#import <AVFoundation/AVFoundation.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <Metal/Metal.h>
#import <MetalFX/MetalFX.h>
#import <QuartzCore/QuartzCore.h>
#import <Carbon/Carbon.h> /* kVK_* */

#include <errno.h>
#include <fcntl.h>
#include <notify.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include <AudioToolbox/AudioToolbox.h>
#include <IOKit/pwr_mgt/IOPMLib.h>
#include <stdatomic.h>
#include <strings.h>
#include <IOSurface/IOSurface.h>
#include <mach/mach.h>
#include <servers/bootstrap.h>
#include <pthread.h>
#include <stdarg.h>
#include "wsd_protocol.h"



static uint64_t now_ns(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW); }

#define LOG(...) do { fprintf(stderr, "wsd: " __VA_ARGS__); fputc('\n', stderr); } while (0)

static dispatch_queue_t g_log_queue;
static BOOL g_perf_log;

static void perf_logf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void perf_logf(const char *fmt, ...) {
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (!g_log_queue) {
    fprintf(stderr, "wsd: %s\n", buf);
    return;
  }
  char *copy = strdup(buf);
  if (!copy) return;
  dispatch_async(g_log_queue, ^{
    fprintf(stderr, "wsd: %s\n", copy);
    free(copy);
  });
}

#define PERF_LOG(...) do { if (__builtin_expect(g_perf_log, 0)) perf_logf(__VA_ARGS__); } while (0)

static id<MTLDevice> g_dev;

@protocol WsdMTLDeviceSPI <NSObject>
- (id<MTLSharedEvent>)newSharedEventWithMachPort:(mach_port_t)port;
@end

extern kern_return_t bootstrap_register2(mach_port_t bp, const char *service_name, mach_port_t sp, uint64_t flags);

#define WSD_MACH_MSG_ID 0x57534450u /* 'WSDP' */
#define WSD_MACH_KIND_IOSURFACE    1u
#define WSD_MACH_KIND_SHARED_EVENT 2u
#define WSD_MACH_STASH_CAP 256
#define WSD_MACH_STASH_TTL_NS (30ULL * NSEC_PER_SEC)

struct wsd_mach_wire_msg {
  mach_msg_header_t hdr;
  mach_msg_body_t body;
  mach_msg_port_descriptor_t port_desc;
  uint32_t kind;
  uint32_t sender_pid;
  uint64_t token;
};

struct wsd_mach_stash_entry {
  pid_t sender_pid;
  uint64_t token;
  uint32_t kind;
  mach_port_t port;
  uint64_t stashed_ns;
};

static mach_port_t g_mach_recv_port = MACH_PORT_NULL;
static char g_mach_service_name[56];
static uint32_t g_mach_caps;
static dispatch_queue_t g_mach_queue;
static dispatch_source_t g_mach_src;
static pthread_mutex_t g_mach_lock = PTHREAD_MUTEX_INITIALIZER;
static struct wsd_mach_stash_entry g_mach_stash[WSD_MACH_STASH_CAP];

static void wsd_mach_dealloc_send(mach_port_t port) {
  if (port == MACH_PORT_NULL || port == MACH_PORT_DEAD) return;
  mach_port_deallocate(mach_task_self(), port);
}

static void wsd_mach_stash_clear_slot(size_t i) {
  wsd_mach_dealloc_send(g_mach_stash[i].port);
  g_mach_stash[i].sender_pid = 0;
  g_mach_stash[i].token = 0;
  g_mach_stash[i].kind = 0;
  g_mach_stash[i].port = MACH_PORT_NULL;
  g_mach_stash[i].stashed_ns = 0;
}

static void wsd_mach_stash_expire_locked(uint64_t now) {
  for (size_t i = 0; i < WSD_MACH_STASH_CAP; i++) {
    if (g_mach_stash[i].port != MACH_PORT_NULL &&
        now > g_mach_stash[i].stashed_ns &&
        now - g_mach_stash[i].stashed_ns > WSD_MACH_STASH_TTL_NS) {
      wsd_mach_stash_clear_slot(i);
    }
  }
}

static void wsd_mach_stash_put(pid_t sender_pid, uint64_t token, uint32_t kind, mach_port_t port) {
  if (sender_pid <= 0 || !token ||
      (kind != WSD_MACH_KIND_IOSURFACE && kind != WSD_MACH_KIND_SHARED_EVENT) ||
      port == MACH_PORT_NULL || port == MACH_PORT_DEAD) {
    wsd_mach_dealloc_send(port);
    return;
  }
  pthread_mutex_lock(&g_mach_lock);
  uint64_t now = now_ns();
  wsd_mach_stash_expire_locked(now);
  for (size_t i = 0; i < WSD_MACH_STASH_CAP; i++) {
    if (g_mach_stash[i].token == token && g_mach_stash[i].kind == kind &&
        g_mach_stash[i].port != MACH_PORT_NULL) {
      wsd_mach_dealloc_send(g_mach_stash[i].port);
      g_mach_stash[i].sender_pid = sender_pid;
      g_mach_stash[i].port = port;
      g_mach_stash[i].stashed_ns = now;
      pthread_mutex_unlock(&g_mach_lock);
      return;
    }
  }
  size_t idx = 0;
  BOOL found_empty = NO;
  uint64_t oldest_ns = UINT64_MAX;
  size_t oldest_idx = 0;
  for (size_t i = 0; i < WSD_MACH_STASH_CAP; i++) {
    if (g_mach_stash[i].port == MACH_PORT_NULL) {
      idx = i;
      found_empty = YES;
      break;
    }
    if (g_mach_stash[i].stashed_ns < oldest_ns) {
      oldest_ns = g_mach_stash[i].stashed_ns;
      oldest_idx = i;
    }
  }
  if (!found_empty) {
    idx = oldest_idx;
    wsd_mach_stash_clear_slot(idx);
  }
  g_mach_stash[idx].sender_pid = sender_pid;
  g_mach_stash[idx].token = token;
  g_mach_stash[idx].kind = kind;
  g_mach_stash[idx].port = port;
  g_mach_stash[idx].stashed_ns = now;
  pthread_mutex_unlock(&g_mach_lock);
}

static mach_port_t wsd_mach_stash_pop(uint64_t token, uint32_t kind) {
  if (!token || (kind != WSD_MACH_KIND_IOSURFACE && kind != WSD_MACH_KIND_SHARED_EVENT))
    return MACH_PORT_NULL;
  mach_port_t out = MACH_PORT_NULL;
  pthread_mutex_lock(&g_mach_lock);
  uint64_t now = now_ns();
  wsd_mach_stash_expire_locked(now);
  for (size_t i = 0; i < WSD_MACH_STASH_CAP; i++) {
    if (g_mach_stash[i].token == token && g_mach_stash[i].kind == kind &&
        g_mach_stash[i].port != MACH_PORT_NULL) {
      out = g_mach_stash[i].port;
      g_mach_stash[i].port = MACH_PORT_NULL;
      g_mach_stash[i].sender_pid = 0;
      g_mach_stash[i].token = 0;
      g_mach_stash[i].kind = 0;
      g_mach_stash[i].stashed_ns = 0;
      break;
    }
  }
  pthread_mutex_unlock(&g_mach_lock);
  return out;
}

static void wsd_mach_stash_purge_pid(pid_t sender_pid) {
  if (sender_pid <= 0) return;
  pthread_mutex_lock(&g_mach_lock);
  for (size_t i = 0; i < WSD_MACH_STASH_CAP; i++) {
    if (g_mach_stash[i].sender_pid == sender_pid && g_mach_stash[i].port != MACH_PORT_NULL) {
      wsd_mach_stash_clear_slot(i);
    }
  }
  pthread_mutex_unlock(&g_mach_lock);
}

static void wsd_mach_stash_purge_all(void) {
  pthread_mutex_lock(&g_mach_lock);
  for (size_t i = 0; i < WSD_MACH_STASH_CAP; i++) {
    if (g_mach_stash[i].port != MACH_PORT_NULL) {
      wsd_mach_stash_clear_slot(i);
    }
  }
  pthread_mutex_unlock(&g_mach_lock);
}

static void wsd_mach_init(void) {
  if (g_mach_recv_port != MACH_PORT_NULL) return;
  g_mach_caps = WSD_MACH_CAP_IOSURFACE;
  if (g_dev && [g_dev respondsToSelector:@selector(newSharedEventWithMachPort:)])
    g_mach_caps |= WSD_MACH_CAP_SHARED_EVENT;
  if (mach_port_allocate(mach_task_self(), MACH_PORT_RIGHT_RECEIVE, &g_mach_recv_port) != KERN_SUCCESS) {
    g_mach_recv_port = MACH_PORT_NULL;
    return;
  }
  if (mach_port_insert_right(mach_task_self(), g_mach_recv_port, g_mach_recv_port,
                             MACH_MSG_TYPE_MAKE_SEND) != KERN_SUCCESS) {
    mach_port_mod_refs(mach_task_self(), g_mach_recv_port, MACH_PORT_RIGHT_RECEIVE, -1);
    g_mach_recv_port = MACH_PORT_NULL;
    return;
  }
  snprintf(g_mach_service_name, sizeof(g_mach_service_name), "com.obelisk.wsd.mach.%d", (int)getpid());
  kern_return_t kr = bootstrap_register2(bootstrap_port, g_mach_service_name, g_mach_recv_port, 0);
  if (kr != KERN_SUCCESS) {
    LOG("bootstrap_register2(%s) failed: 0x%x (Mach port fast path disabled)", g_mach_service_name, kr);
    g_mach_service_name[0] = '\0';
    mach_port_deallocate(mach_task_self(), g_mach_recv_port);
    mach_port_mod_refs(mach_task_self(), g_mach_recv_port, MACH_PORT_RIGHT_RECEIVE, -1);
    g_mach_recv_port = MACH_PORT_NULL;
    return;
  }
  g_mach_queue = dispatch_queue_create("wsd.mach.recv", DISPATCH_QUEUE_SERIAL);
  g_mach_src = dispatch_source_create(DISPATCH_SOURCE_TYPE_MACH_RECV, g_mach_recv_port, 0, g_mach_queue);
  dispatch_source_set_event_handler(g_mach_src, ^{
    const mach_msg_option_t rcv_opts = MACH_RCV_MSG | MACH_RCV_TIMEOUT |
                                     MACH_RCV_TRAILER_TYPE(MACH_MSG_TRAILER_FORMAT_0) |
                                     MACH_RCV_TRAILER_ELEMENTS(MACH_RCV_TRAILER_AUDIT);
    const uid_t my_uid = getuid();
    for (;;) {
      union {
        struct wsd_mach_wire_msg msg;
        uint8_t raw[1024];
      } buf;
      memset(&buf, 0, sizeof(buf));
      mach_msg_return_t mr = mach_msg(&buf.msg.hdr, rcv_opts, 0,
                                      sizeof(buf), g_mach_recv_port, 0, MACH_PORT_NULL);
      if (mr == MACH_RCV_TIMED_OUT) break;
      if (mr != KERN_SUCCESS) {
        LOG("mach_msg recv error 0x%x", mr);
        break;
      }
      size_t trailer_off = round_msg(buf.msg.hdr.msgh_size);
      mach_msg_audit_trailer_t trailer;
      BOOL trailer_ok = NO;
      if (trailer_off <= sizeof(buf) && sizeof(buf) - trailer_off >= sizeof(trailer)) {
        memcpy(&trailer, buf.raw + trailer_off, sizeof(trailer));
        trailer_ok = (trailer.msgh_trailer_type == MACH_MSG_TRAILER_FORMAT_0 &&
                      trailer.msgh_trailer_size >= sizeof(trailer));
      }
      uid_t sender_euid = trailer_ok ? (uid_t)trailer.msgh_audit.val[1] : (uid_t)-1;
      pid_t audit_pid = trailer_ok ? (pid_t)trailer.msgh_audit.val[5] : -1;
      if (trailer_ok && sender_euid == my_uid && audit_pid > 0 &&
          buf.msg.hdr.msgh_id == WSD_MACH_MSG_ID &&
          (buf.msg.hdr.msgh_bits & MACH_MSGH_BITS_COMPLEX) &&
          buf.msg.hdr.msgh_size >= sizeof(struct wsd_mach_wire_msg) &&
          buf.msg.body.msgh_descriptor_count == 1 &&
          buf.msg.port_desc.type == MACH_MSG_PORT_DESCRIPTOR &&
          buf.msg.port_desc.disposition == MACH_MSG_TYPE_PORT_SEND &&
          (buf.msg.kind == WSD_MACH_KIND_IOSURFACE || buf.msg.kind == WSD_MACH_KIND_SHARED_EVENT)) {
        mach_port_t got = buf.msg.port_desc.name;
        buf.msg.hdr.msgh_bits &= ~MACH_MSGH_BITS_COMPLEX;
        mach_msg_destroy(&buf.msg.hdr);
        wsd_mach_stash_put(audit_pid, buf.msg.token, buf.msg.kind, got);
      } else {
        mach_msg_destroy(&buf.msg.hdr);
      }
    }
  });
  dispatch_resume(g_mach_src);
  LOG("mach service registered: %s (caps=0x%x)", g_mach_service_name, g_mach_caps);
}

static id<MTLCommandQueue> g_queue;
static id<MTLRenderPipelineState> g_pipe;
static BOOL g_exit_on_disconnect;
typedef struct { double x, y; } WsdScale; /* pixels per point on each axis, see scale_at() */
static int g_render_percent = 100; /* --render-percent, 1 to 100 (PROTOCOL.md, "Render percent") */
static double g_render_fraction;
static BOOL g_spatial_upscale;
static double g_metalfx_output_scale = 0.0;
typedef NS_ENUM(NSInteger, WsdFrameGenMode) {
  WsdFrameGenModeAdaptive = 0,
  WsdFrameGenModeForce = 1,
  WsdFrameGenModeOff = 2,
};
static WsdFrameGenMode g_frame_gen_mode = WsdFrameGenModeAdaptive;
static BOOL g_frame_gen;
static BOOL g_frame_gen_force;
static double g_gpuSchedWaitEmaNs;
static BOOL g_gpuSchedWaitInit;
static double g_gpuFenceWaitEmaNs;
static BOOL g_gpuFenceWaitInit;

static void reset_overlay_gpu_wait_emas(void) {
  g_gpuSchedWaitEmaNs = 0.0;
  g_gpuSchedWaitInit = NO;
  g_gpuFenceWaitEmaNs = 0.0;
  g_gpuFenceWaitInit = NO;
}
static BOOL g_voice_processing;
static BOOL g_headless;
static BOOL g_low_latency;
static BOOL g_immediate_present = YES;
static BOOL g_immediate_present_env_off;
static BOOL g_present_immediate_env;
static BOOL g_display_sync_disabled;
static int g_frame_rate_cap = -1; /* -1 unset, 0 uncapped, >0 Hz cap */
static NSUInteger g_overlay_max_drawables = 3;

static BOOL should_disable_display_sync(void) {
  return g_frame_rate_cap == 0 || g_present_immediate_env || g_display_sync_disabled;
}
static const uint32_t kHeadlessWidth = 320;
static const uint32_t kHeadlessHeight = 180;
static uint32_t g_mode_width_px, g_mode_height_px; /* SET_DISPLAY_MODE: the size a game switched the display to, 0: that side is not lowered */
static __weak id g_mode_owner;          /* the client that set it, which takes it back when it goes (a WsdClient) */
static BOOL g_injecting;       /* set while DEBUG_INJECT feeds synthetic events */
static BOOL g_relative_global; /* CGAssociateMouseAndMouseCursorPosition(false) in effect */
static BOOL g_cursor_hide_wanted; /* the client asked for no cursor (WSD_CURSOR_VISIBLE 0) */
static int g_cursor_hidden;       /* [NSCursor hide] in effect */
static NSMutableSet *g_clients;
static NSInteger g_clipboard_change_count = -1;
static BOOL g_caps_told;           /* the Caps Lock state the clients were brought to (-syncCapsLock:) */
static NSTimeInterval g_warp_time; /* uptime of the last CURSOR_WARP: the mouse moves queued before it are dropped */
/* The jump of the last CURSOR_WARP, in points, until the first mouse move after it, zero for none: macOS reports the
 * warp in that move's delta (SDL's Cocoa backend and Wine's Mac driver make up for it too), and -motion: takes it out,
 * unless that would make the delta larger (a move that did not carry it). A game that centers the pointer and then
 * turns on relative mode took the jump for a mouse movement (Killing Floor on entering a map: a warp from (1847,227)
 * to (1284,739), then a first delta of (-563,512), and it looked straight down or up). wsd sees the moves through its
 * key window only, so the jump waits only while the window that was key at the warp stays key
 * (-windowDidResignKey:): after Cmd-Tab the move that carried it went to another app, and taking it out of a later
 * one turned the camera the wrong way. However late the first move comes, it carries the jump (a game centers the
 * pointer while a map loads), and turning relative mode on does not change which move that is. */
static CGPoint g_warp_jump;
static uint64_t g_hide_gen;        /* the generation of the last -hideSoon, never 0 */
static NSCursor *g_cursor;         /* the cursor over the windows (CURSOR_SET), nil for the arrow */
static BOOL g_ever_active;         /* wsd has been the active app since it started */
static BOOL g_terminate_pending;   /* a logout, restart or shutdown waits for the clients to leave */
static id<NSObject> g_app_nap_off;  /* the activity that keeps App Nap off for as long as wsd runs */

/* A window holding the pointer that shows no new frame for this long gives it back (see -checkStalled:). */
#define STALL_NS (5 * NSEC_PER_SEC)

static void restore_input_state(void) {
  if (g_relative_global) {
    CGAssociateMouseAndMouseCursorPosition(true);
    g_relative_global = NO;
  }
  g_cursor_hide_wanted = NO;
  while (g_cursor_hidden > 0) {
    [NSCursor unhide];
    g_cursor_hidden--;
  }
}

static NSString *const kShader =
    @"#include <metal_stdlib>\n"
     "using namespace metal;\n"
     "struct VO { float4 pos [[position]]; float2 uv; };\n"
     "vertex VO vmain(uint vid [[vertex_id]]) {\n"
     "  float2 p = float2((vid << 1) & 2, vid & 2);\n"
     "  VO o; o.pos = float4(p * 2.0 - 1.0, 0.0, 1.0); o.uv = float2(p.x, 1.0 - p.y); return o; }\n"
     "fragment float4 fmain(VO in [[stage_in]], texture2d<float> t [[texture(0)]]) {\n"
     "  constexpr sampler s(filter::linear, address::clamp_to_edge);\n"
     "  return t.sample(s, in.uv); }\n";

@class WsdClient;

@interface WsdBuffer : NSObject
@property uint32_t bufferId, width, height, stride, format;
@property BOOL detached; /* BUFFER_DETACH received: never redisplayed */
@property uint8_t *cpu;   /* CPU view of the shared pixels (first pixel), for the latency probe */
@property(strong) id<MTLTexture> texture;
@property(nonatomic, assign) IOSurfaceRef surface;
@end
@implementation WsdBuffer
- (void)dealloc {
  if (_surface) { CFRelease(_surface); _surface = NULL; }
}
@end

/* Input latency probe (test only, WSD_LATENCY_PROBE=1 or the first DEBUG_INPUT): a DEBUG_INPUT arms it; every overlay frame received after that
 * is compared on a coarse luminance grid with the frame received just before the input. The first frame whose
 * difference rises clearly above the frame-to-frame noise is the game's visible reaction. Times use now_ns(), which is
 * also the guest CLOCK_MONOTONIC under LKD, so submit times from nptunix are on the same clock. */
#define PROBE_GX 48
#define PROBE_GY 27
static BOOL g_probe_enabled;
static uint64_t g_probe_t0;
static int g_probe_frames, g_probe_reacted;
static float g_probe_base[PROBE_GX * PROBE_GY], g_probe_last[PROBE_GX * PROBE_GY];
static BOOL g_probe_have_last;
static double g_probe_noise;

static void probe_signature(WsdBuffer *b, float *sig) {
  const uint8_t *cpu = b.cpu;
  uint32_t w = b.width, h = b.height, stride = b.stride;
  if (!cpu || !w || !h) return;
  for (int gy = 0; gy < PROBE_GY; gy++) {
    uint32_t y0 = (uint32_t)((gy + 0.5) * h / PROBE_GY);
    uint32_t y1 = y0 + 2, y2 = y0 + 4, y3 = y0 + 6;
    const uint8_t *r0 = cpu + (size_t)MIN(y0, h - 1) * stride;
    const uint8_t *r1 = cpu + (size_t)MIN(y1, h - 1) * stride;
    const uint8_t *r2 = cpu + (size_t)MIN(y2, h - 1) * stride;
    const uint8_t *r3 = cpu + (size_t)MIN(y3, h - 1) * stride;
    for (int gx = 0; gx < PROBE_GX; gx++) {
      uint32_t x0 = (uint32_t)((gx + 0.5) * w / PROBE_GX);
      float acc = 0;
      for (int dx = 0; dx < 4; dx++) {
        size_t off = (size_t)MIN(x0 + (uint32_t)dx * 2, w - 1) * 4;
        acc += r0[off] + r0[off + 1] + r0[off + 2];
        acc += r1[off] + r1[off + 1] + r1[off + 2];
        acc += r2[off] + r2[off + 1] + r2[off + 2];
        acc += r3[off] + r3[off + 1] + r3[off + 2];
      }
      sig[gy * PROBE_GX + gx] = acc / 48.0f;
    }
  }
}

static double probe_diff(const float *a, const float *b) {
  double s = 0;
  for (int i = 0; i < PROBE_GX * PROBE_GY; i++) s += fabs(a[i] - b[i]);
  return s / (PROBE_GX * PROBE_GY);
}

static void probe_arm(const char *what) {
  if (!g_probe_enabled) return;
  g_probe_t0 = now_ns();
  g_probe_frames = 0;
  g_probe_reacted = 0;
  memcpy(g_probe_base, g_probe_last, sizeof(g_probe_base));
  fprintf(stderr, "wsd: probe: armed by %s at %llu (noise %.2f)\n", what, (unsigned long long)g_probe_t0, g_probe_noise);
}

static void probe_frame(WsdBuffer *b, uint64_t client_ns, uint64_t rx_ns) {
  if (!g_probe_enabled || !b.cpu) return;
  float sig[PROBE_GX * PROBE_GY];
  probe_signature(b, sig);
  double dprev = g_probe_have_last ? probe_diff(sig, g_probe_last) : 0;
  if (g_probe_t0 && g_probe_frames < 40) {
    double dbase = probe_diff(sig, g_probe_base);
    double thr = MAX(4 * g_probe_noise, 1.5);
    g_probe_frames++;
    BOOL react = !g_probe_reacted && dbase > thr;
    if (react) g_probe_reacted = 1;
    fprintf(stderr, "wsd: probe: frame %d submit %+.1f ms received %+.1f ms diff %.2f (prev %.2f, thr %.2f)%s\n",
            g_probe_frames, ((double)client_ns - (double)g_probe_t0) / 1e6, ((double)rx_ns - (double)g_probe_t0) / 1e6,
            dbase, dprev, thr, react ? " REACT" : "");
    if (g_probe_frames == 40) g_probe_t0 = 0;
  } else {
    g_probe_noise = g_probe_have_last ? 0.9 * g_probe_noise + 0.1 * dprev : 0;
  }
  memcpy(g_probe_last, sig, sizeof(sig));
  g_probe_have_last = YES;
}

static int g_ime_source = -1; /* unknown until the first eligible key after an input source change */
static BOOL g_ime_disabled;

/* The menu override belongs to one window. It never overrides the client's opt-out. */
enum { InputAutomatic, InputUnlocked, InputRawKeys };

@interface WsdView : NSView <NSTextInputClient, NSMenuItemValidation> {
  NSString *_preedit;
  NSRange _selection;
  NSMutableIndexSet *_imeKeys;
  NSPoint _lastClick;
  BOOL _hasClick, _plainKey, _rawKey, _imeUpdated;
  NSInteger _inputMode;
}
@property BOOL imeEnabled, imeOpen, hasImeRect;
@property NSRect imeRectPx;
- (void)cancelComposition;
- (void)resetTextFocus;
- (BOOL)manualTextInput;
@property(weak) id owner; /* WsdWindow */
@end

/* Wine draws the frame of most game windows itself, so they are created borderless; a borderless NSWindow refuses
 * key and main status by default and then never receives keyboard events (2026-10-03: Rocket League got no keys
 * from the real keyboard, key=0 in every window state, while injected events sent to the window directly worked). */
@interface WsdNSWindow : NSWindow
/* WSD_STYLE_NOACTIVATE (WS_EX_NOACTIVATE): a click on the window leaves the keyboard where it was */
@property BOOL noActivate;
@end
@implementation WsdNSWindow
- (BOOL)canBecomeKeyWindow { return !self.noActivate; }
- (BOOL)canBecomeMainWindow { return !self.noActivate; }
@end

@interface WsdWindow : NSObject <NSWindowDelegate>
@property uint32_t windowId;
@property(weak) WsdClient *client;
@property(strong) NSWindow *window;
@property(strong) WsdView *view;
@property(strong) CAMetalLayer *layer;
@property(strong) CADisplayLink *link;
@property(strong) id<MTLFXSpatialScaler> spatialScaler;
@property(strong) id<MTLTexture> spatialInput, spatialOutput;
@property NSUInteger spatialWidth, spatialHeight, spatialOutputWidth, spatialOutputHeight;
@property NSUInteger spatialPresented;
@property uint64_t spatialGpuSumNs;
@property uint32_t spatialGpuCount;
@property MTLPixelFormat spatialFormat;
@property BOOL spatialDirectInput;
@property(strong) id fgInterpolator; /* id<MTLFXFrameInterpolator> on macOS 26+ */
@property(strong) id<MTLTexture> fgHistory0, fgHistory1, fgOutput;
@property NSUInteger fgWidth, fgHeight;
@property MTLPixelFormat fgFormat;
@property int fgCurSlot;
@property BOOL fgHasHistory, fgResetHistory, fgRealPending, fgActive;
@property int fgSlowStreak, fgDisengageStreak;
@property uint64_t fgLastFrameNs, fgLastClientNs, fgSmoothIntervalNs, fgInterpTickNs, fgCooldownUntilNs;
@property NSUInteger fgPresented;
@property uint64_t fgGpuSumNs;
@property double fgGpuEmaNs;
@property uint32_t fgGpuCount;
@property uint64_t occludedDrainNs;
@property BOOL occludedTimerPending;
/* pending (mailbox) frame */
@property(strong) WsdBuffer *pendingBuffer;
/* last encoded buffer, shown again (without events) when its frame was never displayed, e.g. the first frame
 * after WINDOW_SHOW of a window that is not yet on screen, while the client has nothing newer to present */
@property(strong) WsdBuffer *lastBuffer;
@property BOOL redisplay;
@property int redisplayTries;
@property uint64_t pendingSerial, pendingClientNs, pendingReceivedNs;
@property(strong) id<MTLSharedEvent> pendingWaitEvent, pendingSignalEvent;
@property uint64_t pendingWaitValue, pendingSignalValue;
@property int unpresentedDrawables;
@property int inFlightGpuBuffers;
@property uint32_t replaced, nPresented, nZero;
/* present interval statistics (logged every 120 shown frames per plane) */
@property uint64_t statLastNs, statSumNs, statMaxNs, statMinNs;
@property uint32_t statCount;
@property BOOL relative, clip, fullscreen, transitioning;
@property BOOL nativeFullscreen, nativeFullscreenTransition, clientFullscreen, hasSavedStyle;
@property BOOL directScanout, presentationHidden;
/* the generation of a hide waiting HIDE_DELAY_NS for a show that would cancel it (-hideSoon), 0 for none */
@property uint64_t pendingHide;
/* visible as the client sees it: on screen, and no hide waiting */
@property(readonly) BOOL shown;
@property NSRect clipPx;
/* when the window last showed a new frame on either plane, and whether it has held the pointer without one for
 * STALL_NS since (the pointer and the cursor are then the user's) */
@property uint64_t shownNs;
@property BOOL stalled;
/* overlay plane (PRESENT_REGION, e.g. a D3D swapchain in the client area): a WsdWindow without an NSWindow of its
 * own, whose layer is a sublayer of the view's layer (or promoted to the root CAMetalLayer in directScanout mode) */
@property(strong) WsdWindow *overlay;
@property(strong) CAMetalLayer *overlaySublayer;
@property BOOL isOverlay;
@property(weak) WsdWindow *base; /* an overlay's window */
/* the overlay plane was removed and the base plane has shown no frame since (-pointerScale) */
@property BOOL overlayGone;
@property NSRect overlayPx;
@property NSRect savedFrame;
@property NSWindowStyleMask savedStyle;
/* WINDOW_MINIMIZE ordered it out (no minimize button, so not in the Dock): it shows again when restored */
@property BOOL minimizedOut;
@property BOOL topmost; /* WSD_STYLE_TOPMOST (HWND_TOPMOST): above the windows that are not */
/* the mac keycodes the client was last told are down */
@property(strong) NSMutableIndexSet *heldKeys;
- (void)sendEvent:(uint32_t)type payload:(const void *)p len:(uint32_t)n extra:(NSData *)extra;
- (void)noteKey:(uint32_t)code down:(BOOL)down;
- (NSWindowLevel)levelForActive:(BOOL)active;
- (WsdScale)clientScale;
- (WsdScale)pointerScale;
- (CGPoint)screenPointForPixel:(NSPoint)px;
- (BOOL)floatsForActive:(BOOL)active;
- (void)orderInFront:(BOOL)activate;
- (void)syncCapsLock:(BOOL)on;
- (void)fitScreen:(BOOL)rescaled;
- (void)keepPixelsFromScale:(WsdScale)old;
@end

static __weak WsdWindow *g_focus_wanted; /* WINDOW_FOCUS while wsd was not active: made key once it is */

/* How long a started output stream waits for its device before the clock reads its ring: longer than a device that
 * is ready takes to start a unit, shorter than a game waits for its sound to move (see audio_clock_tick). */
#define AUDIO_PATIENCE_NS (100 * NSEC_PER_MSEC)

/* Audio output stream (WSD_AUDIO_*): one default-output AudioUnit per stream, whose render callback reads the
 * client's shared ring directly (no copy in between, no message per buffer). CoreAudio converts the client format
 * and rate to the device and mixes the streams. */
struct wsd_audio_rt {
  struct wsd_audio_ring *ring;
  uint8_t *data;
  uint32_t ring_frames, frame_bytes;
  uint8_t silence;
  _Atomic int running;
  /* output streams only: what the clock needs to read the ring while the device does not (audio_clock_tick) */
  uint32_t rate;
  _Atomic uint64_t pulled_ns;   /* when the device last read the ring, or when the stream started */
  _Atomic uint64_t patience_ns; /* how long after that the clock leaves the ring to the device */
  uint64_t clock_ns;            /* on g_audio_clock_queue: up to when the clock has read the ring */
  /* input streams only */
  AudioComponentInstance unit; /* the callback pulls the captured frames from it */
  AudioConverterRef conv;      /* device float frames to the client's rate, channels and sample format */
  uint32_t channels, dev_channels, scratch_frames, out_frames;
  float *scratch;              /* one render of the device */
  uint8_t *out;                /* what conv made of it, in the client's format */
};

/* Pull up to `want` frames from an output stream's ring into `dst` (at least `want * rt->frame_bytes`),
 * padding any shortfall with `rt->silence`. Returns the number of real frames pulled (0 if stopped or empty). */
static uint32_t audio_ring_pull(struct wsd_audio_rt *rt, uint8_t *dst, uint32_t want) {
  uint32_t got = 0;
  if (atomic_load_explicit(&rt->running, memory_order_acquire)) {
    _Atomic uint64_t *wp = (_Atomic uint64_t *)&rt->ring->write_frames, *rp = (_Atomic uint64_t *)&rt->ring->read_frames;
    /* the device reads the ring again: the clock waits three of its renders, at least AUDIO_PATIENCE_NS */
    uint64_t renders = 3 * (uint64_t)want * NSEC_PER_SEC / rt->rate;
    atomic_store_explicit(&rt->patience_ns, renders > AUDIO_PATIENCE_NS ? renders : AUDIO_PATIENCE_NS, memory_order_relaxed);
    atomic_store_explicit(&rt->pulled_ns, now_ns(), memory_order_release);
    uint64_t w = atomic_load_explicit(wp, memory_order_acquire), r = atomic_load_explicit(rp, memory_order_acquire);
    uint64_t avail = w > r ? w - r : 0;
    if (avail > rt->ring_frames) avail = rt->ring_frames; /* a misbehaving client cannot make us read out of range */
    got = avail < want ? (uint32_t)avail : want;
    for (uint32_t done = 0; done < got;) {
      uint32_t pos = (uint32_t)((r + done) % rt->ring_frames), n = rt->ring_frames - pos;
      if (n > got - done) n = got - done;
      memcpy(dst + (size_t)done * rt->frame_bytes, rt->data + (size_t)pos * rt->frame_bytes, (size_t)n * rt->frame_bytes);
      done += n;
    }
    /* fails when the clock read the ring meanwhile, on its last turn: its position stands */
    atomic_compare_exchange_strong_explicit(rp, &r, r + got, memory_order_release, memory_order_relaxed);
    if (got < want) rt->ring->underrun_frames += want - got;
  }
  if (got < want) memset(dst + (size_t)got * rt->frame_bytes, rt->silence, (size_t)(want - got) * rt->frame_bytes);
  return got;
}

static void audio_ring_push(struct wsd_audio_rt *rt, const uint8_t *src, uint32_t got) {
  _Atomic uint64_t *wp = (_Atomic uint64_t *)&rt->ring->write_frames, *rp = (_Atomic uint64_t *)&rt->ring->read_frames;
  uint64_t w = atomic_load_explicit(wp, memory_order_relaxed), r = atomic_load_explicit(rp, memory_order_acquire);
  uint64_t used = w > r ? w - r : 0;
  uint32_t space = used >= rt->ring_frames ? 0 : (uint32_t)(rt->ring_frames - used), n = got < space ? got : space;
  for (uint32_t done = 0; done < n;) {
    uint32_t pos = (uint32_t)((w + done) % rt->ring_frames), k = rt->ring_frames - pos;
    if (k > n - done) k = n - done;
    memcpy(rt->data + (size_t)pos * rt->frame_bytes, src + (size_t)done * rt->frame_bytes, (size_t)k * rt->frame_bytes);
    done += k;
  }
  atomic_store_explicit(wp, w + n, memory_order_release);
  if (n < got) rt->ring->underrun_frames += got - n; /* the client did not read: these frames are lost */
}

static OSStatus audio_render(void *ref, AudioUnitRenderActionFlags *flags, const AudioTimeStamp *ts, UInt32 bus,
                             UInt32 frames, AudioBufferList *io) {
  struct wsd_audio_rt *rt = ref;
  (void)ts; (void)bus;
  uint32_t got = audio_ring_pull(rt, io->mBuffers[0].mData, frames);
  if (got == 0 && flags) *flags |= kAudioUnitRenderAction_OutputIsSilence;
  return noErr;
}

/* Audio input stream (WSD_AUDIO_OPEN_INPUT): the default input device through an AUHAL unit at the device's own rate
 * (AUHAL's rate conversion fails to render once the rates differ). The callback renders the device's interleaved float
 * frames, an AudioConverter turns them into the client's rate, channels and sample format, and they are published in the
 * client's ring. */
struct wsd_capture_feed { struct wsd_audio_rt *rt; uint32_t frames; int given; };

static OSStatus capture_feed(AudioConverterRef c, UInt32 *packets, AudioBufferList *io,
                             AudioStreamPacketDescription **desc, void *ref) {
  struct wsd_capture_feed *f = ref;
  (void)c; (void)desc;
  if (f->given) { *packets = 0; return 1; } /* the converter returns this once it has used the render */
  f->given = 1;
  *packets = f->frames;
  io->mBuffers[0].mNumberChannels = f->rt->dev_channels;
  io->mBuffers[0].mDataByteSize = f->frames * f->rt->dev_channels * (UInt32)sizeof(float);
  io->mBuffers[0].mData = f->rt->scratch;
  return noErr;
}

static OSStatus audio_capture(void *ref, AudioUnitRenderActionFlags *flags, const AudioTimeStamp *ts, UInt32 bus,
                              UInt32 frames, AudioBufferList *unused) {
  struct wsd_audio_rt *rt = ref;
  (void)unused;
  if (!atomic_load_explicit(&rt->running, memory_order_acquire) || frames > rt->scratch_frames) return noErr;
  AudioBufferList in = {1, {{rt->dev_channels, frames * rt->dev_channels * (UInt32)sizeof(float), rt->scratch}}};
  OSStatus e = AudioUnitRender(rt->unit, flags, ts, bus, frames, &in);
  if (e != noErr) return e;
  struct wsd_capture_feed feed = {rt, frames, 0};
  UInt32 got = rt->out_frames;
  AudioBufferList out = {1, {{rt->channels, got * rt->frame_bytes, rt->out}}};
  AudioConverterFillComplexBuffer(rt->conv, capture_feed, &feed, &got, &out, NULL);
  audio_ring_push(rt, rt->out, got);
  return noErr;
}

/* Shared VoiceProcessingIO audio hub (--voice-processing / WSD_VOICE_PROCESSING / WsdVoiceProcessing):
 * Routes all game playback through Bus 0 (stereo float32) and captures the mic from Bus 1 (mono float32) on a
 * single kAudioUnitSubType_VoiceProcessingIO unit. Because Bus 0 carries the game's speaker output, Apple's
 * hardware-tuned Acoustic Echo Cancellation (AEC) subtracts speaker audio (including other players' voices and
 * music) from the microphone, and macOS enables the per-app Control Center Mic Mode picker (Voice Isolation). */
#define WSD_VPIO_MAX_SLOTS 64
#define WSD_VPIO_MAX_FRAMES 4096

struct wsd_vpio_slot {
  _Atomic(struct wsd_audio_rt *) rt;
  _Atomic int active; /* 1 while real-time callbacks may access rt; 0 when detaching */
  _Atomic int busy;   /* count of callbacks currently reading/writing this slot */
};

static struct {
  AudioComponentInstance unit; /* on g_audio_queue only (valid while any callback runs) */
  uint32_t rate;               /* hardware sample rate (typically 48000 Hz) */
  uint32_t scratch_frames;
  float *in_scratch;           /* Bus 1 mono float32 capture buffer */
  float *mix_scratch;          /* Bus 0 per-stream stereo float32 mix scratch buffer */
  int attached;                /* open WsdAudio streams attached to this hub (on g_audio_queue) */
  int started;                 /* started WsdAudio streams (on g_audio_queue) */
  struct wsd_vpio_slot out_slots[WSD_VPIO_MAX_SLOTS];
  struct wsd_vpio_slot in_slots[WSD_VPIO_MAX_SLOTS];
} g_vpio;

struct wsd_vpio_out_feed { struct wsd_audio_rt *rt; uint32_t got; };

static OSStatus vpio_out_feed(AudioConverterRef c, UInt32 *packets, AudioBufferList *io,
                              AudioStreamPacketDescription **desc, void *ref) {
  struct wsd_vpio_out_feed *f = ref;
  struct wsd_audio_rt *rt = f->rt;
  (void)c; (void)desc;
  uint32_t want = *packets;
  if (want > rt->out_frames) want = rt->out_frames;
  f->got += audio_ring_pull(rt, rt->out, want);
  *packets = want;
  io->mBuffers[0].mNumberChannels = rt->channels;
  io->mBuffers[0].mDataByteSize = want * rt->frame_bytes;
  io->mBuffers[0].mData = rt->out;
  return noErr;
}

static OSStatus vpio_render(void *ref, AudioUnitRenderActionFlags *flags, const AudioTimeStamp *ts, UInt32 bus,
                            UInt32 frames, AudioBufferList *io) {
  (void)ref; (void)ts; (void)bus;
  float *dst = io->mBuffers[0].mData;
  uint32_t samples = frames * 2;
  memset(dst, 0, (size_t)samples * sizeof(float));
  if (frames > g_vpio.scratch_frames) {
    if (flags) *flags |= kAudioUnitRenderAction_OutputIsSilence;
    return noErr;
  }
  int mixed = 0;
  for (int i = 0; i < WSD_VPIO_MAX_SLOTS; i++) {
    if (!atomic_load_explicit(&g_vpio.out_slots[i].active, memory_order_acquire)) continue;
    atomic_fetch_add_explicit(&g_vpio.out_slots[i].busy, 1, memory_order_acq_rel);
    if (!atomic_load_explicit(&g_vpio.out_slots[i].active, memory_order_acquire)) {
      atomic_fetch_sub_explicit(&g_vpio.out_slots[i].busy, 1, memory_order_release);
      continue;
    }
    struct wsd_audio_rt *rt = atomic_load_explicit(&g_vpio.out_slots[i].rt, memory_order_acquire);
    if (rt && atomic_load_explicit(&rt->running, memory_order_acquire)) {
      uint32_t got = 0;
      if (!rt->conv) {
        got = audio_ring_pull(rt, (uint8_t *)g_vpio.mix_scratch, frames);
      } else {
        struct wsd_vpio_out_feed feed = {rt, 0};
        UInt32 out_f = frames;
        AudioBufferList abl = {1, {{2, frames * 2 * (UInt32)sizeof(float), g_vpio.mix_scratch}}};
        if (AudioConverterFillComplexBuffer(rt->conv, vpio_out_feed, &feed, &out_f, &abl, NULL) == noErr) {
          if (out_f < frames)
            memset(g_vpio.mix_scratch + out_f * 2, 0, (size_t)(frames - out_f) * 2 * sizeof(float));
          got = feed.got;
        }
      }
      if (got > 0) {
        if (mixed == 0) {
          memcpy(dst, g_vpio.mix_scratch, (size_t)samples * sizeof(float));
        } else {
          for (uint32_t k = 0; k < samples; k++) dst[k] += g_vpio.mix_scratch[k];
        }
        mixed++;
      }
    }
    atomic_fetch_sub_explicit(&g_vpio.out_slots[i].busy, 1, memory_order_release);
  }
  if (mixed > 1) {
    for (uint32_t k = 0; k < samples; k++) {
      if (dst[k] > 1.0f) dst[k] = 1.0f;
      else if (dst[k] < -1.0f) dst[k] = -1.0f;
    }
  }
  if (mixed == 0 && flags) *flags |= kAudioUnitRenderAction_OutputIsSilence;
  return noErr;
}

struct wsd_vpio_in_feed { float *src; uint32_t frames; int given; };

static OSStatus vpio_in_feed(AudioConverterRef c, UInt32 *packets, AudioBufferList *io,
                             AudioStreamPacketDescription **desc, void *ref) {
  struct wsd_vpio_in_feed *f = ref;
  (void)c; (void)desc;
  if (f->given) { *packets = 0; return 1; }
  f->given = 1;
  *packets = f->frames;
  io->mBuffers[0].mNumberChannels = 1;
  io->mBuffers[0].mDataByteSize = f->frames * (UInt32)sizeof(float);
  io->mBuffers[0].mData = f->src;
  return noErr;
}

static OSStatus vpio_capture(void *ref, AudioUnitRenderActionFlags *flags, const AudioTimeStamp *ts, UInt32 bus,
                             UInt32 frames, AudioBufferList *unused) {
  (void)ref; (void)unused;
  if (!g_vpio.unit || frames > g_vpio.scratch_frames) return noErr;
  AudioBufferList in = {1, {{1, frames * (UInt32)sizeof(float), g_vpio.in_scratch}}};
  OSStatus e = AudioUnitRender(g_vpio.unit, flags, ts, bus, frames, &in);
  if (e != noErr) return e;
  for (int i = 0; i < WSD_VPIO_MAX_SLOTS; i++) {
    if (!atomic_load_explicit(&g_vpio.in_slots[i].active, memory_order_acquire)) continue;
    atomic_fetch_add_explicit(&g_vpio.in_slots[i].busy, 1, memory_order_acq_rel);
    if (!atomic_load_explicit(&g_vpio.in_slots[i].active, memory_order_acquire)) {
      atomic_fetch_sub_explicit(&g_vpio.in_slots[i].busy, 1, memory_order_release);
      continue;
    }
    struct wsd_audio_rt *rt = atomic_load_explicit(&g_vpio.in_slots[i].rt, memory_order_acquire);
    if (rt && atomic_load_explicit(&rt->running, memory_order_acquire)) {
      if (!rt->conv) {
        audio_ring_push(rt, (const uint8_t *)g_vpio.in_scratch, frames);
      } else {
        struct wsd_vpio_in_feed feed = {g_vpio.in_scratch, frames, 0};
        UInt32 got = rt->out_frames;
        AudioBufferList out = {1, {{rt->channels, got * rt->frame_bytes, rt->out}}};
        AudioConverterFillComplexBuffer(rt->conv, vpio_in_feed, &feed, &got, &out, NULL);
        if (got > 0) audio_ring_push(rt, rt->out, got);
      }
    }
    atomic_fetch_sub_explicit(&g_vpio.in_slots[i].busy, 1, memory_order_release);
  }
  return noErr;
}

static AudioDeviceID default_input_device(void) {
  AudioDeviceID dev = kAudioObjectUnknown;
  UInt32 size = sizeof(dev);
  AudioObjectPropertyAddress addr = {kAudioHardwarePropertyDefaultInputDevice, kAudioObjectPropertyScopeGlobal,
                                     kAudioObjectPropertyElementMain};
  if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &addr, 0, NULL, &size, &dev) != noErr) {
    return kAudioObjectUnknown;
  }
  return dev;
}

static BOOL audio_device_is_virtual_vr_mic(AudioDeviceID dev) {
  if (dev == kAudioObjectUnknown) return NO;
  AudioObjectPropertyAddress addr = {kAudioDevicePropertyDeviceUID, kAudioObjectPropertyScopeGlobal,
                                     kAudioObjectPropertyElementMain};
  CFStringRef uid = NULL;
  UInt32 size = sizeof(uid);
  if (AudioObjectGetPropertyData(dev, &addr, 0, NULL, &size, &uid) != noErr || !uid) return NO;
  BOOL match = CFEqual(uid, CFSTR("ObeliskVRMic_UID")) || CFEqual(uid, CFSTR("VRminMic_UID"));
  CFRelease(uid);
  return match;
}

static BOOL audio_device_has_input(AudioDeviceID dev) {
  AudioObjectPropertyAddress addr = {kAudioDevicePropertyStreamConfiguration, kAudioDevicePropertyScopeInput,
                                     kAudioObjectPropertyElementMain};
  UInt32 size = 0;
  if (AudioObjectGetPropertyDataSize(dev, &addr, 0, NULL, &size) != noErr || size == 0) return NO;
  AudioBufferList *list = malloc(size);
  if (!list) return NO;
  BOOL has = NO;
  if (AudioObjectGetPropertyData(dev, &addr, 0, NULL, &size, list) == noErr) {
    for (UInt32 i = 0; i < list->mNumberBuffers; i++) {
      if (list->mBuffers[i].mNumberChannels > 0) { has = YES; break; }
    }
  }
  free(list);
  return has;
}

static AudioDeviceID find_fallback_physical_input_device(void) {
  AudioObjectPropertyAddress addr = {kAudioHardwarePropertyDevices, kAudioObjectPropertyScopeGlobal,
                                     kAudioObjectPropertyElementMain};
  UInt32 size = 0;
  if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &addr, 0, NULL, &size) != noErr || size == 0) {
    return kAudioObjectUnknown;
  }
  UInt32 count = size / (UInt32)sizeof(AudioDeviceID);
  AudioDeviceID *ids = malloc(size);
  if (!ids) return kAudioObjectUnknown;
  AudioDeviceID bestBuiltIn = kAudioObjectUnknown;
  AudioDeviceID bestNonVirtual = kAudioObjectUnknown;
  AudioDeviceID bestOther = kAudioObjectUnknown;
  if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &addr, 0, NULL, &size, ids) == noErr) {
    AudioObjectPropertyAddress tAddr = {kAudioDevicePropertyTransportType, kAudioObjectPropertyScopeGlobal,
                                        kAudioObjectPropertyElementMain};
    for (UInt32 i = 0; i < count; i++) {
      AudioDeviceID id = ids[i];
      if (!audio_device_has_input(id) || audio_device_is_virtual_vr_mic(id)) continue;
      UInt32 transport = 0, tSize = sizeof(transport);
      AudioObjectGetPropertyData(id, &tAddr, 0, NULL, &tSize, &transport);
      if (transport == kAudioDeviceTransportTypeBuiltIn) { bestBuiltIn = id; break; }
      if (transport != kAudioDeviceTransportTypeVirtual && bestNonVirtual == kAudioObjectUnknown) bestNonVirtual = id;
      if (bestOther == kAudioObjectUnknown) bestOther = id;
    }
  }
  free(ids);
  if (bestBuiltIn != kAudioObjectUnknown) return bestBuiltIn;
  if (bestNonVirtual != kAudioObjectUnknown) return bestNonVirtual;
  return bestOther;
}

static BOOL vr_mic_shm_is_live(void);

/* On g_audio_queue: initialize the shared VoiceProcessingIO unit if not already active. */
static OSStatus vpio_ensure(void) {
  if (g_vpio.unit) return noErr;
  /* VoiceProcessingIO captures from macOS's system default input device. If a previous VR session left
   * macOS stranded on the virtual VR mic with no active VR producer, skip VPIO so setUpInput: falls back
   * to AUHAL on a real physical microphone instead of capturing silence. */
  if (!vr_mic_shm_is_live() && audio_device_is_virtual_vr_mic(default_input_device())) {
    LOG("VoiceProcessingIO skipped: macOS default input is stranded virtual VR mic; falling back to physical mic");
    return kAudioHardwareBadDeviceError;
  }
  AudioComponentDescription desc = {kAudioUnitType_Output, kAudioUnitSubType_VoiceProcessingIO,
                                    kAudioUnitManufacturer_Apple, 0, 0};
  AudioComponent comp = AudioComponentFindNext(NULL, &desc);
  AudioComponentInstance unit = NULL;
  OSStatus e = comp ? AudioComponentInstanceNew(comp, &unit) : -1;
  UInt32 on = 1, sz;
  if (e == noErr) e = AudioUnitSetProperty(unit, kAudioOutputUnitProperty_EnableIO, kAudioUnitScope_Input, 1, &on, sizeof(on));
  if (e == noErr) e = AudioUnitSetProperty(unit, kAudioOutputUnitProperty_EnableIO, kAudioUnitScope_Output, 0, &on, sizeof(on));
  AudioStreamBasicDescription hw_out = {0};
  if (e == noErr) {
    sz = sizeof(hw_out);
    if (AudioUnitGetProperty(unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Output, 0, &hw_out, &sz) != noErr ||
        hw_out.mSampleRate < 8000.0 || hw_out.mSampleRate > 192000.0) {
      hw_out.mSampleRate = 48000.0;
    }
  }
  uint32_t rate = (uint32_t)llround(hw_out.mSampleRate);
  if (e == noErr) {
    AudioStreamBasicDescription f_play = {0};
    f_play.mSampleRate = rate;
    f_play.mFormatID = kAudioFormatLinearPCM;
    f_play.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    f_play.mFramesPerPacket = 1;
    f_play.mChannelsPerFrame = 2;
    f_play.mBitsPerChannel = 32;
    f_play.mBytesPerFrame = f_play.mBytesPerPacket = 8;
    e = AudioUnitSetProperty(unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Input, 0, &f_play, sizeof(f_play));
  }
  if (e == noErr) {
    AudioStreamBasicDescription f_cap = {0};
    f_cap.mSampleRate = rate;
    f_cap.mFormatID = kAudioFormatLinearPCM;
    f_cap.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    f_cap.mFramesPerPacket = 1;
    f_cap.mChannelsPerFrame = 1;
    f_cap.mBitsPerChannel = 32;
    f_cap.mBytesPerFrame = f_cap.mBytesPerPacket = 4;
    e = AudioUnitSetProperty(unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Output, 1, &f_cap, sizeof(f_cap));
  }
  if (e == noErr) {
    UInt32 bypass = 0, agc = 1;
    AudioUnitSetProperty(unit, kAUVoiceIOProperty_BypassVoiceProcessing, kAudioUnitScope_Global, 0, &bypass, sizeof(bypass));
    AudioUnitSetProperty(unit, kAUVoiceIOProperty_VoiceProcessingEnableAGC, kAudioUnitScope_Global, 0, &agc, sizeof(agc));
    if (@available(macOS 14.0, *)) {
      AUVoiceIOOtherAudioDuckingConfiguration duck = {false, kAUVoiceIOOtherAudioDuckingLevelMin};
      AudioUnitSetProperty(unit, kAUVoiceIOProperty_OtherAudioDuckingConfiguration, kAudioUnitScope_Global, 0, &duck, sizeof(duck));
    }
    AURenderCallbackStruct rcb = {vpio_render, NULL};
    e = AudioUnitSetProperty(unit, kAudioUnitProperty_SetRenderCallback, kAudioUnitScope_Input, 0, &rcb, sizeof(rcb));
  }
  if (e == noErr) {
    AURenderCallbackStruct icb = {vpio_capture, NULL};
    e = AudioUnitSetProperty(unit, kAudioOutputUnitProperty_SetInputCallback, kAudioUnitScope_Global, 0, &icb, sizeof(icb));
  }
  if (e == noErr) e = AudioUnitInitialize(unit);
  if (e != noErr) {
    if (unit) AudioComponentInstanceDispose(unit);
    LOG("VoiceProcessingIO setup failed (%d); falling back to standard CoreAudio", (int)e);
    return e;
  }
  g_vpio.rate = rate;
  g_vpio.scratch_frames = WSD_VPIO_MAX_FRAMES;
  g_vpio.in_scratch = calloc(WSD_VPIO_MAX_FRAMES, sizeof(float));
  g_vpio.mix_scratch = calloc((size_t)WSD_VPIO_MAX_FRAMES * 2, sizeof(float));
  g_vpio.unit = unit;
  LOG("VoiceProcessingIO active (%u Hz, stereo playback AEC reference + mono mic)", rate);
  return noErr;
}

/* On g_audio_queue: dispose the shared VoiceProcessingIO unit once no streams remain attached. */
static void vpio_maybe_dispose(void) {
  if (g_vpio.attached > 0 || !g_vpio.unit) return;
  AudioOutputUnitStop(g_vpio.unit);
  AudioUnitUninitialize(g_vpio.unit);
  AudioComponentInstanceDispose(g_vpio.unit);
  g_vpio.unit = NULL;
  g_vpio.started = 0;
  free(g_vpio.in_scratch);
  free(g_vpio.mix_scratch);
  g_vpio.in_scratch = NULL;
  g_vpio.mix_scratch = NULL;
}

static int vpio_slot_attach(struct wsd_vpio_slot *slots, struct wsd_audio_rt *rt) {
  for (int i = 0; i < WSD_VPIO_MAX_SLOTS; i++) {
    if (atomic_load_explicit(&slots[i].rt, memory_order_relaxed) == NULL) {
      atomic_store_explicit(&slots[i].rt, rt, memory_order_release);
      atomic_store_explicit(&slots[i].active, 1, memory_order_release);
      return i;
    }
  }
  return -1;
}

static void vpio_slot_detach(struct wsd_vpio_slot *slots, int idx) {
  if (idx < 0 || idx >= WSD_VPIO_MAX_SLOTS) return;
  atomic_store_explicit(&slots[idx].active, 0, memory_order_release);
  while (atomic_load_explicit(&slots[idx].busy, memory_order_acquire) > 0) usleep(100);
  atomic_store_explicit(&slots[idx].rt, NULL, memory_order_release);
}

/* CoreAudio calls can block: AudioOutputUnitStop waits out the render thread. On the main queue they held frames and
 * input (2026-10-21: Rocket League reopened a stream every 0.45 s, and each frame was held 0.4 to 0.9 s), so a
 * stream's unit is made, started, stopped and disposed in order on this queue. */
static dispatch_queue_t g_audio_queue;
static dispatch_queue_t g_audio_input_queue;
static dispatch_queue_t g_audio_clock_queue;
static pthread_mutex_t g_vpio_lock = PTHREAD_MUTEX_INITIALIZER;

#define OBELISK_VR_MIC_MAGIC 0x4D52564Fu
#define OBELISK_VR_MIC_VERSION 1u
#define OBELISK_VR_MIC_RING_FRAMES 4096u
struct obelisk_vr_mic_shm {
  uint32_t magic, version, rate, channels, ring_frames, producer_pid, active, reserved;
  uint64_t write_frames, read_frames, heartbeat_ns, pad;
  int16_t samples[OBELISK_VR_MIC_RING_FRAMES];
};
_Static_assert(sizeof(struct obelisk_vr_mic_shm) == 64 + OBELISK_VR_MIC_RING_FRAMES * 2,
               "obelisk_vr_mic_shm layout");

static BOOL vr_mic_shm_is_live(void) {
  char shmPath[128];
  snprintf(shmPath, sizeof(shmPath), "/tmp/obelisk-vr-mic-%u.shm", (unsigned)getuid());
  int fd = open(shmPath, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
  if (fd < 0) return NO;
  struct stat st;
  BOOL live = NO;
  if (fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_uid == getuid() &&
      (size_t)st.st_size >= sizeof(struct obelisk_vr_mic_shm)) {
    uint32_t hdr[8] = {0};
    if (pread(fd, hdr, sizeof(hdr), 0) == (ssize_t)sizeof(hdr)) {
      uint32_t magic = hdr[0], ver = hdr[1], ring = hdr[4], prodPid = hdr[5], active = hdr[6];
      if (magic == OBELISK_VR_MIC_MAGIC && ver == OBELISK_VR_MIC_VERSION &&
          ring == OBELISK_VR_MIC_RING_FRAMES && active != 0 &&
          prodPid > 1 && kill((pid_t)prodPid, 0) == 0) {
        live = YES;
      }
    }
  }
  close(fd);
  return live;
}

@interface WsdAudio : NSObject
@property uint32_t streamId;
@property AudioComponentInstance unit; /* on g_audio_queue only */
@property void *map;
@property size_t mapLen;
@property struct wsd_audio_rt *rt;
@property BOOL input; /* the server writes the ring and the client reads it */
@property BOOL vpio;
@property BOOL vpioStarted;
@property int vpioSlot;
@property BOOL vrMic;
@property int vrMicFd;
@property struct obelisk_vr_mic_shm *vrMicShm;
@property uint64_t vrMicReadPos;
@property double vrMicPhase;
@property uint32_t vrMicFormat;
@property uint32_t vrMicProducerPid;
@property uint8_t *vrMicOutBuf;
@property uint32_t vrMicOutBufCap;
@property(strong) dispatch_source_t vrMicTimer;
@end
@implementation WsdAudio
- (instancetype)init {
  self = [super init];
  if (self) {
    _vpioSlot = -1;
    _vrMicFd = -1;
  }
  return self;
}
/* On g_audio_queue: attach an output stream to the shared VoiceProcessingIO hub (Bus 0 stereo AEC reference). */
- (OSStatus)setUpVpioOutput:(struct wsd_audio_open)o sample:(uint32_t)sample {
  pthread_mutex_lock(&g_vpio_lock);
  OSStatus e = vpio_ensure();
  if (e != noErr) { pthread_mutex_unlock(&g_vpio_lock); return e; }
  AudioStreamBasicDescription src = {0};
  src.mSampleRate = o.rate;
  src.mFormatID = kAudioFormatLinearPCM;
  src.mFormatFlags = kAudioFormatFlagIsPacked |
                     (o.format == WSD_AUDIO_F32 ? kAudioFormatFlagIsFloat
                      : o.format == WSD_AUDIO_U8 ? 0 : kAudioFormatFlagIsSignedInteger);
  src.mFramesPerPacket = 1;
  src.mChannelsPerFrame = o.channels;
  src.mBitsPerChannel = sample * 8;
  src.mBytesPerFrame = src.mBytesPerPacket = o.frame_bytes;
  if (!(o.format == WSD_AUDIO_F32 && o.channels == 2 && o.rate == g_vpio.rate)) {
    AudioStreamBasicDescription dst = {0};
    dst.mSampleRate = g_vpio.rate;
    dst.mFormatID = kAudioFormatLinearPCM;
    dst.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    dst.mFramesPerPacket = 1;
    dst.mChannelsPerFrame = 2;
    dst.mBitsPerChannel = 32;
    dst.mBytesPerFrame = dst.mBytesPerPacket = 8;
    e = AudioConverterNew(&src, &dst, &self.rt->conv);
    if (e == noErr && o.channels == 1) {
      SInt32 chmap[2] = {0, 0};
      AudioConverterSetProperty(self.rt->conv, kAudioConverterChannelMap, sizeof(chmap), chmap);
    }
    if (e != noErr) { vpio_maybe_dispose(); pthread_mutex_unlock(&g_vpio_lock); return e; }
    self.rt->out_frames = (uint32_t)ceil((double)WSD_VPIO_MAX_FRAMES * o.rate / g_vpio.rate) + 128;
    self.rt->out = calloc(self.rt->out_frames, o.frame_bytes);
  }
  int slot = vpio_slot_attach(g_vpio.out_slots, self.rt);
  if (slot < 0) {
    if (self.rt->conv) { AudioConverterDispose(self.rt->conv); self.rt->conv = NULL; }
    vpio_maybe_dispose();
    pthread_mutex_unlock(&g_vpio_lock);
    return -1;
  }
  self.vpio = YES;
  self.vpioSlot = slot;
  g_vpio.attached++;
  pthread_mutex_unlock(&g_vpio_lock);
  return noErr;
}
/* On g_audio_input_queue: attach an input stream to the shared VoiceProcessingIO hub (Bus 1 AEC + Voice Isolation mic). */
- (OSStatus)setUpVpioInput:(struct wsd_audio_open)o {
  pthread_mutex_lock(&g_vpio_lock);
  OSStatus e = vpio_ensure();
  if (e != noErr) { pthread_mutex_unlock(&g_vpio_lock); return e; }
  AudioStreamBasicDescription dst = {0};
  dst.mSampleRate = o.rate;
  dst.mFormatID = kAudioFormatLinearPCM;
  dst.mFormatFlags = kAudioFormatFlagIsPacked |
                     (o.format == WSD_AUDIO_F32 ? kAudioFormatFlagIsFloat
                      : o.format == WSD_AUDIO_U8 ? 0 : kAudioFormatFlagIsSignedInteger);
  dst.mFramesPerPacket = 1;
  dst.mChannelsPerFrame = o.channels;
  dst.mBitsPerChannel = o.frame_bytes / o.channels * 8;
  dst.mBytesPerFrame = dst.mBytesPerPacket = o.frame_bytes;
  if (!(o.format == WSD_AUDIO_F32 && o.channels == 1 && o.rate == g_vpio.rate)) {
    AudioStreamBasicDescription src = {0};
    src.mSampleRate = g_vpio.rate;
    src.mFormatID = kAudioFormatLinearPCM;
    src.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    src.mFramesPerPacket = 1;
    src.mChannelsPerFrame = 1;
    src.mBitsPerChannel = 32;
    src.mBytesPerFrame = src.mBytesPerPacket = 4;
    e = AudioConverterNew(&src, &dst, &self.rt->conv);
    if (e == noErr && o.channels > 1) {
      SInt32 chmap[8] = {0, 0, 0, 0, 0, 0, 0, 0};
      AudioConverterSetProperty(self.rt->conv, kAudioConverterChannelMap, o.channels * (UInt32)sizeof(SInt32), chmap);
    }
    if (e != noErr) { vpio_maybe_dispose(); pthread_mutex_unlock(&g_vpio_lock); return e; }
    self.rt->out_frames = (uint32_t)ceil((double)WSD_VPIO_MAX_FRAMES * o.rate / g_vpio.rate) + 64;
    self.rt->out = calloc(self.rt->out_frames, o.frame_bytes);
  }
  int slot = vpio_slot_attach(g_vpio.in_slots, self.rt);
  if (slot < 0) {
    if (self.rt->conv) { AudioConverterDispose(self.rt->conv); self.rt->conv = NULL; }
    vpio_maybe_dispose();
    pthread_mutex_unlock(&g_vpio_lock);
    return -1;
  }
  self.vpio = YES;
  self.vpioSlot = slot;
  g_vpio.attached++;
  pthread_mutex_unlock(&g_vpio_lock);
  return noErr;
}
/* On g_audio_queue: a default-output unit that plays the ring in the client's format. */
- (OSStatus)setUp:(struct wsd_audio_open)o sample:(uint32_t)sample {
  if (g_voice_processing && [self setUpVpioOutput:o sample:sample] == noErr) return noErr;
  AudioComponentDescription desc = {kAudioUnitType_Output, kAudioUnitSubType_DefaultOutput,
                                    kAudioUnitManufacturer_Apple, 0, 0};
  AudioComponent comp = AudioComponentFindNext(NULL, &desc);
  AudioComponentInstance unit = NULL;
  OSStatus e = comp ? AudioComponentInstanceNew(comp, &unit) : -1;
  if (e == noErr) {
    AudioStreamBasicDescription f = {0};
    f.mSampleRate = o.rate;
    f.mFormatID = kAudioFormatLinearPCM;
    f.mFormatFlags = kAudioFormatFlagIsPacked |
                     (o.format == WSD_AUDIO_F32 ? kAudioFormatFlagIsFloat
                      : o.format == WSD_AUDIO_U8 ? 0 : kAudioFormatFlagIsSignedInteger);
    f.mFramesPerPacket = 1;
    f.mChannelsPerFrame = o.channels;
    f.mBitsPerChannel = sample * 8;
    f.mBytesPerFrame = f.mBytesPerPacket = o.frame_bytes;
    e = AudioUnitSetProperty(unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Input, 0, &f, sizeof(f));
  }
  if (e == noErr) {
    AURenderCallbackStruct cb = {audio_render, self.rt};
    e = AudioUnitSetProperty(unit, kAudioUnitProperty_SetRenderCallback, kAudioUnitScope_Input, 0, &cb, sizeof(cb));
  }
  if (e == noErr) e = AudioUnitInitialize(unit);
  self.unit = unit;
  if (e != noErr) [self teardown];
  return e;
}
- (void)closeVrMicShm {
  if (!self.vrMic && !self.vrMicShm && !self.vrMicTimer && self.vrMicFd < 0) return;
  self.vrMic = NO;
  dispatch_source_t timer = self.vrMicTimer;
  self.vrMicTimer = nil;
  if (timer) {
    /* Cancel handler on g_audio_clock_queue runs strictly after any in-flight vrMicTick: finishes. */
    self.vrMicShm = NULL;
    self.vrMicFd = -1;
    dispatch_source_cancel(timer);
  } else {
    if (self.vrMicShm) {
      munmap(self.vrMicShm, sizeof(struct obelisk_vr_mic_shm));
      self.vrMicShm = NULL;
    }
    if (self.vrMicFd >= 0) {
      close(self.vrMicFd);
      self.vrMicFd = -1;
    }
  }
}
- (void)vrMicTick:(struct obelisk_vr_mic_shm *)shm {
  struct wsd_audio_rt *rt = self.rt;
  uint8_t *outBuf = self.vrMicOutBuf;
  uint32_t outCap = self.vrMicOutBufCap;
  if (!shm || !rt || !outBuf || !outCap) return;
  if (atomic_load_explicit((_Atomic uint32_t *)&shm->magic, memory_order_acquire) != OBELISK_VR_MIC_MAGIC ||
      atomic_load_explicit((_Atomic uint32_t *)&shm->version, memory_order_acquire) != OBELISK_VR_MIC_VERSION ||
      atomic_load_explicit((_Atomic uint32_t *)&shm->ring_frames, memory_order_acquire) != OBELISK_VR_MIC_RING_FRAMES ||
      atomic_load_explicit((_Atomic uint32_t *)&shm->active, memory_order_acquire) == 0)
    return;
  uint32_t shmRate = atomic_load_explicit((_Atomic uint32_t *)&shm->rate, memory_order_acquire);
  uint32_t shmChannels = atomic_load_explicit((_Atomic uint32_t *)&shm->channels, memory_order_acquire);
  if (shmRate < 4000u || shmRate > 384000u || shmChannels != 1u) return;

  uint32_t prodPid = atomic_load_explicit((_Atomic uint32_t *)&shm->producer_pid, memory_order_acquire);
  uint64_t w = atomic_load_explicit((_Atomic uint64_t *)&shm->write_frames, memory_order_acquire);
  if (prodPid != self.vrMicProducerPid || w < self.vrMicReadPos) {
    self.vrMicProducerPid = prodPid;
    self.vrMicReadPos = w;
    self.vrMicPhase = 0.0;
    atomic_store_explicit((_Atomic uint64_t *)&shm->read_frames, w, memory_order_release);
    return;
  }
  if (w == self.vrMicReadPos) return;
  uint64_t avail = w - self.vrMicReadPos;
  if (avail > OBELISK_VR_MIC_RING_FRAMES) {
    self.vrMicReadPos = w - OBELISK_VR_MIC_RING_FRAMES;
    self.vrMicPhase = 0.0;
    avail = OBELISK_VR_MIC_RING_FRAMES;
  }
  if (!atomic_load_explicit(&rt->running, memory_order_acquire)) {
    self.vrMicReadPos = w;
    self.vrMicPhase = 0.0;
    atomic_store_explicit((_Atomic uint64_t *)&shm->read_frames, w, memory_order_release);
    return;
  }
  uint64_t readStart = self.vrMicReadPos;
  uint32_t inN = avail > 2048 ? 2048 : (uint32_t)avail;
  int16_t inBuf[2048];
  uint32_t r0 = (uint32_t)(readStart % OBELISK_VR_MIC_RING_FRAMES);
  uint32_t first = OBELISK_VR_MIC_RING_FRAMES - r0;
  if (first > inN) first = inN;
  memcpy(inBuf, (const void *)&shm->samples[r0], first * sizeof(int16_t));
  if (inN > first)
    memcpy(inBuf + first, (const void *)&shm->samples[0], (inN - first) * sizeof(int16_t));

  atomic_thread_fence(memory_order_acquire);
  uint64_t wAfter = atomic_load_explicit((_Atomic uint64_t *)&shm->write_frames, memory_order_acquire);
  uint32_t pidAfter = atomic_load_explicit((_Atomic uint32_t *)&shm->producer_pid, memory_order_acquire);
  if (pidAfter != prodPid || wAfter < readStart || (wAfter - readStart) > OBELISK_VR_MIC_RING_FRAMES) {
    self.vrMicProducerPid = pidAfter;
    self.vrMicReadPos = wAfter;
    self.vrMicPhase = 0.0;
    atomic_store_explicit((_Atomic uint64_t *)&shm->read_frames, wAfter, memory_order_release);
    return;
  }

  uint32_t outCount = 0;
  uint32_t consumed = 0;
  uint32_t ch = rt->channels;
  uint32_t fmt = self.vrMicFormat;
  uint32_t sampleBytes = rt->frame_bytes / ch;
  if (rt->rate == shmRate) {
    outCount = inN < outCap ? inN : outCap;
    consumed = outCount;
    for (uint32_t i = 0; i < outCount; i++) {
      int32_t s16 = inBuf[i];
      for (uint32_t c = 0; c < ch; c++) {
        uint8_t *dst = outBuf + ((size_t)i * ch + c) * sampleBytes;
        if (fmt == WSD_AUDIO_S16) {
          int16_t v = (int16_t)s16;
          memcpy(dst, &v, 2);
        } else if (fmt == WSD_AUDIO_F32) {
          float v = (float)s16 / 32768.0f;
          memcpy(dst, &v, 4);
        } else if (fmt == WSD_AUDIO_S32) {
          uint32_t v = (uint32_t)s16 << 16;
          memcpy(dst, &v, 4);
        } else if (fmt == WSD_AUDIO_S24) {
          uint32_t v = (uint32_t)s16 << 8;
          dst[0] = (uint8_t)(v & 0xFFu);
          dst[1] = (uint8_t)((v >> 8) & 0xFFu);
          dst[2] = (uint8_t)((v >> 16) & 0xFFu);
        } else { /* WSD_AUDIO_U8 */
          dst[0] = (uint8_t)(((uint32_t)(s16 + 32768)) >> 8);
        }
      }
    }
    self.vrMicPhase = 0.0;
  } else {
    double step = (double)shmRate / (double)rt->rate;
    double ph = self.vrMicPhase;
    if (!isfinite(ph) || ph < 0.0) ph = 0.0;
    while (ph < (double)inN && outCount < outCap) {
      uint32_t idx = (uint32_t)ph;
      if (idx >= inN) idx = inN - 1;
      uint32_t nxt = idx + 1 < inN ? idx + 1 : idx;
      double f = ph - (double)idx;
      long val = lrint((1.0 - f) * (double)inBuf[idx] + f * (double)inBuf[nxt]);
      if (val < -32768) val = -32768;
      else if (val > 32767) val = 32767;
      int32_t s16 = (int32_t)val;
      for (uint32_t c = 0; c < ch; c++) {
        uint8_t *dst = outBuf + ((size_t)outCount * ch + c) * sampleBytes;
        if (fmt == WSD_AUDIO_S16) {
          int16_t v = (int16_t)s16;
          memcpy(dst, &v, 2);
        } else if (fmt == WSD_AUDIO_F32) {
          float v = (float)s16 / 32768.0f;
          memcpy(dst, &v, 4);
        } else if (fmt == WSD_AUDIO_S32) {
          uint32_t v = (uint32_t)s16 << 16;
          memcpy(dst, &v, 4);
        } else if (fmt == WSD_AUDIO_S24) {
          uint32_t v = (uint32_t)s16 << 8;
          dst[0] = (uint8_t)(v & 0xFFu);
          dst[1] = (uint8_t)((v >> 8) & 0xFFu);
          dst[2] = (uint8_t)((v >> 16) & 0xFFu);
        } else { /* WSD_AUDIO_U8 */
          dst[0] = (uint8_t)(((uint32_t)(s16 + 32768)) >> 8);
        }
      }
      outCount++;
      ph += step;
    }
    consumed = (ph >= (double)inN) ? inN : (uint32_t)floor(ph);
    self.vrMicPhase = ph - (double)consumed;
    if (self.vrMicPhase < 0.0) self.vrMicPhase = 0.0;
  }
  self.vrMicReadPos = readStart + consumed;
  atomic_store_explicit((_Atomic uint64_t *)&shm->read_frames, self.vrMicReadPos, memory_order_release);
  if (outCount) audio_ring_push(rt, outBuf, outCount);
}
- (BOOL)trySetUpVrMicInput:(struct wsd_audio_open)o {
  self.vrMicFd = -1;
  if (getenv("WSD_DISABLE_VR_MIC_SHM")) return NO;
  char shmPath[128];
  snprintf(shmPath, sizeof(shmPath), "/tmp/obelisk-vr-mic-%u.shm", (unsigned)getuid());
  int fd = open(shmPath, O_RDWR | O_CLOEXEC | O_NOFOLLOW);
  if (fd < 0) return NO;
  struct stat st;
  if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_uid != getuid() ||
      (st.st_mode & 0022) != 0 || (size_t)st.st_size < sizeof(struct obelisk_vr_mic_shm)) {
    close(fd);
    return NO;
  }
  void *p = mmap(NULL, sizeof(struct obelisk_vr_mic_shm), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (p == MAP_FAILED) {
    close(fd);
    return NO;
  }
  struct obelisk_vr_mic_shm *shm = p;
  uint32_t magic = atomic_load_explicit((_Atomic uint32_t *)&shm->magic, memory_order_acquire);
  uint32_t version = atomic_load_explicit((_Atomic uint32_t *)&shm->version, memory_order_acquire);
  uint32_t ringFrames = atomic_load_explicit((_Atomic uint32_t *)&shm->ring_frames, memory_order_acquire);
  uint32_t shmRate = atomic_load_explicit((_Atomic uint32_t *)&shm->rate, memory_order_acquire);
  uint32_t shmChannels = atomic_load_explicit((_Atomic uint32_t *)&shm->channels, memory_order_acquire);
  uint32_t active = atomic_load_explicit((_Atomic uint32_t *)&shm->active, memory_order_acquire);
  uint32_t prodPid = atomic_load_explicit((_Atomic uint32_t *)&shm->producer_pid, memory_order_acquire);
  uint64_t hb = atomic_load_explicit((_Atomic uint64_t *)&shm->heartbeat_ns, memory_order_acquire);
  uint64_t now = now_ns();
  BOOL prodAlive = prodPid > 0 && (kill((pid_t)prodPid, 0) == 0 || errno == EPERM);
  BOOL alive = magic == OBELISK_VR_MIC_MAGIC &&
               version == OBELISK_VR_MIC_VERSION &&
               ringFrames == OBELISK_VR_MIC_RING_FRAMES &&
               shmRate >= 4000u && shmRate <= 384000u &&
               shmChannels == 1u &&
               active != 0 &&
               ((hb != 0 && now >= hb && (now - hb) < 500000000ULL) || (hb == 0 && prodAlive));
  if (!alive) {
    munmap(p, sizeof(struct obelisk_vr_mic_shm));
    close(fd);
    return NO;
  }
  uint32_t outCap = 4096;
  uint8_t *outBuf = calloc(outCap, o.frame_bytes);
  if (!outBuf) {
    munmap(p, sizeof(struct obelisk_vr_mic_shm));
    close(fd);
    return NO;
  }
  self.vrMicOutBuf = outBuf;
  self.vrMicOutBufCap = outCap;
  self.vrMicFd = fd;
  self.vrMicShm = shm;
  self.vrMicProducerPid = prodPid;
  self.vrMicReadPos = atomic_load_explicit((_Atomic uint64_t *)&shm->write_frames, memory_order_acquire);
  self.vrMicPhase = 0.0;
  self.vrMicFormat = o.format;
  self.vrMic = YES;
  __weak WsdAudio *wa = self;
  dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, g_audio_clock_queue);
  dispatch_source_set_timer(timer, dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_MSEC),
                            10 * NSEC_PER_MSEC, 2 * NSEC_PER_MSEC);
  dispatch_source_set_event_handler(timer, ^{ [wa vrMicTick:shm]; });
  dispatch_source_set_cancel_handler(timer, ^{
    munmap(shm, sizeof(struct obelisk_vr_mic_shm));
    close(fd);
  });
  self.vrMicTimer = timer;
  dispatch_resume(timer);
  LOG("audio input stream %u: direct VR mic SHM active (%s, producer pid %u, %u Hz)",
      self.streamId, shmPath, prodPid, shmRate);
  return YES;
}
/* On g_audio_queue: an AUHAL unit that captures the default input device in the client's rate. */
- (OSStatus)setUpInput:(struct wsd_audio_open)o {
  if ([self trySetUpVrMicInput:o]) return noErr;
  if (g_voice_processing && [self setUpVpioInput:o] == noErr) return noErr;
  AudioComponentDescription desc = {kAudioUnitType_Output, kAudioUnitSubType_HALOutput, kAudioUnitManufacturer_Apple,
                                    0, 0};
  AudioComponent comp = AudioComponentFindNext(NULL, &desc);
  AudioComponentInstance unit = NULL;
  OSStatus e = comp ? AudioComponentInstanceNew(comp, &unit) : -1;
  UInt32 on = 1, off = 0, size;
  AudioDeviceID dev = kAudioObjectUnknown;
  AudioObjectPropertyAddress addr = {kAudioHardwarePropertyDefaultInputDevice, kAudioObjectPropertyScopeGlobal,
                                     kAudioObjectPropertyElementMain};
  AudioStreamBasicDescription f = {0};
  if (e == noErr) e = AudioUnitSetProperty(unit, kAudioOutputUnitProperty_EnableIO, kAudioUnitScope_Input, 1, &on, sizeof(on));
  if (e == noErr) e = AudioUnitSetProperty(unit, kAudioOutputUnitProperty_EnableIO, kAudioUnitScope_Output, 0, &off, sizeof(off));
  if (e == noErr) {
    size = sizeof(dev);
    e = AudioObjectGetPropertyData(kAudioObjectSystemObject, &addr, 0, NULL, &size, &dev);
    if (e == noErr && !vr_mic_shm_is_live() && audio_device_is_virtual_vr_mic(dev)) {
      AudioDeviceID fallback = find_fallback_physical_input_device();
      if (fallback != kAudioObjectUnknown) {
        LOG("audio input stream %u: default input is stranded virtual VR mic; using physical input device %u",
            self.streamId, (unsigned)fallback);
        dev = fallback;
      }
    }
    if (e == noErr && dev == kAudioObjectUnknown) e = kAudioHardwareBadDeviceError; /* no microphone */
  }
  if (e == noErr) e = AudioUnitSetProperty(unit, kAudioOutputUnitProperty_CurrentDevice, kAudioUnitScope_Global, 0, &dev, sizeof(dev));
  if (e == noErr) {
    size = sizeof(f);
    e = AudioUnitGetProperty(unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Input, 1, &f, &size);
  }
  if (e == noErr && (!f.mChannelsPerFrame || f.mChannelsPerFrame > 64)) e = kAudioUnitErr_FormatNotSupported;
  if (e == noErr) {
    /* f is the device's format; the unit hands over its frames as interleaved float at the same rate */
    f.mFormatID = kAudioFormatLinearPCM;
    f.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    f.mFramesPerPacket = 1;
    f.mBitsPerChannel = 32;
    f.mBytesPerFrame = f.mBytesPerPacket = f.mChannelsPerFrame * 4;
    self.rt->dev_channels = f.mChannelsPerFrame;
    e = AudioUnitSetProperty(unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Output, 1, &f, sizeof(f));
  }
  if (e == noErr) {
    AudioStreamBasicDescription c = {0};
    c.mSampleRate = o.rate;
    c.mFormatID = kAudioFormatLinearPCM;
    c.mFormatFlags = kAudioFormatFlagIsPacked |
                     (o.format == WSD_AUDIO_F32 ? kAudioFormatFlagIsFloat
                      : o.format == WSD_AUDIO_U8 ? 0 : kAudioFormatFlagIsSignedInteger);
    c.mFramesPerPacket = 1;
    c.mChannelsPerFrame = o.channels;
    c.mBitsPerChannel = o.frame_bytes / o.channels * 8;
    c.mBytesPerFrame = c.mBytesPerPacket = o.frame_bytes;
    e = AudioConverterNew(&f, &c, &self.rt->conv);
    self.rt->out_frames = (uint32_t)ceil(4096.0 * o.rate / f.mSampleRate) + 64; /* a render is at most 4096 frames */
    self.rt->out = calloc(self.rt->out_frames, o.frame_bytes);
  }
  if (e == noErr) {
    size = sizeof(UInt32);
    e = AudioUnitGetProperty(unit, kAudioUnitProperty_MaximumFramesPerSlice, kAudioUnitScope_Global, 0,
                             &self.rt->scratch_frames, &size);
  }
  if (e == noErr) {
    if (self.rt->scratch_frames > 4096) self.rt->scratch_frames = 4096;
    self.rt->scratch = calloc((size_t)self.rt->scratch_frames * self.rt->dev_channels, sizeof(float));
    self.rt->unit = unit;
    AURenderCallbackStruct cb = {audio_capture, self.rt};
    e = AudioUnitSetProperty(unit, kAudioOutputUnitProperty_SetInputCallback, kAudioUnitScope_Global, 0, &cb, sizeof(cb));
  }
  if (e == noErr) e = AudioUnitInitialize(unit);
  self.unit = unit;
  if (e != noErr) [self teardown];
  return e;
}
/* On g_audio_queue / g_audio_input_queue. */
- (OSStatus)startUnit {
  if (self.vrMic) return noErr;
  if (self.vpio) {
    pthread_mutex_lock(&g_vpio_lock);
    OSStatus e = noErr;
    if (g_vpio.unit && !self.vpioStarted) {
      self.vpioStarted = YES;
      if (++g_vpio.started == 1) {
        e = AudioOutputUnitStart(g_vpio.unit);
        if (e != noErr) { self.vpioStarted = NO; g_vpio.started--; }
      }
    }
    pthread_mutex_unlock(&g_vpio_lock);
    return e;
  }
  if (!self.unit) return noErr; /* its setup failed: the client gets that error */
  return AudioOutputUnitStart(self.unit);
}
/* On g_audio_queue / g_audio_input_queue. */
- (void)stopUnit {
  if (self.vrMic) return;
  if (self.vpio) {
    pthread_mutex_lock(&g_vpio_lock);
    if (self.vpioStarted) {
      self.vpioStarted = NO;
      if (--g_vpio.started == 0 && g_vpio.unit) AudioOutputUnitStop(g_vpio.unit);
    }
    pthread_mutex_unlock(&g_vpio_lock);
    return;
  }
  if (self.unit) AudioOutputUnitStop(self.unit);
}
/* On g_audio_queue / g_audio_input_queue. */
- (void)teardown {
  if (self.vrMic) [self closeVrMicShm];
  if (self.vpio) {
    pthread_mutex_lock(&g_vpio_lock);
    vpio_slot_detach(self.input ? g_vpio.in_slots : g_vpio.out_slots, self.vpioSlot);
    self.vpioSlot = -1;
    if (self.vpioStarted) {
      self.vpioStarted = NO;
      if (--g_vpio.started == 0 && g_vpio.unit) AudioOutputUnitStop(g_vpio.unit);
    }
    if (self.rt->conv) { AudioConverterDispose(self.rt->conv); self.rt->conv = NULL; }
    self.vpio = NO;
    if (g_vpio.attached > 0) g_vpio.attached--;
    vpio_maybe_dispose();
    pthread_mutex_unlock(&g_vpio_lock);
    return;
  }
  if (!self.unit) return;
  AudioOutputUnitStop(self.unit); /* synchronous: the render callback is not running afterwards */
  AudioUnitUninitialize(self.unit);
  AudioComponentInstanceDispose(self.unit);
  self.unit = NULL;
  if (self.rt->conv) AudioConverterDispose(self.rt->conv); /* the render callback is gone */
  self.rt->conv = NULL;
}
/* The ring outlives the unit: the client holds the stream until it closes it, and each block queued on
 * g_audio_queue holds it until it ran, the teardown last. The clock holds a started stream until it is stopped. */
- (void)dealloc {
  [self closeVrMicShm];
  free(self.vrMicOutBuf);
  self.vrMicOutBuf = NULL;
  if (self.map) munmap(self.map, self.mapLen);
  if (self.rt) { free(self.rt->scratch); free(self.rt->out); }
  free(self.rt);
}
@end

/* A started output stream is read at its rate whether the device plays it or not, as Windows reads one. The device
 * reads the ring from its render callback, but a unit takes its time to start, about a second on a Bluetooth headset,
 * and stops rendering while the Mac changes its output device. A game sees frames nobody reads as a dead device:
 * Rocket League closes its stream after 0.3 s and opens another, whose unit starts no faster and waits on
 * g_audio_queue behind the units of the streams before it, so that no stream was ever read again (2026-11-20: no
 * sound, and a match that never finishes loading). So while the device has not read a started stream for
 * `patience_ns`, this clock reads it instead, and what it reads is not heard. */
static dispatch_source_t g_audio_clock;         /* on g_audio_clock_queue, set while a stream is started */
static NSMutableArray<WsdAudio *> *g_audio_run; /* on g_audio_clock_queue: the started output streams */

/* On g_audio_clock_queue. */
static void audio_clock_tick(void) {
  uint64_t now = now_ns();
  for (WsdAudio *a in g_audio_run) {
    struct wsd_audio_rt *rt = a.rt;
    uint64_t waited = atomic_load_explicit(&rt->pulled_ns, memory_order_acquire) +
                      atomic_load_explicit(&rt->patience_ns, memory_order_relaxed);
    /* the device has it, or a STOP is on its way here */
    if (waited > now || !atomic_load_explicit(&rt->running, memory_order_acquire)) continue;
    if (rt->clock_ns < waited) rt->clock_ns = waited; /* the clock reads from then on */
    uint64_t late = now - rt->clock_ns;
    if (late > NSEC_PER_SEC) { /* this queue was held: a second is more than a ring holds */
      late = NSEC_PER_SEC;
      rt->clock_ns = now - late;
    }
    uint64_t due = late * rt->rate / NSEC_PER_SEC;
    if (!due) continue;
    _Atomic uint64_t *wp = (_Atomic uint64_t *)&rt->ring->write_frames, *rp = (_Atomic uint64_t *)&rt->ring->read_frames;
    uint64_t w = atomic_load_explicit(wp, memory_order_acquire), r = atomic_load_explicit(rp, memory_order_acquire);
    uint64_t avail = w > r ? w - r : 0;
    if (avail > rt->ring_frames) avail = rt->ring_frames;
    /* fails when the device read the ring meanwhile: it has the stream again */
    if (avail) atomic_compare_exchange_strong_explicit(rp, &r, r + (avail < due ? avail : due), memory_order_release,
                                                        memory_order_relaxed);
    /* the time of the frames read, not `now`, which would lose a part of a frame at each turn; an empty ring owes
     * nothing */
    rt->clock_ns = avail < due ? now : rt->clock_ns + due * NSEC_PER_SEC / rt->rate;
  }
}

/* On g_audio_clock_queue: `a` started, or stopped. The clock runs while a stream is started. */
static void audio_clock_follow(WsdAudio *a, BOOL started) {
  [g_audio_run removeObjectIdenticalTo:a];
  if (started) [g_audio_run addObject:a];
  if (g_audio_run.count && !g_audio_clock) {
    g_audio_clock = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, g_audio_clock_queue);
    dispatch_source_set_timer(g_audio_clock, DISPATCH_TIME_NOW, 10 * NSEC_PER_MSEC, NSEC_PER_MSEC);
    dispatch_source_set_event_handler(g_audio_clock, ^{ audio_clock_tick(); });
    dispatch_resume(g_audio_clock);
  } else if (!g_audio_run.count && g_audio_clock) {
    dispatch_source_cancel(g_audio_clock);
    g_audio_clock = nil;
  }
}

/* On the main queue: the clock stops reading `a`. */
static void audio_clock_leave(WsdAudio *a) {
  dispatch_async(g_audio_clock_queue, ^{ audio_clock_follow(a, NO); });
}

@class WsdCamera;
@interface WsdClient : NSObject
@property int fd;
@property pid_t pid;
@property(strong) dispatch_source_t readSrc, writeSrc;
@property(strong) NSMutableData *inbuf, *outbuf;
@property(strong) NSMutableArray<NSNumber *> *fdQueue;
@property(strong) NSMutableDictionary<NSNumber *, WsdWindow *> *windows;
@property(strong) NSMutableDictionary<NSNumber *, WsdBuffer *> *buffers;
@property(strong) NSMutableDictionary<NSNumber *, WsdAudio *> *audio;
@property(strong) NSMutableDictionary<NSNumber *, WsdCamera *> *cameras;
@property(strong) NSMutableDictionary<NSNumber *, NSCursor *> *cursors; /* CURSOR_DEFINE */
@property(strong) NSMutableDictionary<NSNumber *, id<MTLSharedEvent>> *events; /* WSD_EVENT_IMPORT */
@property(strong) NSImage *appIconImage; /* last WSD_APP_ICON, applied once client owns a window */
@property BOOL appIconApplied;
@property IOPMAssertionID displayAssertion; /* SCREEN_SAVER 0 holds the display on, kIOPMNullAssertionID otherwise */
@property BOOL dead;
- (void)send:(uint32_t)type payload:(const void *)p len:(uint32_t)n extra:(NSData *)extra;
- (void)close;
@end
static void set_display_mode(WsdClient *client, uint32_t width, uint32_t height);
static void maybe_apply_app_icon(WsdClient *client);

/* ---- macOS Camera capture (AVFoundation -> double-buffered BGR24 SHM) ------------------------- */

static dispatch_queue_t g_camera_queue;

static NSArray<AVCaptureDevice *> *wsd_discover_cameras(void) {
  NSMutableArray<AVCaptureDeviceType> *types = [NSMutableArray arrayWithObject:AVCaptureDeviceTypeBuiltInWideAngleCamera];
  if (@available(macOS 14.0, *)) {
    [types addObject:AVCaptureDeviceTypeExternal];
    [types addObject:AVCaptureDeviceTypeContinuityCamera];
  } else {
    [types addObject:AVCaptureDeviceTypeExternalUnknown];
  }
  AVCaptureDeviceDiscoverySession *ds =
      [AVCaptureDeviceDiscoverySession discoverySessionWithDeviceTypes:types
                                                             mediaType:AVMediaTypeVideo
                                                              position:AVCaptureDevicePositionUnspecified];
  return ds.devices ?: @[];
}

static int camera_mode_priority(uint32_t w, uint32_t h) {
  if (w == 1280 && h == 720) return 0;
  if (w == 640 && h == 480) return 1;
  if (w == 1920 && h == 1080) return 2;
  if (w == 960 && h == 540) return 3;
  if (w == 640 && h == 360) return 4;
  return 100;
}

static int wsd_contains_case_insensitive(const char *haystack, const char *needle) {
  size_t nlen = strlen(needle);
  if (nlen == 0) return 1;
  for (const char *p = haystack; *p; p++) {
    if (strncasecmp(p, needle, nlen) == 0) return 1;
  }
  return 0;
}

/* Wine's V4L2 avicap32/qcap path decodes `v4l2_capability.card` via CP_ACP
 * rather than UTF-8, turning localized macOS camera names like
 * "MacBook Pro的相机" into mojibake in Windows apps. Keep pure printable ASCII
 * names verbatim; transliterate common typographic punctuation and strip
 * remaining non-ASCII bytes for localized names. */
static void wsd_sanitize_camera_name(const char *src, char *dst, size_t dst_cap) {
  if (dst_cap == 0) return;
  if (!src || !src[0]) {
    snprintf(dst, dst_cap, "%s", "macOS Camera");
    return;
  }

  int pure_ascii = 1;
  for (const unsigned char *p = (const unsigned char *)src; *p; p++) {
    if (*p < 0x20 || *p > 0x7E) {
      pure_ascii = 0;
      break;
    }
  }
  if (pure_ascii) {
    snprintf(dst, dst_cap, "%s", src);
    return;
  }

  char buf[64];
  size_t n = 0;
  int prev_space = 1;
  for (const unsigned char *p = (const unsigned char *)src; *p && n + 1 < sizeof(buf);) {
    /* UTF-8 typographic single quotes U+2018/U+2019 (e.g. Continuity Camera
     * "Ethan’s iPhone Camera") -> ASCII '\''. */
    if (p[0] == 0xE2 && p[1] == 0x80 && (p[2] == 0x98 || p[2] == 0x99)) {
      buf[n++] = '\'';
      prev_space = 0;
      p += 3;
      continue;
    }
    /* UTF-8 en/em dash U+2013/U+2014 -> ASCII '-'. */
    if (p[0] == 0xE2 && p[1] == 0x80 && (p[2] == 0x93 || p[2] == 0x94)) {
      buf[n++] = '-';
      prev_space = 0;
      p += 3;
      continue;
    }
    if (*p >= 0x20 && *p <= 0x7E) {
      if (*p == ' ') {
        if (!prev_space) {
          buf[n++] = ' ';
          prev_space = 1;
        }
      } else {
        buf[n++] = (char)*p;
        prev_space = 0;
      }
      p++;
      continue;
    }
    /* Non-ASCII UTF-8 sequence: treat as word separator if we already emitted text. */
    if (!prev_space && n + 1 < sizeof(buf)) {
      buf[n++] = ' ';
      prev_space = 1;
    }
    p++;
  }
  while (n > 0 && (buf[n - 1] == ' ' || buf[n - 1] == '-' || buf[n - 1] == '_' ||
                   buf[n - 1] == ':' || buf[n - 1] == '\'' || buf[n - 1] == '/')) {
    n--;
  }
  buf[n] = '\0';

  if (n == 0) {
    snprintf(dst, dst_cap, "%s", "macOS Camera");
  } else if (!wsd_contains_case_insensitive(buf, "camera") &&
             !wsd_contains_case_insensitive(buf, "cam")) {
    snprintf(dst, dst_cap, "%s Camera", buf);
  } else {
    snprintf(dst, dst_cap, "%s", buf);
  }
}

static void wsd_populate_camera_info(AVCaptureDevice *dev, uint32_t idx, struct wsd_camera_info *info) {
  memset(info, 0, sizeof(*info));
  info->index = idx;
  wsd_sanitize_camera_name(dev.localizedName.UTF8String, info->name, sizeof(info->name));

  struct wsd_camera_mode cand[32];
  uint32_t ncand = 0;
  for (int pass = 0; pass < 2 && ncand == 0; pass++) {
    for (AVCaptureDeviceFormat *fmt in dev.formats) {
      CMVideoDimensions dim = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription);
      if (dim.width < 160 || dim.height < 120 || dim.width > 1920 || dim.height > 1080) continue;
      if (pass == 0 && dim.width < dim.height) continue; /* prefer landscape on first pass */
      double maxFps = 30.0;
      for (AVFrameRateRange *r in fmt.videoSupportedFrameRateRanges) {
        if (r.maxFrameRate > maxFps) maxFps = r.maxFrameRate;
      }
      uint32_t fps = maxFps >= 59.0 ? 60u : (maxFps >= 29.0 ? 30u : (uint32_t)llround(maxFps));
      if (fps < 1) fps = 30;

      BOOL merged = NO;
      for (uint32_t j = 0; j < ncand; j++) {
        if (cand[j].width == (uint32_t)dim.width && cand[j].height == (uint32_t)dim.height) {
          if (fps > cand[j].fps_den) cand[j].fps_den = fps;
          merged = YES;
          break;
        }
      }
      if (!merged && ncand < 32) {
        cand[ncand++] = (struct wsd_camera_mode){(uint32_t)dim.width, (uint32_t)dim.height, 1u, fps};
      }
    }
  }

  /* Sort preferred modes first (720p, 480p, 1080p, then ascending area). */
  for (uint32_t i = 0; i < ncand; i++) {
    for (uint32_t j = i + 1; j < ncand; j++) {
      int pi = camera_mode_priority(cand[i].width, cand[i].height);
      int pj = camera_mode_priority(cand[j].width, cand[j].height);
      uint64_t ai = (uint64_t)cand[i].width * cand[i].height;
      uint64_t aj = (uint64_t)cand[j].width * cand[j].height;
      if (pj < pi || (pj == pi && aj < ai)) {
        struct wsd_camera_mode tmp = cand[i];
        cand[i] = cand[j];
        cand[j] = tmp;
      }
    }
  }

  if (ncand == 0) {
    info->modes[0] = (struct wsd_camera_mode){1280u, 720u, 1u, 30u};
    info->modes[1] = (struct wsd_camera_mode){640u, 480u, 1u, 30u};
    info->mode_count = 2;
  } else {
    info->mode_count = ncand > WSD_CAMERA_MAX_MODES ? WSD_CAMERA_MAX_MODES : ncand;
    for (uint32_t i = 0; i < info->mode_count; i++) info->modes[i] = cand[i];
  }
}

@interface WsdCamera : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate>
@property uint32_t streamId;
@property uint32_t cameraIndex;
@property uint32_t width, height, frameBytes;
@property void *map;
@property size_t mapLen;
@property struct wsd_camera_shm *shm;
@property uint8_t *pixels;
@property(strong) AVCaptureSession *session;
@property(strong) AVCaptureVideoDataOutput *output;
@property(strong) dispatch_queue_t sampleQueue;
@property(weak) WsdClient *client;
@property BOOL stopped;
@end

@implementation WsdCamera {
  _Atomic int _pendingNotify;
  uint64_t _seq;
}

- (int)startOnCameraQueueWithFps:(uint32_t)reqFps {
  if (self.stopped || !self.shm) return -ECANCELED;

  AVAuthorizationStatus auth = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
  if (auth == AVAuthorizationStatusNotDetermined) {
    dispatch_semaphore_t sem = dispatch_semaphore_create(0);
    __block BOOL granted = NO;
    [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo
                             completionHandler:^(BOOL ok) {
                               granted = ok;
                               dispatch_semaphore_signal(sem);
                             }];
    dispatch_semaphore_wait(sem, dispatch_time(DISPATCH_TIME_NOW, 60LL * NSEC_PER_SEC));
    auth = granted ? AVAuthorizationStatusAuthorized : AVAuthorizationStatusDenied;
  }
  if (self.stopped || !self.shm) return -ECANCELED;
  if (auth != AVAuthorizationStatusAuthorized) {
    atomic_store_explicit((_Atomic uint32_t *)&self.shm->status, WSD_CAMERA_STATUS_DENIED, memory_order_release);
    LOG("camera stream %u: macOS camera permission denied (status=%ld)", self.streamId, (long)auth);
    return -EACCES;
  }

  NSArray<AVCaptureDevice *> *devs = wsd_discover_cameras();
  if (self.cameraIndex >= devs.count) {
    atomic_store_explicit((_Atomic uint32_t *)&self.shm->status, WSD_CAMERA_STATUS_ERROR, memory_order_release);
    return -ENODEV;
  }
  AVCaptureDevice *dev = devs[self.cameraIndex];

  NSError *err = nil;
  AVCaptureDeviceInput *input = [AVCaptureDeviceInput deviceInputWithDevice:dev error:&err];
  if (!input) {
    LOG("camera stream %u: deviceInputWithDevice failed: %s", self.streamId,
        err ? err.localizedDescription.UTF8String : "unknown");
    atomic_store_explicit((_Atomic uint32_t *)&self.shm->status, WSD_CAMERA_STATUS_ERROR, memory_order_release);
    return -EIO;
  }

  AVCaptureSession *session = [AVCaptureSession new];
  [session beginConfiguration];
  if (self.width == 640 && self.height == 480 && [session canSetSessionPreset:AVCaptureSessionPreset640x480]) {
    session.sessionPreset = AVCaptureSessionPreset640x480;
  } else if (self.width == 1280 && self.height == 720 && [session canSetSessionPreset:AVCaptureSessionPreset1280x720]) {
    session.sessionPreset = AVCaptureSessionPreset1280x720;
  } else if (self.width == 1920 && self.height == 1080 && [session canSetSessionPreset:AVCaptureSessionPreset1920x1080]) {
    session.sessionPreset = AVCaptureSessionPreset1920x1080;
  }
  if (![session canAddInput:input]) {
    [session commitConfiguration];
    atomic_store_explicit((_Atomic uint32_t *)&self.shm->status, WSD_CAMERA_STATUS_ERROR, memory_order_release);
    return -EIO;
  }
  [session addInput:input];

  /* Select the closest matching native format for the requested resolution. */
  AVCaptureDeviceFormat *bestFmt = nil;
  int bestRank = INT_MAX;
  uint64_t bestDist = UINT64_MAX;
  for (AVCaptureDeviceFormat *f in dev.formats) {
    CMVideoDimensions d = CMVideoFormatDescriptionGetDimensions(f.formatDescription);
    if (d.width <= 0 || d.height <= 0) continue;
    int rank = (d.width == (int32_t)self.width && d.height == (int32_t)self.height)
                   ? 0
                   : ((d.width >= (int32_t)self.width && d.height >= (int32_t)self.height) ? 1 : 2);
    int64_t dw = (int64_t)d.width - (int64_t)self.width;
    int64_t dh = (int64_t)d.height - (int64_t)self.height;
    uint64_t dist = (uint64_t)(dw * dw + dh * dh);
    if (rank < bestRank || (rank == bestRank && dist < bestDist)) {
      bestRank = rank;
      bestDist = dist;
      bestFmt = f;
    }
  }
  if (bestFmt && [dev lockForConfiguration:&err]) {
    dev.activeFormat = bestFmt;
    double targetFps = reqFps > 0 ? (double)reqFps : 30.0;
    for (AVFrameRateRange *r in bestFmt.videoSupportedFrameRateRanges) {
      if (targetFps >= r.minFrameRate - 0.1 && targetFps <= r.maxFrameRate + 0.1) {
        CMTime dur = CMTimeMake(1, (int32_t)(reqFps > 0 ? reqFps : 30));
        dev.activeVideoMinFrameDuration = dur;
        dev.activeVideoMaxFrameDuration = dur;
        break;
      }
    }
    [dev unlockForConfiguration];
  }

  AVCaptureVideoDataOutput *output = [AVCaptureVideoDataOutput new];
  output.alwaysDiscardsLateVideoFrames = YES;
  output.videoSettings = @{(id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA)};
  self.sampleQueue = dispatch_queue_create(
      "wsd.camera.sample", dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INITIATED, 0));
  [output setSampleBufferDelegate:self queue:self.sampleQueue];
  if (![session canAddOutput:output]) {
    [session commitConfiguration];
    atomic_store_explicit((_Atomic uint32_t *)&self.shm->status, WSD_CAMERA_STATUS_ERROR, memory_order_release);
    return -EIO;
  }
  [session addOutput:output];
  [session commitConfiguration];

  /* On macOS, AVCaptureSession's commitConfiguration can reset dev.activeFormat to the
   * sessionPreset default, so re-apply the exact native format and frame duration after commit. */
  if (bestFmt && [dev lockForConfiguration:&err]) {
    dev.activeFormat = bestFmt;
    double targetFps = reqFps > 0 ? (double)reqFps : 30.0;
    for (AVFrameRateRange *r in bestFmt.videoSupportedFrameRateRanges) {
      if (targetFps >= r.minFrameRate - 0.1 && targetFps <= r.maxFrameRate + 0.1) {
        CMTime dur = CMTimeMake(1, (int32_t)(reqFps > 0 ? reqFps : 30));
        dev.activeVideoMinFrameDuration = dur;
        dev.activeVideoMaxFrameDuration = dur;
        break;
      }
    }
    [dev unlockForConfiguration];
  }

  self.session = session;
  self.output = output;
  atomic_store_explicit((_Atomic uint32_t *)&self.shm->status, WSD_CAMERA_STATUS_STREAMING, memory_order_release);
  [session startRunning];
  LOG("camera stream %u: started '%s' (%ux%u @ %u fps)", self.streamId,
      dev.localizedName.UTF8String ?: "camera", self.width, self.height, reqFps ? reqFps : 30u);
  return 0;
}

- (void)captureOutput:(AVCaptureOutput *)output
    didOutputSampleBuffer:(CMSampleBufferRef)sampleBuffer
           fromConnection:(AVCaptureConnection *)connection {
  (void)output; (void)connection;
  if (self.stopped || !self.shm || !self.pixels) return;
  CVImageBufferRef img = CMSampleBufferGetImageBuffer(sampleBuffer);
  if (!img) return;
  if (CVPixelBufferLockBaseAddress(img, kCVPixelBufferLock_ReadOnly) != kCVReturnSuccess) return;

  size_t srcW = CVPixelBufferGetWidth(img);
  size_t srcH = CVPixelBufferGetHeight(img);
  size_t srcStride = CVPixelBufferGetBytesPerRow(img);
  const uint8_t *srcBase = (const uint8_t *)CVPixelBufferGetBaseAddress(img);
  if (srcBase && srcW > 0 && srcH > 0) {
    uint64_t nextSeq = _seq + 1;
    uint32_t dstW = self.width, dstH = self.height;
    uint8_t *dstBase = self.pixels + (size_t)(nextSeq & 1ULL) * self.frameBytes;
    if (srcW == dstW && srcH == dstH) {
      for (uint32_t y = 0; y < dstH; y++) {
        const uint8_t *s = srcBase + (size_t)y * srcStride;
        uint8_t *d = dstBase + (size_t)y * dstW * 3u;
        for (uint32_t x = 0; x < dstW; x++) {
          d[0] = s[0]; /* B */
          d[1] = s[1]; /* G */
          d[2] = s[2]; /* R */
          s += 4;
          d += 3;
        }
      }
    } else {
      /* Aspect-preserving center-crop + bilinear downsample so 16:9 sensors never stretch
       * when a guest requests 4:3 (e.g. 640x480). */
      double srcAspect = (double)srcW / (double)srcH;
      double dstAspect = (double)dstW / (double)dstH;
      double cropX = 0.0, cropY = 0.0, cropW = (double)srcW, cropH = (double)srcH;
      if (srcAspect > dstAspect + 1e-4) {
        cropW = (double)srcH * dstAspect;
        cropX = ((double)srcW - cropW) * 0.5;
      } else if (dstAspect > srcAspect + 1e-4) {
        cropH = (double)srcW / dstAspect;
        cropY = ((double)srcH - cropH) * 0.5;
      }
      for (uint32_t y = 0; y < dstH; y++) {
        double fy = cropY + ((double)y + 0.5) * cropH / (double)dstH - 0.5;
        if (fy < 0.0) fy = 0.0;
        size_t y0 = (size_t)fy;
        if (y0 >= srcH) y0 = srcH - 1;
        size_t y1 = (y0 + 1 < srcH) ? y0 + 1 : y0;
        double wy = fy - (double)y0;
        if (wy < 0.0) wy = 0.0;
        if (wy > 1.0) wy = 1.0;
        uint32_t iy1 = (uint32_t)(wy * 256.0 + 0.5);
        uint32_t iy0 = 256u - iy1;
        const uint8_t *row0 = srcBase + y0 * srcStride;
        const uint8_t *row1 = srcBase + y1 * srcStride;
        uint8_t *d = dstBase + (size_t)y * dstW * 3u;
        for (uint32_t x = 0; x < dstW; x++) {
          double fx = cropX + ((double)x + 0.5) * cropW / (double)dstW - 0.5;
          if (fx < 0.0) fx = 0.0;
          size_t x0 = (size_t)fx;
          if (x0 >= srcW) x0 = srcW - 1;
          size_t x1 = (x0 + 1 < srcW) ? x0 + 1 : x0;
          double wx = fx - (double)x0;
          if (wx < 0.0) wx = 0.0;
          if (wx > 1.0) wx = 1.0;
          uint32_t ix1 = (uint32_t)(wx * 256.0 + 0.5);
          uint32_t ix0 = 256u - ix1;
          const uint8_t *p00 = row0 + x0 * 4u;
          const uint8_t *p10 = row0 + x1 * 4u;
          const uint8_t *p01 = row1 + x0 * 4u;
          const uint8_t *p11 = row1 + x1 * 4u;
          uint32_t w00 = ix0 * iy0, w10 = ix1 * iy0, w01 = ix0 * iy1, w11 = ix1 * iy1;
          d[0] = (uint8_t)((p00[0] * w00 + p10[0] * w10 + p01[0] * w01 + p11[0] * w11 + 32768u) >> 16);
          d[1] = (uint8_t)((p00[1] * w00 + p10[1] * w10 + p01[1] * w01 + p11[1] * w11 + 32768u) >> 16);
          d[2] = (uint8_t)((p00[2] * w00 + p10[2] * w10 + p01[2] * w01 + p11[2] * w11 + 32768u) >> 16);
          d += 3;
        }
      }
    }
    _seq = nextSeq;
    self.shm->timestamp_ns = now_ns();
    atomic_store_explicit((_Atomic uint32_t *)&self.shm->status, WSD_CAMERA_STATUS_STREAMING, memory_order_relaxed);
    atomic_store_explicit((_Atomic uint64_t *)&self.shm->frame_seq, nextSeq, memory_order_release);
    if (nextSeq == 1) {
      LOG("camera stream %u: first frame delivered (%ux%u, src=%zux%zu)", self.streamId, dstW, dstH, srcW, srcH);
    }

    if (atomic_exchange_explicit(&_pendingNotify, 1, memory_order_acq_rel) == 0) {
      __weak WsdCamera *weakCam = self;
      dispatch_async(dispatch_get_main_queue(), ^{
        WsdCamera *cam = weakCam;
        if (!cam || cam.stopped) return;
        atomic_store_explicit(&cam->_pendingNotify, 0, memory_order_release);
        WsdClient *c = cam.client;
        if (!c || c.dead) return;
        struct wsd_ev_camera_frame ev = {
            cam.streamId,
            WSD_CAMERA_STATUS_STREAMING,
            atomic_load_explicit((_Atomic uint64_t *)&cam.shm->frame_seq, memory_order_acquire),
        };
        [c send:WSD_EV_CAMERA_FRAME payload:&ev len:sizeof(ev) extra:nil];
      });
    }
  }
  CVPixelBufferUnlockBaseAddress(img, kCVPixelBufferLock_ReadOnly);
}

/* On g_camera_queue: stop AVCaptureSession, wait for any in-flight sample callback, then unmap SHM. */
- (void)teardown {
  if (self.stopped) return;
  self.stopped = YES;
  [self.output setSampleBufferDelegate:nil queue:nil];
  if (self.session) {
    if (self.session.running) [self.session stopRunning];
    self.session = nil;
  }
  self.output = nil;
  if (self.sampleQueue) {
    dispatch_sync(self.sampleQueue, ^{});
    self.sampleQueue = nil;
  }
  if (self.map) {
    munmap(self.map, self.mapLen);
    self.map = NULL;
    self.shm = NULL;
    self.pixels = NULL;
  }
  LOG("camera stream %u: stopped", self.streamId);
}
@end

/* The cursor is hidden while the client asks for it, unless one of its windows stopped showing frames. */
static void apply_cursor(void);
static void sync_cursor(void) {
  if (g_headless) return;
  BOOL hide = g_cursor_hide_wanted;
  for (WsdClient *c in g_clients)
    for (WsdWindow *w in c.windows.allValues)
      if (w.stalled) hide = NO;
  if (hide && !g_cursor_hidden) { [NSCursor hide]; g_cursor_hidden = 1; }
  if (!hide && g_cursor_hidden) { [NSCursor unhide]; g_cursor_hidden = 0; }
  apply_cursor();
}

/* Obelisk's game overlay (its Shift+Tab panel over the game, not an overlay plane) is not an app the user left wsd
 * for. Before it takes the keyboard, Obelisk names the app it covers in the state of a Darwin notification
 * (PROTOCOL.md, "Application"). Covered, wsd keeps its windows at their levels and does not tell its clients
 * (EV_APP_DEACTIVATED): a game in exclusive fullscreen stays in view, where it minimizes itself behind another app.
 * The key window resigns all the same, which gives the pointer and the held keys back (-windowDidResignKey:). */
#define OVERLAY_NOTIFICATION "com.zagrios.obelisk.overlay"
static int g_overlay_token = NOTIFY_TOKEN_INVALID;
static BOOL g_under_overlay; /* wsd resigned for the overlay: its levels and its clients are as when it was active */

static BOOL covered_by_overlay(void) {
  uint64_t state = 0;
  if (notify_get_state(g_overlay_token, &state) != NOTIFY_STATUS_OK) return NO;
  pid_t obelisk = (pid_t)(state >> 32);
  /* a state Obelisk left as it died covers nothing */
  return (pid_t)(uint32_t)state == getpid() && obelisk > 0 && (!kill(obelisk, 0) || errno == EPERM);
}

static NSData *current_pasteboard_utf8(void) {
  NSString *text = [[NSPasteboard generalPasteboard] stringForType:NSPasteboardTypeString];
  if (!text.length) return [NSData data];
  NSData *utf8 = [text dataUsingEncoding:NSUTF8StringEncoding];
  if (!utf8 || utf8.length <= WSD_MAX_PAYLOAD) return utf8 ?: [NSData data];
  const uint8_t *bytes = utf8.bytes;
  NSUInteger len = WSD_MAX_PAYLOAD;
  while (len > 0 && (bytes[len] & 0xC0) == 0x80) len--;
  return [NSData dataWithBytes:bytes length:len];
}

static void push_clipboard_to_client(WsdClient *client) {
  NSPasteboard *pb = [NSPasteboard generalPasteboard];
  g_clipboard_change_count = pb.changeCount;
  NSData *utf8 = current_pasteboard_utf8();
  [client send:WSD_EV_CLIPBOARD payload:utf8.length ? utf8.bytes : NULL len:(uint32_t)utf8.length extra:nil];
}

static void sync_clipboard_if_changed(BOOL force) {
  NSPasteboard *pb = [NSPasteboard generalPasteboard];
  NSInteger cc = pb.changeCount;
  if (!force && cc == g_clipboard_change_count) return;
  g_clipboard_change_count = cc;
  if (!g_clients.count) return;
  NSData *utf8 = current_pasteboard_utf8();
  for (WsdClient *c in g_clients)
    [c send:WSD_EV_CLIPBOARD payload:utf8.length ? utf8.bytes : NULL len:(uint32_t)utf8.length extra:nil];
  LOG("clipboard: synced %lu UTF-8 bytes from macOS to %lu client(s)",
      (unsigned long)utf8.length, (unsigned long)g_clients.count);
}

/* The levels of wsd's windows on the active Space, set as Wine's Mac driver sets them (-[WineApplicationController
 * adjustWindowLevels:]): back to front in the window server's order, each window takes the level its own state asks
 * for (-levelForActive:) and at least the level of every window behind it, so that a window in front of a fullscreen
 * one (a dialog, a crash box) rises with it instead of hiding under it, and topmost windows stay above all others.
 * Windows on other Spaces keep theirs until that Space is the active one. */
static void adjust_levels(BOOL active) {
  if (g_headless) return;
  if (g_under_overlay) active = YES;
  NSMutableDictionary<NSNumber *, WsdWindow *> *byNumber = [NSMutableDictionary dictionary];
  for (WsdClient *c in g_clients)
    for (WsdWindow *w in c.windows.allValues)
      if (w.window) byNumber[@(w.window.windowNumber)] = w;
  NSMutableArray<WsdWindow *> *order = [NSMutableArray array]; /* front to back, the floating windows first */
  NSUInteger floating = 0;
  for (NSNumber *n in [NSWindow windowNumbersWithOptions:0]) {
    WsdWindow *w = byNumber[n];
    if (!w || w.nativeFullscreen || w.nativeFullscreenTransition) continue;
    if ([w floatsForActive:active]) [order insertObject:w atIndex:floating++];
    else [order addObject:w];
  }
  NSWindowLevel maxLevel = NSIntegerMin, maxOther = NSNormalWindowLevel;
  WsdWindow *prev = nil;
  for (WsdWindow *w in order.reverseObjectEnumerator) {
    NSWindowLevel level = [w levelForActive:active], old = w.window.level;
    BOOL floats = [w floatsForActive:active];
    if (floats && level <= maxOther) level = maxOther + 1;
    if (level < maxLevel) level = maxLevel;
    else maxLevel = level;
    if (!floats && level > maxOther) maxOther = level;
    if (level != old) {
      w.window.level = level;
      /* raised: to the back of its new level, still in front of the windows set before it; lowered: to the front of
       * its new level, which going back to front keeps the order */
      if (level < old) [w.window orderFront:nil];
      else if (prev) [w.window orderWindow:NSWindowAbove relativeTo:prev.window.windowNumber];
      else [w.window orderBack:nil];
    }
    prev = w;
  }
}

/* The screen with the menu bar: the client's display, and the origin of the pixel coordinates wsd exchanges with it.
 * NSScreen.mainScreen is the screen of the key window, which moves (2026-10-04: with Obelisk on the MacBook's screen,
 * Rocket League got 3024x1964 while its window was on a 2560x1440 one, and its picture overflowed). */
struct WsdPrimaryScreenCache {
  BOOL valid;
  NSRect frame;
  NSRect visibleFrame;
  double backingScaleFactor;
  NSInteger maximumFramesPerSecond;
};
static struct WsdPrimaryScreenCache g_primary_screen_cache;

static NSScreen *primary_screen(void) {
  return NSScreen.screens.firstObject ?: NSScreen.mainScreen;
}

static void invalidate_primary_screen_cache(void) {
  g_primary_screen_cache.valid = NO;
}

static void display_reconfig_cb(CGDirectDisplayID display, CGDisplayChangeSummaryFlags flags, void *userInfo) {
  (void)display; (void)userInfo;
  if (flags & kCGDisplayBeginConfigurationFlag) return;
  dispatch_async(dispatch_get_main_queue(), ^{
    invalidate_primary_screen_cache();
  });
}

static struct WsdPrimaryScreenCache primary_screen_metrics(void) {
  if (!g_primary_screen_cache.valid) {
    NSScreen *sc = primary_screen();
    if (sc) {
      g_primary_screen_cache.frame = sc.frame;
      g_primary_screen_cache.visibleFrame = sc.visibleFrame;
      g_primary_screen_cache.backingScaleFactor = sc.backingScaleFactor > 0.0 ? sc.backingScaleFactor : 1.0;
      g_primary_screen_cache.maximumFramesPerSecond = MAX(sc.maximumFramesPerSecond, 60L);
    } else {
      g_primary_screen_cache.frame = NSMakeRect(0, 0, 1920, 1080);
      g_primary_screen_cache.visibleFrame = g_primary_screen_cache.frame;
      g_primary_screen_cache.backingScaleFactor = 1.0;
      g_primary_screen_cache.maximumFramesPerSecond = 60L;
    }
    g_primary_screen_cache.valid = YES;
  }
  return g_primary_screen_cache;
}

/* The effective scale, in pixels per point on each axis: the real backing scale lowered by the render percent, then
 * by the display mode a game chose (SET_DISPLAY_MODE) so that the desktop has the size of that mode, whatever its
 * aspect ratio (the picture is stretched to the screen). Never below what keeps the desktop at 640x480 pixels, never
 * above the real scale; the two axes differ only under a display mode. See PROTOCOL.md, "Render percent" and "Display
 * mode". with_mode NO leaves the game's mode out: the native screen as the render percent shows it. */
static WsdScale scale_at(NSWindow *w, BOOL with_mode) {
  if (g_headless) return (WsdScale){1.0, 1.0};
  BOOL moded = with_mode && (g_mode_width_px || g_mode_height_px);
  BOOL lowered = g_render_fraction < 1.0 || moded;
  struct WsdPrimaryScreenCache pm = (!w || lowered) ? primary_screen_metrics() : (struct WsdPrimaryScreenCache){0};
  double s = w ? w.backingScaleFactor : pm.backingScaleFactor;
  s = s > 0 ? s : 1.0;
  WsdScale r = {s, s};
  if (lowered) {
    NSSize pt = pm.frame.size;
    if (g_render_fraction < 1.0) {
      double min_scale = MAX(640.0 / pt.width, 480.0 / pt.height);
      r.x = r.y = MIN(s, MAX(s * g_render_fraction, min_scale));
    }
    if (g_mode_width_px && moded) r.x = MIN(r.x, MAX(g_mode_width_px / pt.width, 640.0 / pt.width));
    if (g_mode_height_px && moded) r.y = MIN(r.y, MAX(g_mode_height_px / pt.height, 480.0 / pt.height));
  }
  return r;
}
static WsdScale backing_scale_xy(NSWindow *w) { return scale_at(w, YES); }
/* For what has no axes: the scale of a cursor image, a layer. */
static double backing_scale(NSWindow *w) { return scale_at(w, YES).x; }

/* What HELLO and EV_DISPLAY give a client: the screen with the menu bar in pixels, and its work area. */
static struct wsd_hello_reply display_info(void) {
  struct WsdPrimaryScreenCache pm = primary_screen_metrics();
  if (g_headless) {
    uint32_t hz = (uint32_t)MAX(pm.maximumFramesPerSecond, 60L);
    struct wsd_hello_reply r = {WSD_PROTOCOL_VERSION, getpid(), kHeadlessWidth, kHeadlessHeight, hz, 1000,
                                0, 0, kHeadlessWidth, kHeadlessHeight, kHeadlessWidth, kHeadlessHeight};
    return r;
  }
  WsdScale s = backing_scale_xy(nil), n = scale_at(nil, NO);
  NSRect vf = pm.visibleFrame; /* without the menu bar and the Dock */
  struct wsd_hello_reply r = {WSD_PROTOCOL_VERSION, getpid(), (uint32_t)lround(pm.frame.size.width * s.x),
                              (uint32_t)lround(pm.frame.size.height * s.y), (uint32_t)pm.maximumFramesPerSecond,
                              (uint32_t)lround(s.x * 1000), (int32_t)lround((vf.origin.x - pm.frame.origin.x) * s.x),
                              (int32_t)lround((NSMaxY(pm.frame) - NSMaxY(vf)) * s.y),
                              (uint32_t)lround(vf.size.width * s.x), (uint32_t)lround(vf.size.height * s.y),
                              (uint32_t)lround(pm.frame.size.width * n.x), (uint32_t)lround(pm.frame.size.height * n.y)};
  return r;
}
static struct wsd_hello_reply g_display; /* the screen the clients were last told of */

static NSCursor *system_cursor(uint32_t cursor) {
  switch (cursor) {
  case WSD_CURSOR_ARROW: return NSCursor.arrowCursor;
  case WSD_CURSOR_IBEAM: return NSCursor.IBeamCursor;
  case WSD_CURSOR_CROSSHAIR: return NSCursor.crosshairCursor;
  case WSD_CURSOR_RESIZE_LEFT_RIGHT: return NSCursor.resizeLeftRightCursor;
  case WSD_CURSOR_RESIZE_UP_DOWN: return NSCursor.resizeUpDownCursor;
  case WSD_CURSOR_NOT_ALLOWED: return NSCursor.operationNotAllowedCursor;
  case WSD_CURSOR_POINTING_HAND: return NSCursor.pointingHandCursor;
  case WSD_CURSOR_CLOSED_HAND: return NSCursor.closedHandCursor;
  case WSD_CURSOR_DRAG_COPY: return NSCursor.dragCopyCursor;
  case WSD_CURSOR_DRAG_LINK: return NSCursor.dragLinkCursor;
  }
  return nil;
}

static BOOL pointer_over_content(void) {
  if (g_headless) return NO;
  NSPoint p = NSEvent.mouseLocation;
  NSWindow *w = [NSApp windowWithWindowNumber:[NSWindow windowNumberAtPoint:p belowWindowWithWindowNumber:0]];
  return [w isKindOfClass:WsdNSWindow.class] && NSPointInRect([w convertPointFromScreen:p], w.contentView.frame);
}

/* While wsd hides the cursor its windows show an empty one: macOS shows the cursor again by itself (Dock, menu bar,
 * Mission Control, screenshots) with the hide still counted. */
static NSCursor *shown_cursor(void) {
  static NSCursor *empty;
  if (!g_cursor_hidden) return g_cursor ?: NSCursor.arrowCursor;
  if (!empty) {
    NSBitmapImageRep *rep = [[NSBitmapImageRep alloc] initWithBitmapDataPlanes:NULL pixelsWide:1 pixelsHigh:1
        bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO colorSpaceName:NSDeviceRGBColorSpace
        bytesPerRow:4 bitsPerPixel:32];
    memset(rep.bitmapData, 0, 4);
    NSImage *image = [[NSImage alloc] initWithSize:NSMakeSize(1, 1)];
    [image addRepresentation:rep];
    empty = [[NSCursor alloc] initWithImage:image hotSpot:NSZeroPoint];
  }
  return empty;
}

/* Shows the cursor at once when the pointer is over the content of one of wsd's windows; anywhere else it comes with
 * the next -cursorUpdate:, when the pointer enters a window. */
static void apply_cursor(void) {
  if (NSApp.active && pointer_over_content()) [shown_cursor() set];
}

/* CGCursorIsVisible() always answers 1, so redo the empty cursor and the hide (count kept at one) on moves over wsd's
 * windows, on activation and on key; never over another app's window. The pointer is looked up at most every 100 ms:
 * that asks the window server, and moves come up to a thousand times a second. */
static void reassert_cursor_hide(void) {
  if (!g_cursor_hidden || !NSApp.active) return;
  if (!pointer_over_content()) return;
  [shown_cursor() set];
  [NSCursor unhide];
  [NSCursor hide];
}

static void reassert_cursor_hide_motion(void) {
  static uint64_t last;
  uint64_t now = now_ns();
  if (!g_cursor_hidden || !NSApp.active || now - last < 2000 * NSEC_PER_MSEC) return;
  last = now;
  if (!pointer_over_content()) return;
  [shown_cursor() set];
}

/* WSD_STYLE_* to an AppKit style mask: a titled window gets the macOS title bar and buttons; borderless otherwise
 * (the client draws any frame itself). */
static NSWindowStyleMask style_mask(uint32_t style) {
  NSWindowStyleMask mask = 0;
  if (style & WSD_STYLE_BORDERLESS) return NSWindowStyleMaskBorderless;
  if (style & WSD_STYLE_TITLED) mask |= NSWindowStyleMaskTitled;
  if (style & WSD_STYLE_CLOSABLE) mask |= NSWindowStyleMaskClosable;
  if (style & WSD_STYLE_RESIZABLE) mask |= NSWindowStyleMaskResizable;
  if (style & WSD_STYLE_MINIATURIZABLE) mask |= NSWindowStyleMaskMiniaturizable;
  return mask;
}

/* ---------------------------------------------------------------- view and input */

static CAMetalLayer *make_metal_layer(void) {
  CAMetalLayer *l = [CAMetalLayer layer];
  l.device = g_dev;
  l.pixelFormat = MTLPixelFormatBGRA8Unorm;
  /* Clients write sRGB-encoded pixels (Win32 GDI, D3D swapchains in UNORM): tag the layer as sRGB so the window
   * server color-matches it to the display instead of showing the raw values in the display's own space. */
  CGColorSpaceRef srgb = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  l.colorspace = srgb;
  CGColorSpaceRelease(srgb);
  /* Opaque and black: Win32 GDI never writes alpha (its pixels have alpha 0), and a window shown before its first
   * frame must not let the window's grey background through (2026-10-03: Rocket League's startup window). */
  l.opaque = YES;
  l.backgroundColor = CGColorGetConstantColor(kCGColorBlack);
  l.framebufferOnly = YES;
  l.maximumDrawableCount = 3;
  l.displaySyncEnabled = !should_disable_display_sync();
  l.allowsNextDrawableTimeout = YES;
  l.contentsGravity = kCAGravityResize;
  return l;
}



@implementation WsdView
- (BOOL)acceptsFirstResponder { return YES; }
- (BOOL)acceptsFirstMouse:(NSEvent *)e { return YES; }
- (BOOL)wantsUpdateLayer { return YES; }
- (CALayer *)makeBackingLayer {
  return make_metal_layer();
}
- (WsdWindow *)ww { return (WsdWindow *)self.owner; }
- (uint32_t)synth { return g_injecting ? WSD_KEY_SYNTHETIC : 0; }
- (uint64_t)evNs:(NSEvent *)e { return (uint64_t)(e.timestamp * 1e9); }
- (void)pixelPoint:(NSEvent *)e x:(float *)x y:(float *)y {
  NSPoint p = [self convertPoint:e.locationInWindow fromView:nil];
  WsdScale s = [self.ww pointerScale];
  *x = (float)(p.x * s.x);
  *y = (float)((self.bounds.size.height - p.y) * s.y);
}
/* WSD_KEY_ISO for a key of an ISO keyboard. The type comes with each key event: a MacBook's keyboard and an external
 * one may differ. */
- (uint32_t)iso:(NSEvent *)e {
  CGEventRef cg = e.CGEvent;
  int64_t type = cg ? CGEventGetIntegerValueField(cg, kCGKeyboardEventKeyboardType) : 0;
  return type && KBGetLayoutType((int16_t)type) == kKeyboardISO ? WSD_KEY_ISO : 0;
}
- (void)sendShortcutKey:(uint32_t)vk down:(BOOL)down mods:(uint32_t)mods {
  uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
  struct wsd_ev_key k = {self.ww.windowId, (down ? WSD_KEY_DOWN : 0) | WSD_KEY_SYNTHETIC, vk, mods, now};
  [self.ww noteKey:vk down:down];
  [self.ww sendEvent:WSD_EV_KEY payload:&k len:sizeof(k) extra:nil];
}

- (BOOL)performKeyEquivalent:(NSEvent *)e {
  NSEventModifierFlags mods = e.modifierFlags & NSEventModifierFlagDeviceIndependentFlagsMask;
  if (e.type == NSEventTypeKeyDown && mods == NSEventModifierFlagCommand) {
    uint32_t key = 0;
    switch (e.keyCode) {
    case kVK_ANSI_V:
      sync_clipboard_if_changed(NO);
      key = kVK_ANSI_V;
      break;
    case kVK_ANSI_C: key = kVK_ANSI_C; break;
    case kVK_ANSI_X: key = kVK_ANSI_X; break;
    case kVK_ANSI_A: key = kVK_ANSI_A; break;
    default: break;
    }
    if (key) {
      if ([self.ww.heldKeys containsIndex:kVK_Command])
        [self sendShortcutKey:kVK_Command down:NO mods:0];
      if ([self.ww.heldKeys containsIndex:kVK_RightCommand])
        [self sendShortcutKey:kVK_RightCommand down:NO mods:0];
      uint32_t ctrl_mod = (uint32_t)(NSEventModifierFlagControl >> 16);
      [self sendShortcutKey:kVK_Control down:YES mods:ctrl_mod];
      [self sendShortcutKey:key down:YES mods:ctrl_mod];
      [self sendShortcutKey:key down:NO mods:ctrl_mod];
      [self sendShortcutKey:kVK_Control down:NO mods:0];
      return YES;
    }
  }
  return [super performKeyEquivalent:e];
}

- (void)key:(NSEvent *)e down:(BOOL)down {
  struct wsd_ev_key k = {self.ww.windowId,
                         (down ? WSD_KEY_DOWN : 0) | (e.isARepeat ? WSD_KEY_REPEAT : 0) | [self iso:e] | [self synth],
                         e.keyCode, (uint32_t)(e.modifierFlags >> 16), [self evNs:e]};
  NSData *chars = [e.characters dataUsingEncoding:NSUTF8StringEncoding] ?: [NSData data];
  [self.ww noteKey:e.keyCode down:down];
  [self.ww sendEvent:WSD_EV_KEY payload:&k len:sizeof(k) extra:chars];
}
- (int)queryInputMethod {
  TISInputSourceRef source = TISCopyCurrentKeyboardInputSource();
  if (!source) return -1;
  CFStringRef type = TISGetInputSourceProperty(source, kTISPropertyInputSourceType);
  BOOL ime = type && (CFEqual(type, kTISTypeKeyboardInputMode) ||
                      CFEqual(type, kTISTypeKeyboardInputMethodWithoutModes) ||
                      CFEqual(type, kTISTypeKeyboardInputMethodModeEnabled));
  CFRelease(source);
  return ime;
}
- (BOOL)usesInputMethod {
  if (g_ime_source < 0) g_ime_source = [self queryInputMethod];
  return g_ime_source > 0;
}
- (BOOL)manualTextInput {
  return _inputMode == InputUnlocked;
}
- (BOOL)imeAllowed {
  if (!self.imeEnabled || _inputMode == InputRawKeys || g_injecting || g_relative_global ||
      self.ww.relative || !self.window.keyWindow) return NO;
  /* Some games draw their own pointer while keeping the system cursor hidden.
   * Only a user-selected override may compose without a caret and a visible cursor. */
  if ([self manualTextInput]) return YES;
  return !g_cursor_hidden && !g_cursor_hide_wanted && (self.hasImeRect || self.imeOpen);
}
- (void)resetTextFocus {
  self.imeOpen = self.hasImeRect = NO;
  [self cancelComposition];
}
- (void)chooseInputMode:(NSMenuItem *)item {
  if (!self.imeEnabled) return;
  g_ime_source = -1;
  if (_inputMode == item.tag) return;
  _inputMode = item.tag;
  [self cancelComposition];
}
- (BOOL)validateMenuItem:(NSMenuItem *)item {
  if (item.action != @selector(chooseInputMode:)) return YES;
  item.state = self.imeEnabled && _inputMode == item.tag ? NSControlStateValueOn : NSControlStateValueOff;
  return self.imeEnabled;
}
- (BOOL)hasMarkedText { return _preedit.length != 0; }
- (NSRange)markedRange { return NSMakeRange(self.hasMarkedText ? 0 : NSNotFound, _preedit.length); }
- (NSRange)selectedRange { return self.hasMarkedText ? _selection : NSMakeRange(0, 0); }
- (NSArray *)validAttributesForMarkedText { return @[]; }
- (NSUInteger)characterIndexForPoint:(NSPoint)p { return NSNotFound; }
- (NSInteger)windowLevel { return self.window.level; }
- (NSAttributedString *)attributedSubstringForProposedRange:(NSRange)r actualRange:(NSRangePointer)actual {
  if (r.location >= _preedit.length) return nil;
  r.length = MIN(r.length, _preedit.length - r.location);
  if (actual) *actual = r;
  return [[NSAttributedString alloc] initWithString:[_preedit substringWithRange:r]];
}
- (NSRect)firstRectForCharacterRange:(NSRange)r actualRange:(NSRangePointer)actual {
  if (actual) *actual = r;
  if (self.hasImeRect) {
    NSRect rect = self.imeRectPx;
    CGPoint start = [self.ww screenPointForPixel:rect.origin];
    CGPoint end = [self.ww screenPointForPixel:NSMakePoint(NSMaxX(rect), NSMaxY(rect))];
    /* The warp helper uses Quartz's top-left origin. AppKit expects the lower left. */
    return NSMakeRect(start.x, NSMaxY(primary_screen_metrics().frame) - end.y,
                      MAX(1, end.x - start.x), MAX(1, end.y - start.y));
  }
  NSPoint p = _hasClick ? _lastClick : NSMakePoint(NSMidX(self.bounds), 24);
  return [self.window convertRectToScreen:[self convertRect:NSMakeRect(p.x, p.y, 1, 16) toView:nil]];
}

- (void)unmarkText {
  if (!self.hasMarkedText) return;
  _preedit = nil;
  _imeUpdated = YES;
  struct wsd_ev_ime_update ev = {self.ww.windowId, WSD_IME_HAS_COMP};
  [self.ww sendEvent:WSD_EV_IME_UPDATE payload:&ev len:sizeof(ev) extra:nil];
}
- (void)cancelComposition {
  if (!self.hasMarkedText) return;
  [self unmarkText];
  [self.inputContext discardMarkedText];
}
- (void)setMarkedText:(id)value selectedRange:(NSRange)sel replacementRange:(NSRange)replacement {
  if (![self imeAllowed]) return;
  NSString *text = [value isKindOfClass:NSAttributedString.class] ? [value string] : value;
  if (!text) text = @"";
  if (replacement.location <= _preedit.length && _preedit && replacement.length <= _preedit.length - replacement.location) {
    text = [_preedit stringByReplacingCharactersInRange:replacement withString:text];
    if (sel.location <= text.length) sel.location += replacement.location;
  }
  if (!text.length) { [self unmarkText]; return; }
  NSData *bytes = [text dataUsingEncoding:NSUTF8StringEncoding];
  struct wsd_ev_ime_update ev = {self.ww.windowId, WSD_IME_HAS_COMP};
  if (!bytes || bytes.length > WSD_MAX_PAYLOAD - sizeof(ev) || memchr(bytes.bytes, 0, bytes.length)) {
    [self cancelComposition];
    return;
  }
  _imeUpdated = YES;
  _preedit = [text copy];
  sel.location = MIN(sel.location, text.length);
  sel.length = MIN(sel.length, text.length - sel.location);
  _selection = sel;
  ev.comp_len = (uint32_t)bytes.length;
  ev.cursor_begin = (uint32_t)[[text substringToIndex:sel.location] lengthOfBytesUsingEncoding:NSUTF8StringEncoding];
  ev.cursor_end = (uint32_t)[[text substringToIndex:NSMaxRange(sel)] lengthOfBytesUsingEncoding:NSUTF8StringEncoding];
  [self.ww sendEvent:WSD_EV_IME_UPDATE payload:&ev len:sizeof(ev) extra:bytes];
  [self.inputContext invalidateCharacterCoordinates];
}
- (void)insertText:(id)value replacementRange:(NSRange)replacement {
  if (![self imeAllowed]) return;
  NSString *text = [value isKindOfClass:NSAttributedString.class] ? [value string] : value;
  /* Some IMEs have their own English mode. Leave a plain keystroke to the game. */
  if (_plainKey && !_imeUpdated && text.length == 1 && [text characterAtIndex:0] < 128) {
    _rawKey = YES;
    return;
  }
  NSData *bytes = [text dataUsingEncoding:NSUTF8StringEncoding];
  if (!bytes.length || memchr(bytes.bytes, 0, bytes.length)) { [self unmarkText]; return; }
  _imeUpdated = YES;
  _preedit = nil;
  /* A long commit (e.g. dictation) can span packets. Never split a UTF-8 character. */
  const uint8_t *p = bytes.bytes;
  for (NSUInteger i = 0; i < bytes.length;) {
    struct wsd_ev_ime_update ev = {self.ww.windowId, WSD_IME_HAS_RESULT};
    NSUInteger end = MIN(i + WSD_MAX_PAYLOAD - sizeof(ev), bytes.length);
    while (end < bytes.length && (p[end] & 0xc0) == 0x80) end--;
    ev.result_len = (uint32_t)(end - i);
    NSData *part = [bytes subdataWithRange:NSMakeRange(i, end - i)];
    [self.ww sendEvent:WSD_EV_IME_UPDATE payload:&ev len:sizeof(ev) extra:part];
    i = end;
  }
}
- (void)doCommandBySelector:(SEL)selector { _rawKey = YES; }

- (BOOL)handleIMEKey:(NSEvent *)e {
  if (![self imeAllowed]) return NO;
  if (e.modifierFlags & (NSEventModifierFlagCommand | NSEventModifierFlagControl | NSEventModifierFlagOption))
    return NO;
  BOOL marked = self.hasMarkedText;
  if (!marked) {
    NSString *chars = e.charactersIgnoringModifiers;
    unichar c = chars.length ? [chars characterAtIndex:0] : 0;
    if (c <= ' ' || c == 0x7f || (c >= 0xf700 && c <= 0xf8ff)) return NO;
    /* Custom controls may switch sources without a new text focus event. */
    if ([self manualTextInput]) g_ime_source = -1;
    if (![self usesInputMethod]) return NO;
  }
  _plainKey = !marked;
  _rawKey = _imeUpdated = NO;
  NSTextInputContext *context = self.inputContext;
  if ([self manualTextInput] && self.window.firstResponder == self &&
      NSApp.active && NSTextInputContext.currentInputContext != context) [context activate];
  BOOL handled = [context handleEvent:e];
  _plainKey = NO;
  /* Esc dismisses the composition before it can dismiss the game's chat box. */
  if (marked && e.keyCode == kVK_Escape && !_imeUpdated && (!handled || _rawKey))
    [self cancelComposition];
  return _imeUpdated || (handled && !_rawKey);
}
- (void)keyDown:(NSEvent *)e {
  /* A key that started as hardware must also end as hardware, even across a mode switch. */
  if (!e.isARepeat) [_imeKeys removeIndex:e.keyCode];
  if (!(e.isARepeat && [self.ww.heldKeys containsIndex:e.keyCode]) && [self handleIMEKey:e]) {
    if (!_imeKeys) _imeKeys = [NSMutableIndexSet indexSet];
    [_imeKeys addIndex:e.keyCode];
    return;
  }
  if ([_imeKeys containsIndex:e.keyCode]) return;
  /* A game can close chat without moving the pointer or switching windows. A multi-line
   * editor will report its new caret when it handles the raw Return or Tab. */
  if (self.imeEnabled && !g_injecting &&
      ((g_cursor_hide_wanted && ![self manualTextInput]) || e.keyCode == kVK_Return ||
       e.keyCode == kVK_ANSI_KeypadEnter || e.keyCode == kVK_Escape || e.keyCode == kVK_Tab))
    [self resetTextFocus];
  [self key:e down:YES];
}
- (void)keyUp:(NSEvent *)e {
  if ([_imeKeys containsIndex:e.keyCode]) { [_imeKeys removeIndex:e.keyCode]; return; }
  [self key:e down:NO];
}
- (void)flagsChanged:(NSEvent *)e {
  if ([self imeAllowed] && (self.hasMarkedText || [self usesInputMethod])) [self.inputContext handleEvent:e];
  NSEventModifierFlags bit = 0;
  switch (e.keyCode) {
  case kVK_Shift: case kVK_RightShift: bit = NSEventModifierFlagShift; break;
  case kVK_Control: case kVK_RightControl: bit = NSEventModifierFlagControl; break;
  case kVK_Option: case kVK_RightOption: bit = NSEventModifierFlagOption; break;
  case kVK_Command: case kVK_RightCommand: bit = NSEventModifierFlagCommand; break;
  case kVK_CapsLock: [self.ww syncCapsLock:(e.modifierFlags & NSEventModifierFlagCapsLock) != 0]; return;
  case kVK_Function: bit = NSEventModifierFlagFunction; break;
  default: return;
  }
  struct wsd_ev_key k = {self.ww.windowId, ((e.modifierFlags & bit) ? WSD_KEY_DOWN : 0) | [self synth], e.keyCode,
                         (uint32_t)(e.modifierFlags >> 16), [self evNs:e]};
  [self.ww noteKey:e.keyCode down:(e.modifierFlags & bit) != 0];
  [self.ww sendEvent:WSD_EV_KEY payload:&k len:sizeof(k) extra:nil];
}
- (void)button:(NSEvent *)e which:(uint32_t)b down:(BOOL)down {
  struct wsd_ev_button m = {self.ww.windowId, b, down, (uint32_t)(e.modifierFlags >> 16), 0, 0, [self evNs:e]};
  if (down && self.imeEnabled && !g_injecting) {
    [self resetTextFocus];
    _lastClick = [self convertPoint:e.locationInWindow fromView:nil];
    _hasClick = YES;
  }
  [self pixelPoint:e x:&m.x y:&m.y];
  [self.ww sendEvent:WSD_EV_BUTTON payload:&m len:sizeof(m) extra:nil];
}
- (void)mouseDown:(NSEvent *)e { [self button:e which:0 down:YES]; }
- (void)mouseUp:(NSEvent *)e { [self button:e which:0 down:NO]; }
- (void)rightMouseDown:(NSEvent *)e { [self button:e which:1 down:YES]; }
- (void)rightMouseUp:(NSEvent *)e { [self button:e which:1 down:NO]; }
- (void)otherMouseDown:(NSEvent *)e { [self button:e which:(uint32_t)e.buttonNumber down:YES]; }
- (void)otherMouseUp:(NSEvent *)e { [self button:e which:(uint32_t)e.buttonNumber down:NO]; }
- (void)motion:(NSEvent *)e {
  WsdWindow *w = self.ww;
  if (self.window.keyWindow && !(w.relative && g_relative_global)) reassert_cursor_hide_motion();
  CGPoint jump = CGPointZero; /* g_warp_jump, when this is the first move after the warp */
  if (e.timestamp > g_warp_time) {
    jump = g_warp_jump;
    g_warp_jump = CGPointZero;
  }
  if (w.relative) {
    if (w.stalled) return; /* the user's pointer, not the game's camera: a stopped game would get it all at once */
    double dx = e.deltaX, dy = e.deltaY;
    if (fabs(dx - jump.x) + fabs(dy - jump.y) < fabs(dx) + fabs(dy)) { /* never for a zero jump */
      LOG("window %u: first move after a pointer warp (%.0f,%.0f) taken as (%.0f,%.0f)", w.windowId, dx, dy,
          dx - jump.x, dy - jump.y);
      dx -= jump.x;
      dy -= jump.y;
    }
    struct wsd_ev_relative r = {w.windowId, [self synth], (float)dx, (float)dy, [self evNs:e]};
    [w sendEvent:WSD_EV_RELATIVE payload:&r len:sizeof(r) extra:nil];
    return;
  }
  /* the mouse moves macOS queued before a CURSOR_WARP still carry the place the pointer left */
  if (g_warp_time) {
    if (e.timestamp <= g_warp_time) return;
    g_warp_time = 0;
  }
  struct wsd_ev_motion m = {w.windowId, [self synth], 0, 0, [self evNs:e]};
  [self pixelPoint:e x:&m.x y:&m.y];
  /* The clip rectangle holds the pointer only while the game's window has the focus: after Cmd-Tab, a drag that
   * began in the game (a held fire button) still sent moves here, and the pointer was warped back into the game
   * while the user was in another app (Killing Floor, windowed, in a map). */
  if (w.clip && NSApp.active && self.window.isKeyWindow) {
    NSRect c = w.clipPx;
    float cx = fminf(fmaxf(m.x, c.origin.x), c.origin.x + c.size.width - 1);
    float cy = fminf(fmaxf(m.y, c.origin.y), c.origin.y + c.size.height - 1);
    if (cx != m.x || cy != m.y) {
      m.flags |= 1; /* clamped */
      if (!g_injecting && !w.stalled) {
        /* Real pointer left the clip rect: warp it back. */
        CGWarpMouseCursorPosition([w screenPointForPixel:NSMakePoint(cx, cy)]);
        CGAssociateMouseAndMouseCursorPosition(true);
      }
      m.x = cx;
      m.y = cy;
    }
  }
  [w sendEvent:WSD_EV_MOTION payload:&m len:sizeof(m) extra:nil];
}
- (void)mouseMoved:(NSEvent *)e { [self motion:e]; }
- (void)mouseDragged:(NSEvent *)e { [self motion:e]; }
- (void)rightMouseDragged:(NSEvent *)e { [self motion:e]; }
- (void)otherMouseDragged:(NSEvent *)e { [self motion:e]; }
- (void)cursorUpdate:(NSEvent *)e {
  [shown_cursor() set];
  if (g_cursor_hidden) reassert_cursor_hide();
}
- (void)mouseEntered:(NSEvent *)e {
  if (g_cursor_hidden) reassert_cursor_hide();
}
- (void)scrollWheel:(NSEvent *)e {
  uint32_t flags = e.hasPreciseScrollingDeltas ? WSD_WHEEL_PRECISE : 0;
  if (flags) {
    if (e.phase != NSEventPhaseNone) flags |= WSD_WHEEL_GESTURE;
    if (e.phase & (NSEventPhaseBegan | NSEventPhaseMayBegin)) flags |= WSD_WHEEL_BEGIN;
    if (e.phase & (NSEventPhaseEnded | NSEventPhaseCancelled)) flags |= WSD_WHEEL_END;
    if (e.momentumPhase != NSEventPhaseNone) flags |= WSD_WHEEL_MOMENTUM;
  }
  struct wsd_ev_wheel w = {self.ww.windowId, flags | [self synth], (float)e.scrollingDeltaX, (float)e.scrollingDeltaY,
                           [self evNs:e]};
  [self.ww sendEvent:WSD_EV_WHEEL payload:&w len:sizeof(w) extra:nil];
}
@end

/* ---------------------------------------------------------------- windows and present */

@interface WsdOnceFlag : NSObject
@property BOOL fired;
@end
@implementation WsdOnceFlag
@end

static void signal_event_monotonic(id<MTLSharedEvent> ev, uint64_t val) {
  if (!ev) return;
  if (val > ev.signaledValue) ev.signaledValue = val;
}

@implementation WsdWindow
- (void)signalPendingEventIfAny {
  id<MTLSharedEvent> sigEv = self.pendingSignalEvent;
  uint64_t sigVal = self.pendingSignalValue;
  id<MTLSharedEvent> waitEv = self.pendingWaitEvent;
  uint64_t waitVal = self.pendingWaitValue;
  self.pendingWaitEvent = nil;
  self.pendingSignalEvent = nil;
  self.pendingWaitValue = 0;
  self.pendingSignalValue = 0;
  if (!sigEv) return;
  if (waitEv && g_queue) {
    id<MTLCommandBuffer> cb = [g_queue commandBuffer];
    if (cb) {
      [cb encodeWaitForEvent:waitEv value:waitVal];
      [cb encodeSignalEvent:sigEv value:sigVal];
      [cb commit];
      return;
    }
  }
  signal_event_monotonic(sigEv, sigVal);
}
- (void)sendEvent:(uint32_t)type payload:(const void *)p len:(uint32_t)n extra:(NSData *)extra {
  [self.client send:type payload:p len:n extra:extra];
}
/* Wine has one display at (0,0). A fullscreen window covers that many pixels even when AppKit puts it on
 * another display, whose size in points, aspect ratio and backing scale can all differ. */
- (WsdScale)clientScale {
  NSSize v = self.view.bounds.size;
  if (self.fullscreen && v.width > 0 && v.height > 0 && g_display.display_width_px && g_display.display_height_px)
    return (WsdScale){g_display.display_width_px / v.width, g_display.display_height_px / v.height};
  return backing_scale_xy(self.window);
}
/* A Win32 client rectangle can stay the same while its position in the layer changes. The origin in
 * AppKit depends on the view height, and moving between screens can change the scale without a resize. */
- (void)layoutOverlay {
  if (self.directScanout) return;
  CAMetalLayer *layer = self.overlay.overlaySublayer;
  if (!layer) return;
  WsdScale s = [self clientScale];
  NSRect px = self.overlayPx;
  if (px.size.width <= 0 || px.size.height <= 0) return;
  CGRect frame = CGRectMake(px.origin.x / s.x, self.view.bounds.size.height - NSMaxY(px) / s.y,
                            px.size.width / s.x, px.size.height / s.y);
  if (layer.superlayer == self.view.layer && CGRectEqualToRect(layer.frame, frame) && layer.contentsScale == s.x) return;
  [CATransaction begin];
  [CATransaction setDisableActions:YES];
  if (layer.superlayer != self.view.layer) [self.view.layer addSublayer:layer];
  layer.contentsScale = s.x;
  layer.frame = frame;
  [CATransaction commit];
}
- (void)sendResize {
  [self layoutOverlay];
  NSSize sz = self.view.bounds.size;
  WsdScale s = [self clientScale];
  struct wsd_ev_resize r = {self.windowId, (uint32_t)lround(sz.width * s.x), (uint32_t)lround(sz.height * s.y),
                            (uint32_t)lround(s.x * 1000)};
  [self sendEvent:WSD_EV_RESIZE payload:&r len:sizeof(r) extra:nil];
}
/* Client pixels per view point, per axis, for the pointer: the scale, unless the view shows a frame of another size.
 * The layer stretches the client's last frame over the view (kCAGravityResize), and a window can have another size
 * than the client's: AppKit shortens a window taller than the screen to fit below the menu bar while the client keeps
 * its size (2026-11-05: Killing Floor windowed at 2560x1418 px in a 2560x1359 window, and at 2560x1418 in a 2560x1440
 * fullscreen one). The pointer must land where the frame shows things: Killing Floor selected menu items up to 59 px
 * above the pointer. An overlay plane is placed at the scale itself (-overlayAt:), so a window with one keeps it, and
 * so does a window whose overlay was removed until its base plane shows a new frame: a game that recreates its
 * swapchain removes the plane (PRESENT_REGION 0x0) for a moment, and the base plane's last frame may be a GDI one
 * of an older size. */
- (WsdScale)pointerScale {
  WsdScale s = [self clientScale];
  WsdBuffer *b = self.lastBuffer;
  NSSize v = self.view.bounds.size;
  if (!b || self.overlay || self.overlayGone || v.width < 1 || v.height < 1) return s;
  if (fabs(b.width - v.width * s.x) < 1 && fabs(b.height - v.height * s.y) < 1) return s;
  return (WsdScale){b.width / v.width, b.height / v.height};
}
/* Where the view shows client pixel px (from the content's top-left, through -pointerScale as the moves report it),
 * in global display points (origin top-left of the screen with the menu bar), as CGWarpMouseCursorPosition takes. */
- (CGPoint)screenPointForPixel:(NSPoint)px {
  WsdScale s = [self pointerScale];
  NSPoint vp = NSMakePoint(px.x / s.x, self.view.bounds.size.height - px.y / s.y);
  NSPoint sp = [self.window convertPointToScreen:[self.view convertPoint:vp toView:nil]];
  return CGPointMake(sp.x, NSMaxY(primary_screen_metrics().frame) - sp.y);
}
- (BOOL)windowShouldClose:(NSWindow *)sender {
  struct wsd_window w = {self.windowId};
  [self sendEvent:WSD_EV_CLOSE payload:&w len:sizeof(w) extra:nil];
  return NO;
}
- (void)noteKey:(uint32_t)code down:(BOOL)down {
  if (!self.heldKeys) self.heldKeys = [NSMutableIndexSet indexSet];
  if (down)
    [self.heldKeys addIndex:code];
  else
    [self.heldKeys removeIndex:code];
}
- (void)sendKey:(uint32_t)code down:(BOOL)down {
  struct wsd_ev_key k = {self.windowId, down ? WSD_KEY_DOWN : 0, code, (uint32_t)(NSEvent.modifierFlags >> 16),
                         now_ns()};
  [self noteKey:code down:down];
  [self sendEvent:WSD_EV_KEY payload:&k len:sizeof(k) extra:nil];
}
/* Caps Lock is a toggle: macOS sends one flagsChanged for each change, and Wine toggles its state on each press
 * (server/queue.c, set_input_key_state). Each change is a press and a release, as in Wine's Mac driver
 * (-[WineWindow flagsChanged:]): a press when it came on and a release when it went off inverted Wine's state every
 * other time. A change made while another app had the keyboard is given when a window becomes key again. */
- (void)syncCapsLock:(BOOL)on {
  if (on == g_caps_told) return;
  g_caps_told = on;
  [self sendKey:kVK_CapsLock down:YES];
  [self sendKey:kVK_CapsLock down:NO];
}
/* A key released while another app is in front never reaches the window: leaving it releases every key the client
 * holds down, and coming back presses the modifiers the user still holds (2026-10-09: Obelisk's Shift+Tab overlay
 * took the focus between Shift's press and its release, and the game kept running). Command is left out: Cmd+Tab
 * back into the game would tap the Windows key. */
- (void)releaseHeldKeys {
  NSIndexSet *held = [self.heldKeys copy];
  [held enumerateIndexesUsingBlock:^(NSUInteger code, BOOL *stop) {
    [self sendKey:(uint32_t)code down:NO];
  }];
}
- (void)pressHeldModifiers {
  static const uint16_t modifiers[] = {kVK_Shift, kVK_RightShift, kVK_Control, kVK_RightControl, kVK_Option,
                                       kVK_RightOption};
  for (size_t i = 0; i < sizeof(modifiers) / sizeof(modifiers[0]); i++)
    if (CGEventSourceKeyState(kCGEventSourceStateHIDSystemState, modifiers[i]) &&
        ![self.heldKeys containsIndex:modifiers[i]])
      [self sendKey:modifiers[i] down:YES];
}
- (void)windowDidBecomeKey:(NSNotification *)n {
  g_ime_source = -1;
  /* the window is key: a relative-mode window takes the pointer once it shows frames, whether it held it before or
   * its request came while the window was not key (see WSD_RELATIVE_MOUSE) */
  if (self.relative && !g_relative_global && !self.stalled) {
    CGError e = CGAssociateMouseAndMouseCursorPosition(false);
    g_relative_global = (e == kCGErrorSuccess);
    LOG("window %u: focus back, relative mouse resumed (%d)", self.windowId, e);
  }
  struct wsd_window_flag f = {self.windowId, 1};
  [self sendEvent:WSD_EV_FOCUS payload:&f len:sizeof(f) extra:nil];
  [self pressHeldModifiers];
  [self syncCapsLock:(NSEvent.modifierFlags & NSEventModifierFlagCapsLock) != 0];
  sync_clipboard_if_changed(NO);
  reassert_cursor_hide();
}
- (void)windowDidResignKey:(NSNotification *)n {
  [self.view resetTextFocus];
  g_warp_jump = CGPointZero; /* the next moves are no longer this window's */
  /* The pointer disassociation is global: leaving the window (Cmd+Tab, another app, a notification) must give the
   * user their cursor back at once, whatever the game does with the focus event (2026-10-03 session: the cursor
   * stayed captured and the user had to kill wsd). */
  if (self.relative && g_relative_global) {
    CGAssociateMouseAndMouseCursorPosition(true);
    g_relative_global = NO;
    LOG("window %u: focus lost, relative mouse suspended", self.windowId);
  }
  [self releaseHeldKeys];
  struct wsd_window_flag f = {self.windowId, 0};
  [self sendEvent:WSD_EV_FOCUS payload:&f len:sizeof(f) extra:nil];
}
/* A window that holds the pointer (relative mode or a clip rectangle) but has shown no new frame for STALL_NS gives
 * it back and shows the cursor: a frozen game must not keep the Mac's mouse (2026-10-11: ELDEN RING froze in game
 * with the mouse captured, and the user could no longer do anything). Nothing is watched before the window's first
 * frame. The client is not told: its relative mode and clip come back with the next frame shown. */
- (void)checkStalled:(uint64_t)now {
  if (self.stalled || !self.shownNs || now - self.shownNs < STALL_NS || (!self.relative && !self.clip)) return;
  self.stalled = YES;
  if (self.relative && g_relative_global) {
    CGAssociateMouseAndMouseCursorPosition(true);
    g_relative_global = NO;
  }
  sync_cursor();
  LOG("window %u: no frame shown for %.1f s, pointer and cursor given back", self.windowId,
      (now - self.shownNs) / 1e9);
}
- (void)frameShownAt:(uint64_t)ns {
  uint64_t gap = ns - self.shownNs;
  self.shownNs = ns;
  if (!self.stalled) return;
  self.stalled = NO;
  CGError e = kCGErrorSuccess;
  BOOL take = self.relative && !g_relative_global && self.window.keyWindow;
  if (take) {
    e = CGAssociateMouseAndMouseCursorPosition(false);
    g_relative_global = (e == kCGErrorSuccess);
  }
  sync_cursor();
  if (take)
    LOG("window %u: frames shown again after %.1f s, relative mouse resumed (%d)", self.windowId, gap / 1e9, e);
  else
    LOG("window %u: frames shown again after %.1f s", self.windowId, gap / 1e9);
}
- (void)refreshOverlayFrame {
  WsdWindow *o = self.overlay;
  if (!o || self.overlayPx.size.width <= 0 || self.overlayPx.size.height <= 0) return;
  if (self.directScanout) {
    [CATransaction begin];
    [CATransaction setDisableActions:YES];
    self.layer.frame = self.view.bounds;
    [CATransaction commit];
    return;
  }
  if (!o.overlaySublayer || !o.overlaySublayer.superlayer) return;
  [self layoutOverlay];
}
- (BOOL)isDirectScanoutCandidate {
  if (!(self.fullscreen || self.nativeFullscreen) || self.transitioning || self.nativeFullscreenTransition)
    return NO;
  WsdWindow *o = self.overlay;
  if (!o || !self.view || self.overlayPx.size.width <= 0 || self.overlayPx.size.height <= 0)
    return NO;
  WsdScale s = backing_scale_xy(self.window);
  NSSize vs = self.view.bounds.size;
  if (vs.width <= 0.0 || vs.height <= 0.0 || s.x <= 0.0 || s.y <= 0.0)
    return NO;
  double ox = self.overlayPx.origin.x / s.x;
  double oy = self.overlayPx.origin.y / s.y;
  double ow = self.overlayPx.size.width / s.x;
  double oh = self.overlayPx.size.height / s.y;
  return ox <= 4.0 && oy <= 4.0 && fabs(ow - vs.width) <= 6.0 && fabs(oh - vs.height) <= 6.0;
}
- (void)syncDirectScanout {
  BOOL want = [self isDirectScanoutCandidate];
  WsdWindow *o = self.overlay;
  if (want && o) {
    if (!self.directScanout || o.layer != self.layer || o.overlaySublayer.superlayer != nil) {
      [CATransaction begin];
      [CATransaction setDisableActions:YES];
      if (o.overlaySublayer.superlayer) [o.overlaySublayer removeFromSuperlayer];
      o.layer = self.layer;
      self.layer.frame = self.view.bounds;
      self.layer.framebufferOnly = YES;
      self.layer.maximumDrawableCount = g_overlay_max_drawables;
      self.layer.displaySyncEnabled = !should_disable_display_sync();
      double backing = self.window.backingScaleFactor > 0.0 ? self.window.backingScaleFactor : 1.0;
      self.layer.contentsScale = backing;
      [CATransaction commit];
      BOOL changed = !self.directScanout;
      self.directScanout = YES;
      if (changed) {
        NSSize backingPx = [self.view convertSizeToBacking:self.view.bounds.size];
        LOG("window %u: direct-to-display ON (root CAMetalLayer %.0fx%.0f pt, %.0fx%.0f px, level=%ld)",
            self.windowId, self.view.bounds.size.width, self.view.bounds.size.height,
            backingPx.width, backingPx.height, (long)self.window.level);
      }
    }
  } else {
    BOOL changed = self.directScanout;
    self.directScanout = NO;
    if (o && o.overlaySublayer) {
      if (o.layer != o.overlaySublayer || !o.overlaySublayer.superlayer) {
        [CATransaction begin];
        [CATransaction setDisableActions:YES];
        o.layer = o.overlaySublayer;
        o.overlaySublayer.framebufferOnly = !g_spatial_upscale;
        if (!o.overlaySublayer.superlayer) [self.view.layer addSublayer:o.overlaySublayer];
        [CATransaction commit];
        [self refreshOverlayFrame];
      } else {
        o.overlaySublayer.framebufferOnly = !g_spatial_upscale;
      }
    }
    if (changed) {
      self.layer.maximumDrawableCount = 3;
      self.layer.displaySyncEnabled = !should_disable_display_sync();
      self.redisplay = YES;
      LOG("window %u: direct-to-display OFF (overlay sublayer)", self.windowId);
    }
  }
}
- (void)windowDidResize:(NSNotification *)n {
  if (self.transitioning) return; /* one RESIZE per fullscreen transition */
  [self syncDirectScanout];
  [self refreshOverlayFrame];
  [self sendResize];
  [self sendFrame];
}
- (void)windowWillEnterFullScreen:(NSNotification *)n {
  self.transitioning = YES;
  self.nativeFullscreenTransition = YES;
  if (!self.hasSavedStyle) self.savedStyle = self.window.styleMask & ~NSWindowStyleMaskFullScreen;
  [self syncDirectScanout];
  LOG("window %u: entering macOS native fullscreen", self.windowId);
}
- (void)windowDidFailToEnterFullScreen:(NSWindow *)window {
  self.nativeFullscreenTransition = NO;
  self.transitioning = NO;
  [self syncDirectScanout];
  LOG("window %u: failed to enter macOS native fullscreen", self.windowId);
}
- (void)windowDidEnterFullScreen:(NSNotification *)n {
  self.nativeFullscreen = YES;
  self.nativeFullscreenTransition = NO;
  self.transitioning = NO;
  self.window.hasShadow = NO;
  [self syncDirectScanout];
  [self refreshOverlayFrame];
  [self logState:"native-fullscreen-on"];
  [self sendResize];
  [self sendFrame];
}
- (void)windowWillExitFullScreen:(NSNotification *)n {
  self.transitioning = YES;
  self.nativeFullscreenTransition = YES;
  [self syncDirectScanout];
  LOG("window %u: exiting macOS native fullscreen", self.windowId);
}
- (void)windowDidFailToExitFullScreen:(NSWindow *)window {
  self.nativeFullscreenTransition = NO;
  self.transitioning = NO;
  [self syncDirectScanout];
  LOG("window %u: failed to exit macOS native fullscreen", self.windowId);
}
- (void)windowDidExitFullScreen:(NSNotification *)n {
  self.nativeFullscreen = NO;
  self.nativeFullscreenTransition = NO;
  self.clientFullscreen = NO;
  self.transitioning = NO;
  self.window.hasShadow = YES;
  if (self.hasSavedStyle) {
    self.hasSavedStyle = NO;
    NSWindow *w = self.window;
    if (w.styleMask != self.savedStyle) {
      NSRect content = [w contentRectForFrameRect:w.frame];
      self.transitioning = YES;
      w.styleMask = self.savedStyle;
      [w setFrame:[w frameRectForContentRect:content] display:YES];
      BOOL canNativeFS = (self.savedStyle & NSWindowStyleMaskTitled) && (self.savedStyle & NSWindowStyleMaskResizable);
      w.collectionBehavior = canNativeFS ? NSWindowCollectionBehaviorFullScreenPrimary
                                         : NSWindowCollectionBehaviorFullScreenNone;
      [w makeFirstResponder:self.view];
      self.transitioning = NO;
    }
  }
  adjust_levels(NSApp.active);
  [self syncDirectScanout];
  [self refreshOverlayFrame];
  [self logState:"native-fullscreen-off"];
  [self sendResize];
  [self sendFrame];
}
- (void)windowDidChangeBackingProperties:(NSNotification *)n {
  NSNumber *old = n.userInfo[NSBackingPropertyOldScaleFactorKey];
  if (!self.view || (old && old.doubleValue == self.window.backingScaleFactor)) return;
  [self windowDidResize:n];
}
/* The user (or AppKit, e.g. moving it off a removed screen) moved or resized the window: the client follows. */
- (void)sendFrame {
  if (g_headless) {
    NSSize sz = self.view.bounds.size;
    struct wsd_window_frame f = {self.windowId, WSD_FRAME_MOVE | WSD_FRAME_SIZE, 0, 0,
                                 (uint32_t)lround(sz.width), (uint32_t)lround(sz.height)};
    [self sendEvent:WSD_EV_FRAME payload:&f len:sizeof(f) extra:nil];
    return;
  }
  if (self.transitioning || self.fullscreen || self.window.miniaturized) return;
  NSWindow *w = self.window;
  WsdScale s = backing_scale_xy(w);
  NSRect content = [w contentRectForFrameRect:w.frame];
  double top = NSMaxY(primary_screen_metrics().frame);
  struct wsd_window_frame f = {self.windowId, WSD_FRAME_MOVE | WSD_FRAME_SIZE, (int32_t)lround(content.origin.x * s.x),
                               (int32_t)lround((top - NSMaxY(content)) * s.y), (uint32_t)lround(content.size.width * s.x),
                               (uint32_t)lround(content.size.height * s.y)};
  [self sendEvent:WSD_EV_FRAME payload:&f len:sizeof(f) extra:nil];
}
- (void)windowDidMove:(NSNotification *)n {
  [self sendFrame];
}
- (void)windowDidChangeOcclusionState:(NSNotification *)n {
  BOOL shown = (self.window.occlusionState & NSWindowOcclusionStateVisible) != 0;
  LOG("window %u %s", self.windowId, shown ? "shown by macOS" : "not shown by macOS: its frames wait");
  if (shown) {
    if (self.overlay) [self.overlay resetFrameGenHistoryForResume];
    [self tick:nil];
  }
}
/* Also sent after WINDOW_MINIMIZE (the animation ends later): the client ignores a state it already has. */
- (void)windowDidMiniaturize:(NSNotification *)n {
  struct wsd_window_flag f = {self.windowId, 1};
  [self sendEvent:WSD_EV_MINIMIZE payload:&f len:sizeof(f) extra:nil];
}
- (void)windowDidDeminiaturize:(NSNotification *)n {
  [self orderInFront:YES];
  struct wsd_window_flag f = {self.windowId, 0};
  [self sendEvent:WSD_EV_MINIMIZE payload:&f len:sizeof(f) extra:nil];
}
/* Shows the window in front of wsd's others: at the level of the front one first, which a window of its own level
 * would stay under (a fullscreen window above the menu bar), then at the level adjust_levels gives it. Without
 * activate, the key window stays where it is (Win32 SWP_NOACTIVATE, WS_EX_NOACTIVATE). */
- (void)orderInFront:(BOOL)activate {
  if (g_headless) return;
  if (!self.nativeFullscreen && !self.nativeFullscreenTransition) {
    NSWindow *front = [NSApp windowWithWindowNumber:[NSWindow windowNumbersWithOptions:0].firstObject.integerValue];
    if (front && front != self.window && front.level > self.window.level) self.window.level = front.level;
  }
  if (activate) [self.window makeKeyAndOrderFront:nil];
  [self.window orderFrontRegardless]; /* cooperative activation may leave the app inactive */
  adjust_levels(NSApp.active);
}
/* The client maximizes and restores the window itself (Win32 SC_MAXIMIZE) and then sets its frame. */
- (BOOL)windowShouldZoom:(NSWindow *)window toFrame:(NSRect)frame {
  struct wsd_window w = {self.windowId};
  [self sendEvent:WSD_EV_ZOOM payload:&w len:sizeof(w) extra:nil];
  return NO;
}
- (void)setStyle:(uint32_t)style {
  if (g_headless) return;
  NSWindowStyleMask mask = style_mask(style);
  NSWindow *w = self.window;
  ((WsdNSWindow *)w).noActivate = (style & WSD_STYLE_NOACTIVATE) != 0;
  if (self.topmost != !!(style & WSD_STYLE_TOPMOST)) {
    self.topmost = !self.topmost;
    adjust_levels(NSApp.active);
  }
  if (self.fullscreen || self.nativeFullscreen || self.nativeFullscreenTransition) {
    self.savedStyle = mask;
    self.hasSavedStyle = YES;
    return; /* applied when fullscreen ends */
  }
  if (w.styleMask == mask) return;
  NSRect content = [w contentRectForFrameRect:w.frame];
  self.transitioning = YES;
  w.styleMask = mask;
  BOOL canNativeFS = (mask & NSWindowStyleMaskTitled) && (mask & NSWindowStyleMaskResizable);
  w.collectionBehavior = canNativeFS ? NSWindowCollectionBehaviorFullScreenPrimary
                                     : NSWindowCollectionBehaviorFullScreenNone;
  [w setFrame:[w frameRectForContentRect:content] display:YES];
  [w makeFirstResponder:self.view];
  self.transitioning = NO;
  LOG("window %u style 0x%x", self.windowId, style);
}
/* A hide a show follows within HIDE_DELAY_NS does not reach macOS. A game that changes its window's style hides
 * it, restyles it and shows it again without activation (Unreal Engine 2's SetRes, within a few milliseconds):
 * ordered out at once, the key window took the app's focus with it, macOS made another app active, and the client
 * heard APP_DEACTIVATED in the middle of its start. Killing Floor then left fullscreen while starting and died
 * reopening its window (DirectInput "Couldn't set cooperative level", 2026-11-05). */
#define HIDE_DELAY_NS (100 * NSEC_PER_MSEC)
- (void)hideSoon {
  uint64_t gen = ++g_hide_gen;
  self.pendingHide = gen;
  __weak WsdWindow *ww = self;
  dispatch_after(dispatch_time(DISPATCH_TIME_NOW, HIDE_DELAY_NS), dispatch_get_main_queue(), ^{
    WsdWindow *w = ww;
    if (w.pendingHide == gen) [w hideNow];
  });
}
- (void)hideNow {
  self.pendingHide = 0;
  [self.window orderOut:nil];
  adjust_levels(NSApp.active);
}
/* A window whose hide waits is still on screen, but already hidden for a focus request and for bringing a window
 * back (unminimize_if_none_visible). */
- (BOOL)shown {
  return self.window.visible && !self.pendingHide;
}
- (void)minimize:(BOOL)on {
  if (g_headless) return;
  NSWindow *w = self.window;
  if (on && self.pendingHide) [self hideNow]; /* hidden, then minimized: in that order, as without the delay */
  if (on && !w.miniaturized && !self.minimizedOut) {
    if (w.styleMask & NSWindowStyleMaskMiniaturizable) [w miniaturize:nil];
    else {
      self.minimizedOut = YES;
      [w orderOut:nil];
      adjust_levels(NSApp.active);
    }
  } else if (!on && w.miniaturized) {
    [w deminiaturize:nil];
  } else if (!on && self.minimizedOut) {
    self.minimizedOut = NO;
    [self orderInFront:NO]; /* the client activates it if it should */
  }
}
- (void)logState:(const char *)when {
  NSWindow *w = self.window;
  NSRect f = w.frame;
  LOG("window %u [%s]: visible=%d occlusion_visible=%d on_active_space=%d key=%d app_active=%d screen='%s' "
      "frame=(%.0f,%.0f %.0fx%.0f) level=%ld presented=%u presented_zero=%u overlay_presented=%u overlay_zero=%u",
      self.windowId, when, w.visible, (w.occlusionState & NSWindowOcclusionStateVisible) != 0, w.onActiveSpace,
      w.keyWindow, NSApp.active, w.screen.localizedName.UTF8String ?: "(none)", f.origin.x, f.origin.y,
      f.size.width, f.size.height, (long)w.level, self.nPresented, self.nZero, self.overlay.nPresented, self.overlay.nZero);
}

- (void)releaseBuffer:(WsdBuffer *)b serial:(uint64_t)serial shown:(BOOL)shown {
  struct wsd_ev_release r = {b.bufferId, shown, serial};
  [self.client send:WSD_EV_RELEASE payload:&r len:sizeof(r) extra:nil];
}

/* Display-link tick: encode the latest pending frame, if any. */
- (void)tick:(CADisplayLink *)link {
  if (self.directScanout) {
    /* Root CAMetalLayer is owned directly by the fullscreen D3D overlay for Direct-to-Display.
     * Release any incoming GDI base frame without drawing so GDI clients never stall. */
    if (self.pendingBuffer) {
      WsdBuffer *b = self.pendingBuffer;
      uint64_t serial = self.pendingSerial;
      uint64_t now = now_ns();
      struct wsd_ev_presented ev = {self.windowId, b.bufferId, serial, self.pendingClientNs,
                                    self.pendingReceivedNs, now, now, self.replaced, 0};
      self.pendingBuffer = nil;
      self.lastBuffer = b;
      self.replaced = 0;
      [self sendEvent:WSD_EV_PRESENTED payload:&ev len:sizeof(ev) extra:nil];
      [self releaseBuffer:b serial:serial shown:YES];
    }
  } else {
    [self tickPlane];
  }
  if (self.overlay) [self.overlay tickPlane];
}

- (CGSize)cappedSpatialSizeForSourceWidth:(NSUInteger)bufWidth height:(NSUInteger)bufHeight
                                layerWidth:(NSUInteger)layerWidth layerHeight:(NSUInteger)layerHeight {
  NSUInteger width = layerWidth, height = layerHeight;
  if (g_metalfx_output_scale > 0.0) {
    NSUInteger capW = (NSUInteger)(llround((double)bufWidth * g_metalfx_output_scale * 0.5) * 2LL);
    NSUInteger capH = (NSUInteger)(llround((double)bufHeight * g_metalfx_output_scale * 0.5) * 2LL);
    if (capW < width) width = capW;
    if (capH < height) height = capH;
    if (width > 1) width &= ~(NSUInteger)1u;
    if (height > 1) height &= ~(NSUInteger)1u;
  }
  if (width < bufWidth || height < bufHeight ||
      (width == bufWidth && height == bufHeight) ||
      width > 8192 || height > 8192)
    return CGSizeMake(bufWidth, bufHeight);
  return CGSizeMake(width, height);
}

- (CGSize)presentationSizeForWidth:(NSUInteger)bufWidth height:(NSUInteger)bufHeight {
  if (self.isOverlay && self.base.directScanout && self.base.view) {
    /* Direct-to-Display requires exact native backing pixels matching the fullscreen view. */
    NSSize backingPx = [self.base.view convertSizeToBacking:self.base.view.bounds.size];
    NSUInteger width = (NSUInteger)llround(backingPx.width);
    NSUInteger height = (NSUInteger)llround(backingPx.height);
    if (width > 0 && height > 0 && width <= 8192 && height <= 8192)
      return CGSizeMake(width, height);
  }
  if (!g_spatial_upscale || !self.isOverlay)
    return CGSizeMake(bufWidth, bufHeight);
  double backing = self.window.backingScaleFactor;
  if (backing <= 0.0) backing = 1.0;
  NSUInteger width = 0, height = 0;
  CGSize bounds = self.layer.bounds.size;
  if (bounds.width > 0.0 && bounds.height > 0.0) {
    width = (NSUInteger)lround(bounds.width * backing);
    height = (NSUInteger)lround(bounds.height * backing);
  } else {
    WsdScale guestScale = backing_scale_xy(self.window);
    width = (NSUInteger)lround(bufWidth * backing / guestScale.x);
    height = (NSUInteger)lround(bufHeight * backing / guestScale.y);
  }
  return [self cappedSpatialSizeForSourceWidth:bufWidth height:bufHeight layerWidth:width layerHeight:height];
}

- (void)resetFrameGen {
  self.fgInterpolator = nil;
  self.fgHistory0 = nil;
  self.fgHistory1 = nil;
  self.fgOutput = nil;
  self.fgWidth = 0;
  self.fgHeight = 0;
  self.fgFormat = MTLPixelFormatInvalid;
  self.fgCurSlot = 0;
  self.fgHasHistory = NO;
  self.fgResetHistory = YES;
  self.fgRealPending = NO;
  self.fgActive = NO;
  self.fgSlowStreak = 0;
  self.fgDisengageStreak = 0;
  self.fgLastFrameNs = 0;
  self.fgLastClientNs = 0;
  self.fgSmoothIntervalNs = 0;
  self.fgInterpTickNs = 0;
  self.fgCooldownUntilNs = 0;
  self.fgGpuSumNs = 0;
  self.fgGpuEmaNs = 0.0;
  self.fgGpuCount = 0;
}

- (void)prepareFrameGenFor:(WsdBuffer *)buffer {
  MTLPixelFormat format = buffer.texture.pixelFormat;
  if (self.fgWidth == buffer.width && self.fgHeight == buffer.height && self.fgFormat == format)
    return;

  BOOL wasActive = self.fgActive;
  [self resetFrameGen];
  self.fgActive = wasActive;
  self.fgWidth = buffer.width;
  self.fgHeight = buffer.height;
  self.fgFormat = format;
  if (!buffer.width || !buffer.height || buffer.width > 4096 || buffer.height > 4096 ||
      (format != MTLPixelFormatRGBA8Unorm && format != MTLPixelFormatBGRA8Unorm &&
       format != MTLPixelFormatRGB10A2Unorm))
    return;

  if (@available(macOS 26.0, *)) {
    MTLFXFrameInterpolatorDescriptor *desc = [MTLFXFrameInterpolatorDescriptor new];
    desc.colorTextureFormat = format;
    desc.outputTextureFormat = format;
    desc.depthTextureFormat = MTLPixelFormatInvalid;
    desc.motionTextureFormat = MTLPixelFormatInvalid;
    desc.inputWidth = buffer.width;
    desc.inputHeight = buffer.height;
    desc.outputWidth = buffer.width;
    desc.outputHeight = buffer.height;
    if (@available(macOS 27.0, *)) {
      desc.requiresPrevColorTexture = YES;
    }
    id<MTLFXFrameInterpolator> fi = [desc newFrameInterpolatorWithDevice:g_dev];
    if (!fi) {
      LOG("window %u: MetalFX FrameGen unavailable for %ux%u (fmt %lu)",
          self.windowId, buffer.width, buffer.height, (unsigned long)format);
      return;
    }
    MTLTextureDescriptor *hd = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                width:buffer.width height:buffer.height mipmapped:NO];
    hd.storageMode = MTLStorageModePrivate;
    hd.usage = fi.colorTextureUsage | MTLTextureUsageShaderRead;
    MTLTextureDescriptor *od = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                width:buffer.width height:buffer.height mipmapped:NO];
    od.storageMode = MTLStorageModePrivate;
    od.usage = fi.outputTextureUsage | MTLTextureUsageShaderRead;
    self.fgHistory0 = [g_dev newTextureWithDescriptor:hd];
    self.fgHistory1 = [g_dev newTextureWithDescriptor:hd];
    self.fgOutput = [g_dev newTextureWithDescriptor:od];
    if (!self.fgHistory0 || !self.fgHistory1 || !self.fgOutput) {
      [self resetFrameGen];
      self.fgWidth = buffer.width;
      self.fgHeight = buffer.height;
      self.fgFormat = format;
      LOG("window %u: MetalFX FrameGen texture allocation failed", self.windowId);
      return;
    }
    self.fgInterpolator = fi;
    self.fgResetHistory = YES;
    LOG("window %u: MetalFX FrameGen configured %ux%u (fmt %lu, color-only)",
        self.windowId, buffer.width, buffer.height, (unsigned long)format);
  }
}

- (void)prepareSpatialScalerForTexture:(id<MTLTexture>)texture width:(NSUInteger)bufWidth height:(NSUInteger)bufHeight
                                output:(CGSize)size {
  MTLPixelFormat format = texture.pixelFormat;
  if (self.spatialWidth == bufWidth && self.spatialHeight == bufHeight &&
      self.spatialOutputWidth == (NSUInteger)size.width && self.spatialOutputHeight == (NSUInteger)size.height &&
      self.spatialFormat == format)
    return;

  self.spatialWidth = bufWidth;
  self.spatialHeight = bufHeight;
  self.spatialOutputWidth = (NSUInteger)size.width;
  self.spatialOutputHeight = (NSUInteger)size.height;
  self.spatialFormat = format;
  self.spatialScaler = nil;
  self.spatialInput = nil;
  self.spatialOutput = nil;
  self.spatialDirectInput = NO;
  self.spatialGpuSumNs = 0;
  self.spatialGpuCount = 0;
  if ((NSUInteger)size.width < bufWidth || (NSUInteger)size.height < bufHeight ||
      ((NSUInteger)size.width == bufWidth && (NSUInteger)size.height == bufHeight) ||
      (format != MTLPixelFormatRGBA8Unorm && format != MTLPixelFormatBGRA8Unorm &&
       format != MTLPixelFormatRGB10A2Unorm))
    return;

  MTLFXSpatialScalerDescriptor *descriptor = [MTLFXSpatialScalerDescriptor new];
  descriptor.inputWidth = bufWidth;
  descriptor.inputHeight = bufHeight;
  descriptor.outputWidth = (NSUInteger)size.width;
  descriptor.outputHeight = (NSUInteger)size.height;
  descriptor.colorTextureFormat = format;
  descriptor.outputTextureFormat = MTLPixelFormatBGRA8Unorm;
  descriptor.colorProcessingMode = MTLFXSpatialScalerColorProcessingModePerceptual;
  id<MTLFXSpatialScaler> scaler = [descriptor newSpatialScalerWithDevice:g_dev];
  if (!scaler) {
    LOG("window %u: MetalFX Spatial unavailable for %lux%lu -> %lux%lu (fmt %lu); using linear presentation",
        self.windowId, (unsigned long)bufWidth, (unsigned long)bufHeight, (unsigned long)descriptor.outputWidth,
        (unsigned long)descriptor.outputHeight, (unsigned long)format);
    return;
  }

  /* Use the input texture directly when its usage flags already satisfy
   * the scaler; otherwise blit it into a private texture before scaling. */
  BOOL directInput = (texture.usage & scaler.colorTextureUsage) == scaler.colorTextureUsage;
  if (!directInput) {
    MTLTextureDescriptor *input = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                               width:bufWidth height:bufHeight mipmapped:NO];
    input.storageMode = MTLStorageModePrivate;
    input.usage = scaler.colorTextureUsage;
    self.spatialInput = [g_dev newTextureWithDescriptor:input];
    if (!self.spatialInput) {
      LOG("window %u: MetalFX Spatial input allocation failed; using linear presentation", self.windowId);
      return;
    }
  }
  self.spatialDirectInput = directInput;
  if (!directInput) scaler.colorTexture = self.spatialInput;
  scaler.inputContentWidth = bufWidth;
  scaler.inputContentHeight = bufHeight;
  self.spatialScaler = scaler;
  LOG("window %u: MetalFX Spatial configured %lux%lu -> %lux%lu (fmt %lu, %s input)",
      self.windowId, (unsigned long)bufWidth, (unsigned long)bufHeight, (unsigned long)descriptor.outputWidth,
      (unsigned long)descriptor.outputHeight, (unsigned long)format,
      directInput ? "direct" : "private-copy");
}

- (int)maxInFlightDrawables {
  int maxD = (int)self.layer.maximumDrawableCount;
  BOOL direct = self.isOverlay && self.base.directScanout;
  /* Windowed composited sublayers sit behind WindowServer (+1 frame latency before presentedHandler
   * fires), and active 2x FrameGen submits two drawables per real frame (interpolated + held real).
   * Holding back a drawable (maxD - 1 == 2) starves 120 Hz compositing or direct-scanout FrameGen
   * into an 8.33/16.67 ms (80 FPS) cadence, so allow all 3 drawables in flight when composited or
   * when FrameGen is active, and keep maxD - 1 in direct-to-display fullscreen without FrameGen. */
  if ((!direct || self.fgActive) && self.isOverlay && maxD >= 3) return maxD;
  return (self.nPresented > 0 && maxD >= 2) ? (maxD - 1) : maxD;
}

- (double)windowMaxHz {
  NSScreen *winScreen = self.window.screen;
  return MAX((double)(winScreen ? winScreen.maximumFramesPerSecond : primary_screen_metrics().maximumFramesPerSecond), 60.0);
}

- (BOOL)immediatePresentEnabled {
  if (g_immediate_present_env_off) return NO;
  if (g_frame_rate_cap > 0) return g_frame_rate_cap >= (int)lround([self windowMaxHz]);
  return g_immediate_present;
}

- (BOOL)canPresentImmediately {
  return [self immediatePresentEnabled] && self.inFlightGpuBuffers == 0 &&
         self.unpresentedDrawables < [self maxInFlightDrawables] && !self.fgRealPending &&
         self.window.visible && (self.window.occlusionState & NSWindowOcclusionStateVisible);
}

- (void)scheduleOccludedDrain {
  if (self.occludedTimerPending) return;
  self.occludedTimerPending = YES;
  __weak WsdWindow *ww = self;
  dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 33 * NSEC_PER_MSEC), dispatch_get_main_queue(), ^{
    WsdWindow *sw = ww;
    if (!sw) return;
    sw.occludedTimerPending = NO;
    if (sw.pendingBuffer) [sw tickPlane];
  });
}

- (void)resetFrameGenHistoryForResume {
  self.fgHasHistory = NO;
  self.fgResetHistory = YES;
  self.fgRealPending = NO;
  self.fgLastFrameNs = 0;
  self.fgLastClientNs = 0;
  self.fgDisengageStreak = 0;
  self.fgGpuEmaNs = 0.0;
}

- (void)disengageFrameGen {
  self.fgActive = NO;
  self.fgSlowStreak = 0;
  self.fgDisengageStreak = 0;
  self.fgHasHistory = NO;
  self.fgResetHistory = YES;
  self.fgRealPending = NO;
  self.fgGpuEmaNs = 0.0;
  g_gpuSchedWaitEmaNs = 0.0;
  g_gpuSchedWaitInit = NO;
  if (g_frame_rate_cap == 0 && self.layer && self.layer.displaySyncEnabled) {
    self.layer.displaySyncEnabled = NO;
  }
}

- (void)tickPlane {
  WsdBuffer *b = self.pendingBuffer;
  BOOL redisplay = NO;
  BOOL presentHeldReal = NO;
  BOOL skipHeldFrameGen = NO;
  uint64_t tick_ns = now_ns();
  double maxHz = [self windowMaxHz];
  double refreshNs = 1e9 / maxHz;

  if (!b && g_frame_gen && self.isOverlay && self.fgRealPending && self.fgHasHistory) {
    uint64_t halfGap = (uint64_t)(self.fgSmoothIntervalNs * 0.5);
    uint64_t margin = (uint64_t)(refreshNs * 0.5);
    uint64_t waitNs = halfGap > margin ? halfGap - margin : 0;
    if (tick_ns >= self.fgInterpTickNs + waitNs) {
      presentHeldReal = YES;
    } else {
      return; /* pace held real frame to midpoint between real frames */
    }
  }

  if (!b && !presentHeldReal && self.redisplay && self.lastBuffer && !self.lastBuffer.detached) {
    b = self.lastBuffer;
    redisplay = YES;
  }
  if ((!b && !presentHeldReal) || !self.window.visible) return;
  /* A window macOS does not show (covered, on another Space, the screen locked) has its drawables no longer taken:
   * drain pendingBuffer at ~30 Hz with presented_ns=0 so latch-paced clients never deadlock while occluded. */
  if (!(self.window.occlusionState & NSWindowOcclusionStateVisible)) {
    if (self.isOverlay && (self.fgHasHistory || self.fgRealPending || self.fgLastFrameNs || self.fgLastClientNs)) {
      [self resetFrameGenHistoryForResume];
    }
    if (b && !redisplay) {
      if (tick_ns - self.occludedDrainNs >= 33 * NSEC_PER_MSEC) {
        self.occludedDrainNs = tick_ns;
        uint64_t serial = self.pendingSerial;
        struct wsd_ev_presented ev = {self.windowId, b.bufferId, serial, self.pendingClientNs,
                                      self.pendingReceivedNs, tick_ns, 0, self.replaced, 0};
        self.pendingBuffer = nil;
        self.replaced = 0;
        [self signalPendingEventIfAny];
        [self sendEvent:WSD_EV_PRESENTED payload:&ev len:sizeof(ev) extra:nil];
        [self releaseBuffer:b serial:serial shown:NO];
      } else {
        [self scheduleOccludedDrain];
      }
    }
    return;
  }

  NSUInteger srcWidth = presentHeldReal ? self.fgWidth : b.width;
  NSUInteger srcHeight = presentHeldReal ? self.fgHeight : b.height;
  CGSize want = [self presentationSizeForWidth:srcWidth height:srcHeight];
  BOOL direct = self.isOverlay && self.base.directScanout;
  BOOL upscaling = want.width > srcWidth || want.height > srcHeight;
  double wantScale = (direct || upscaling) ? self.window.backingScaleFactor : backing_scale(self.window);
  if (wantScale > 0.0 && fabs(self.layer.contentsScale - wantScale) > 1e-6) self.layer.contentsScale = wantScale;
  if (!CGSizeEqualToSize(self.layer.drawableSize, want)) self.layer.drawableSize = want;
  BOOL wantFBOnly = !(g_spatial_upscale && self.isOverlay && !direct);
  if (self.layer.framebufferOnly != wantFBOnly) self.layer.framebufferOnly = wantFBOnly;
  BOOL wantDisplaySync = !should_disable_display_sync();
  if (!self.fgActive && g_frame_rate_cap == 0) wantDisplaySync = NO;
  if (self.layer.displaySyncEnabled != wantDisplaySync) self.layer.displaySyncEnabled = wantDisplaySync;
  if (self.unpresentedDrawables >= [self maxInFlightDrawables]) return;
  id<CAMetalDrawable> d = [self.layer nextDrawable];
  if (!d) return; /* keep it pending */

  id<MTLSharedEvent> waitEv = nil, sigEv = nil;
  uint64_t waitVal = 0, sigVal = 0;
  if (presentHeldReal) {
    self.fgRealPending = NO;
  } else if (redisplay) {
    self.redisplay = NO;
  } else {
    if (g_frame_gen && self.isOverlay && self.fgRealPending) {
      self.fgRealPending = NO;
      skipHeldFrameGen = YES;
    }
    self.pendingBuffer = nil;
    waitEv = self.pendingWaitEvent; waitVal = self.pendingWaitValue;
    sigEv = self.pendingSignalEvent; sigVal = self.pendingSignalValue;
    self.pendingWaitEvent = nil; self.pendingSignalEvent = nil;
    self.pendingWaitValue = 0; self.pendingSignalValue = 0;
    self.lastBuffer = b;
    self.redisplayTries = 0;
    self.overlayGone = NO;
  }

  id<MTLCommandBuffer> cb = [g_queue commandBuffer];
  if (waitEv) [cb encodeWaitForEvent:waitEv value:waitVal];
  id<MTLTexture> source = presentHeldReal ? (self.fgCurSlot == 0 ? self.fgHistory0 : self.fgHistory1) : b.texture;
  BOOL ranFrameGen = NO;

  if (!presentHeldReal && !redisplay && g_frame_gen && self.isOverlay) {
    uint64_t clientNs = self.pendingClientNs;
    uint64_t dtNs = 0;
    if (clientNs && self.fgLastClientNs && clientNs > self.fgLastClientNs) {
      dtNs = clientNs - self.fgLastClientNs;
    } else if (self.fgLastFrameNs && tick_ns > self.fgLastFrameNs) {
      dtNs = tick_ns - self.fgLastFrameNs;
    }
    uint64_t smoothNs = self.fgSmoothIntervalNs;
    if (dtNs > 0 && dtNs < 250000000ULL) {
      smoothNs = smoothNs ? (uint64_t)(smoothNs * 0.8 + dtNs * 0.2) : dtNs;
    }
    BOOL firstFrame = (dtNs == 0);
    BOOL stallGap = (dtNs >= 250000000ULL);
    BOOL longGap = firstFrame || stallGap;
    double realDtEmaNs = (double)smoothNs;
    if (g_frame_gen_mode == WsdFrameGenModeOff) {
      if (self.fgActive) [self disengageFrameGen];
    } else if (g_frame_gen_mode == WsdFrameGenModeForce) {
      if (longGap) {
        self.fgHasHistory = NO;
        self.fgResetHistory = YES;
        self.fgRealPending = NO;
      }
      self.fgActive = YES;
    } else {
      if (!self.fgActive) {
        if (!longGap && realDtEmaNs > 0.0 && tick_ns >= self.fgCooldownUntilNs &&
            realDtEmaNs >= 1.25 * refreshNs && realDtEmaNs <= 50000000.0 &&
            g_gpuSchedWaitEmaNs < 0.30 * refreshNs &&
            g_gpuFenceWaitEmaNs < 0.65 * realDtEmaNs) {
          if (++self.fgSlowStreak >= 15) {
            self.fgActive = YES;
            self.fgSlowStreak = 0;
            self.fgDisengageStreak = 0;
            LOG("window %u: MetalFX FrameGen adaptive engaged (dt=%.2f ms, swait=%.2f ms, fwait=%.2f ms, fgexec=%.2f ms)",
                self.windowId, realDtEmaNs / 1e6, g_gpuSchedWaitEmaNs / 1e6, g_gpuFenceWaitEmaNs / 1e6,
                self.fgGpuEmaNs / 1e6);
          }
        } else {
          self.fgSlowStreak = 0;
        }
      } else if (stallGap) {
        self.fgCooldownUntilNs = tick_ns + 2 * NSEC_PER_SEC;
        [self disengageFrameGen];
      } else if (firstFrame) {
        self.fgHasHistory = NO;
        self.fgResetHistory = YES;
        self.fgRealPending = NO;
      } else {
        BOOL nearRefresh = realDtEmaNs > 0.0 && realDtEmaNs < 1.12 * refreshNs;
        BOOL queueSaturated = g_gpuSchedWaitEmaNs > 0.45 * refreshNs ||
                              (realDtEmaNs > 0.0 && g_gpuFenceWaitEmaNs > 0.80 * realDtEmaNs);
        BOOL execOverBudget = self.fgActive && realDtEmaNs > 0.0 &&
                              self.fgGpuEmaNs > 0.90 * realDtEmaNs && self.fgGpuEmaNs > 12000000.0;
        BOOL tooSlow = realDtEmaNs > 60000000.0;
        if (nearRefresh || queueSaturated || execOverBudget || tooSlow) {
          if (++self.fgDisengageStreak >= 12) {
            const char *reason = tooSlow ? "tooSlow"
                               : queueSaturated ? "queueSaturated"
                               : execOverBudget ? "execOverBudget"
                               : "nearRefresh";
            LOG("window %u: MetalFX FrameGen adaptive disengaged [%s] (dt=%.2f ms, swait=%.2f ms, fwait=%.2f ms, fgexec=%.2f ms)",
                self.windowId, reason, realDtEmaNs / 1e6, g_gpuSchedWaitEmaNs / 1e6, g_gpuFenceWaitEmaNs / 1e6,
                self.fgGpuEmaNs / 1e6);
            self.fgCooldownUntilNs = tick_ns + (execOverBudget ? 5 : 2) * NSEC_PER_SEC;
            [self disengageFrameGen];
          }
        } else {
          self.fgDisengageStreak = 0;
        }
      }
    }

    if (!self.fgActive) {
      self.fgHasHistory = NO;
      self.fgResetHistory = YES;
      self.fgRealPending = NO;
    } else {
      [self prepareFrameGenFor:b];
      if (@available(macOS 26.0, *)) {
        id<MTLFXFrameInterpolator> fi = self.fgInterpolator;
        if (fi) {
          int nextSlot = self.fgHasHistory ? (1 - self.fgCurSlot) : 0;
          id<MTLTexture> nextTex = nextSlot == 0 ? self.fgHistory0 : self.fgHistory1;
          id<MTLTexture> prevTex = self.fgCurSlot == 0 ? self.fgHistory0 : self.fgHistory1;
          id<MTLBlitCommandEncoder> copy = [cb blitCommandEncoder];
          [copy copyFromTexture:b.texture sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0)
                     sourceSize:MTLSizeMake(b.width, b.height, 1) toTexture:nextTex
               destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
          [copy endEncoding];

          if (!skipHeldFrameGen && self.fgHasHistory && !longGap) {
            fi.prevColorTexture = prevTex;
            fi.colorTexture = nextTex;
            fi.outputTexture = self.fgOutput;
            fi.deltaTime = (float)MIN(MAX(dtNs / 1e9, 1.0 / 240.0), 0.25);
            fi.shouldResetHistory = self.fgResetHistory;
            [fi encodeToCommandBuffer:cb];
            self.fgResetHistory = NO;
            self.fgRealPending = YES;
            self.fgInterpTickNs = tick_ns;
            source = self.fgOutput;
            ranFrameGen = YES;
          } else {
            self.fgResetHistory = !skipHeldFrameGen;
            self.fgRealPending = NO;
            source = nextTex;
          }
          self.fgCurSlot = nextSlot;
          self.fgHasHistory = YES;
        }
      }
    }
    self.fgLastFrameNs = tick_ns;
    if (clientNs) self.fgLastClientNs = clientNs;
    self.fgSmoothIntervalNs = smoothNs;
  }

  id<MTLTexture> presented = source;
  id<MTLFXSpatialScaler> scaler = nil;
  BOOL scaledDirectToDrawable = NO;
  if (g_spatial_upscale && self.isOverlay) {
    CGSize spatialSize = direct
        ? [self cappedSpatialSizeForSourceWidth:srcWidth height:srcHeight
                                     layerWidth:d.texture.width layerHeight:d.texture.height]
        : CGSizeMake(d.texture.width, d.texture.height);
    [self prepareSpatialScalerForTexture:source width:srcWidth height:srcHeight output:spatialSize];
    scaler = self.spatialScaler;
    if (scaler) {
      if (self.spatialDirectInput && (source.usage & scaler.colorTextureUsage) == scaler.colorTextureUsage) {
        scaler.colorTexture = source;
      } else {
        if (!self.spatialInput) {
          MTLTextureDescriptor *inDesc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:source.pixelFormat
                                          width:srcWidth height:srcHeight mipmapped:NO];
          inDesc.storageMode = MTLStorageModePrivate;
          inDesc.usage = scaler.colorTextureUsage;
          self.spatialInput = [g_dev newTextureWithDescriptor:inDesc];
        }
        if (self.spatialInput) {
          id<MTLBlitCommandEncoder> copy = [cb blitCommandEncoder];
          [copy copyFromTexture:source sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0)
                     sourceSize:MTLSizeMake(srcWidth, srcHeight, 1) toTexture:self.spatialInput
               destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
          [copy endEncoding];
          scaler.colorTexture = self.spatialInput;
        } else {
          scaler = nil;
        }
      }
      if (scaler) {
        BOOL canDirectOutput = !d.texture.framebufferOnly &&
                               d.texture.pixelFormat == scaler.outputTextureFormat &&
                               d.texture.width == scaler.outputWidth &&
                               d.texture.height == scaler.outputHeight &&
                               (d.texture.usage & scaler.outputTextureUsage) == scaler.outputTextureUsage;
        if (canDirectOutput) {
          scaler.outputTexture = d.texture;
          [scaler encodeToCommandBuffer:cb];
          scaler.outputTexture = nil;
          if (self.spatialDirectInput) scaler.colorTexture = nil;
          scaledDirectToDrawable = YES;
        } else {
          if (!self.spatialOutput) {
            MTLTextureDescriptor *output = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:scaler.outputTextureFormat
                                       width:scaler.outputWidth height:scaler.outputHeight mipmapped:NO];
            output.storageMode = MTLStorageModePrivate;
            output.usage = scaler.outputTextureUsage | MTLTextureUsageShaderRead;
            self.spatialOutput = [g_dev newTextureWithDescriptor:output];
          }
          if (self.spatialOutput) {
            scaler.outputTexture = self.spatialOutput;
            [scaler encodeToCommandBuffer:cb];
            scaler.outputTexture = nil;
            if (self.spatialDirectInput) scaler.colorTexture = nil;
            presented = self.spatialOutput;
          } else {
            if (self.spatialDirectInput) scaler.colorTexture = nil;
            scaler = nil;
          }
        }
      }
    }
  }
  if (!scaledDirectToDrawable) {
    if (!d.texture.framebufferOnly &&
        presented.width == d.texture.width && presented.height == d.texture.height &&
        presented.pixelFormat == d.texture.pixelFormat) {
      id<MTLBlitCommandEncoder> blit = [cb blitCommandEncoder];
      [blit copyFromTexture:presented sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0, 0, 0)
                 sourceSize:MTLSizeMake(presented.width, presented.height, 1) toTexture:d.texture
           destinationSlice:0 destinationLevel:0 destinationOrigin:MTLOriginMake(0, 0, 0)];
      [blit endEncoding];
    } else {
      MTLRenderPassDescriptor *rp = [MTLRenderPassDescriptor renderPassDescriptor];
      rp.colorAttachments[0].texture = d.texture;
      rp.colorAttachments[0].loadAction = MTLLoadActionDontCare;
      rp.colorAttachments[0].storeAction = MTLStoreActionStore;
      id<MTLRenderCommandEncoder> enc = [cb renderCommandEncoderWithDescriptor:rp];
      [enc setRenderPipelineState:g_pipe];
      [enc setFragmentTexture:presented atIndex:0];
      [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
      [enc endEncoding];
    }
  }

  struct wsd_ev_presented ev = {self.windowId, b ? b.bufferId : 0, b ? self.pendingSerial : 0,
                                b ? self.pendingClientNs : 0, b ? self.pendingReceivedNs : 0,
                                tick_ns, 0, b ? self.replaced : 0, 0};
  if (b) self.replaced = 0;
  uint64_t serial = b ? self.pendingSerial : 0;
  __weak WsdWindow *weakSelf = self;
  WsdOnceFlag *drawFlag = [WsdOnceFlag new];
  self.unpresentedDrawables++;
  NSUInteger drawableWidth = d.texture.width, drawableHeight = d.texture.height;
  NSUInteger spatialOutWidth = scaler ? scaler.outputWidth : drawableWidth;
  NSUInteger spatialOutHeight = scaler ? scaler.outputHeight : drawableHeight;
  BOOL isOverlayFrame = self.isOverlay;
  BOOL usedWaitEv = (waitEv != nil);
  [d addPresentedHandler:^(id<MTLDrawable> dr) {
    struct wsd_ev_presented e2 = ev;
    e2.presented_ns = (uint64_t)(dr.presentedTime * 1e9);
    dispatch_async(dispatch_get_main_queue(), ^{
      WsdWindow *sw = weakSelf;
      if (!drawFlag.fired) {
        drawFlag.fired = YES;
        if (sw && sw.unpresentedDrawables > 0) sw.unpresentedDrawables--;
      }
      if (e2.presented_ns) sw.nPresented++; else sw.nZero++;
      if (e2.presented_ns && !redisplay) {
        if (ranFrameGen && sw && ((++sw.fgPresented % 120) == 1))
          PERF_LOG("window %u: MetalFX FrameGen showed generated frame %lu (%lux%lu -> %lux%lu)", sw.windowId,
                   (unsigned long)sw.fgPresented, (unsigned long)srcWidth, (unsigned long)srcHeight,
                   (unsigned long)drawableWidth, (unsigned long)drawableHeight);
        if (scaler && sw && ((++sw.spatialPresented % 120) == 1))
          PERF_LOG("window %u: MetalFX Spatial showed frame %lu (%lux%lu -> %lux%lu)", sw.windowId,
                   (unsigned long)sw.spatialPresented, (unsigned long)srcWidth, (unsigned long)srcHeight,
                   (unsigned long)spatialOutWidth, (unsigned long)spatialOutHeight);
        [sw.isOverlay ? sw.base : sw frameShownAt:now_ns()];
        if (sw.statLastNs && e2.presented_ns > sw.statLastNs) {
          uint64_t d = e2.presented_ns - sw.statLastNs;
          if (d > 50000000) { /* a hitch: wall-clock time, to match against profiles of the game */
            struct timeval tv;
            gettimeofday(&tv, NULL);
            struct tm lt;
            localtime_r(&tv.tv_sec, &lt);
            PERF_LOG("window %u %s: frame held %.1f ms, shown at %02d:%02d:%02d.%03d", sw.windowId,
                     sw.isOverlay ? "overlay" : "base", d / 1e6, lt.tm_hour, lt.tm_min, lt.tm_sec, (int)(tv.tv_usec / 1000));
          }
          sw.statSumNs += d;
          if (d > sw.statMaxNs) sw.statMaxNs = d;
          if (!sw.statMinNs || d < sw.statMinNs) sw.statMinNs = d;
          if (++sw.statCount == 120) {
            PERF_LOG("window %u %s: 120 frames shown, present interval avg %.3f min %.3f max %.3f ms, latency submit->shown %.3f ms",
                     sw.windowId, sw.isOverlay ? "overlay" : "base", sw.statSumNs / 120 / 1e6, sw.statMinNs / 1e6,
                     sw.statMaxNs / 1e6, (b && e2.presented_ns > e2.client_time_ns ? e2.presented_ns - e2.client_time_ns : 0) / 1e6);
            sw.statCount = 0; sw.statSumNs = sw.statMaxNs = sw.statMinNs = 0;
          }
        }
        sw.statLastNs = e2.presented_ns;
      }
      /* never displayed and nothing newer queued: show the same buffer again on a later tick (bounded) */
      if (b && !e2.presented_ns && !sw.pendingBuffer && sw.lastBuffer == b && sw.redisplayTries < 240) {
        sw.redisplayTries++;
        sw.redisplay = YES;
      }
      if (b && !redisplay) [weakSelf sendEvent:WSD_EV_PRESENTED payload:&e2 len:sizeof(e2) extra:nil];
      if (sw && sw.pendingBuffer && [sw immediatePresentEnabled] && !sw.fgRealPending) [sw tickPlane];
    });
  }];
  if (sigEv) [cb encodeSignalEvent:sigEv value:sigVal];
  [cb presentDrawable:d];
  /* The drawable does not keep its layer, which Metal's queue reads when it presents (the Metal HUD of the
   * performance sharing does): a plane removed meanwhile, as when a game recreates its swapchain, would free it first
   * (2026-10-21: wsd crashed in libMTLHud on a nil layer). The command buffer keeps it until it completes. */
  CAMetalLayer *layer = self.layer;
  self.inFlightGpuBuffers++;
  const CFTimeInterval commitMediaSec = CACurrentMediaTime();
  [cb addCompletedHandler:^(id<MTLCommandBuffer> c) {
    (void)layer;
    BOOL ok = (c.status == MTLCommandBufferStatusCompleted);
    double gpuStart = c.GPUStartTime;
    double gpuEnd = c.GPUEndTime;
    double gpuExecNs = (ok && gpuStart > 0.0 && gpuEnd > gpuStart)
                           ? (gpuEnd - gpuStart) * 1e9
                           : 0.0;
    double gpuWaitNs = (ok && gpuStart > 0.0 && commitMediaSec > 0.0)
                           ? fmax(0.0, gpuStart - commitMediaSec) * 1e9
                           : 0.0;
    uint64_t gpuNs = (!redisplay && gpuExecNs > 0.0) ? (uint64_t)gpuExecNs : 0;
    const char *errStr = !ok ? (c.error.localizedDescription.UTF8String ?: "unknown") : NULL;
    if (!ok) {
      if (ranFrameGen) LOG("window %u: MetalFX FrameGen failed: %s", ev.window_id, errStr);
      if (scaler) LOG("window %u: MetalFX presentation failed: %s", ev.window_id, errStr);
    }
    dispatch_async(dispatch_get_main_queue(), ^{
      WsdWindow *sw = weakSelf;
      if (sw && sw.inFlightGpuBuffers > 0) sw.inFlightGpuBuffers--;
      if (!ok) {
        if (!drawFlag.fired) {
          drawFlag.fired = YES;
          if (sw && sw.unpresentedDrawables > 0) sw.unpresentedDrawables--;
        }
        if (ranFrameGen) { g_frame_gen = NO; [sw resetFrameGen]; }
        if (scaler) g_spatial_upscale = NO;
      } else {
        if (gpuExecNs > 0.0) {
          if (isOverlayFrame && !redisplay) {
            if (usedWaitEv) {
              g_gpuFenceWaitEmaNs = g_gpuFenceWaitInit
                                        ? (g_gpuFenceWaitEmaNs * 0.8 + gpuWaitNs * 0.2)
                                        : gpuWaitNs;
              g_gpuFenceWaitInit = YES;
            } else if (!presentHeldReal || (sw && sw.fgActive)) {
              g_gpuSchedWaitEmaNs = g_gpuSchedWaitInit
                                        ? (g_gpuSchedWaitEmaNs * 0.8 + gpuWaitNs * 0.2)
                                        : gpuWaitNs;
              g_gpuSchedWaitInit = YES;
            }
          }
        }
        if (gpuNs && sw) {
          if (ranFrameGen) {
            if (sw.fgActive)
              sw.fgGpuEmaNs = sw.fgGpuEmaNs > 0.0 ? (sw.fgGpuEmaNs * 0.8 + (double)gpuNs * 0.2) : (double)gpuNs;
            sw.fgGpuSumNs += gpuNs;
            if (++sw.fgGpuCount == 120) {
              PERF_LOG("window %u: MetalFX FrameGen 120 generated frames (%lux%lu -> %lux%lu%s), GPU avg %.2f ms",
                       sw.windowId, (unsigned long)srcWidth, (unsigned long)srcHeight,
                       (unsigned long)drawableWidth, (unsigned long)drawableHeight,
                       scaler ? "+spatial" : "", sw.fgGpuSumNs / 120.0 / 1e6);
              sw.fgGpuSumNs = 0;
              sw.fgGpuCount = 0;
            }
          } else if (scaler) {
            sw.spatialGpuSumNs += gpuNs;
            if (++sw.spatialGpuCount == 120) {
              PERF_LOG("window %u: MetalFX Spatial 120 frames (%lux%lu -> %lux%lu, %s), GPU avg %.2f ms",
                       sw.windowId, (unsigned long)srcWidth, (unsigned long)srcHeight,
                       (unsigned long)spatialOutWidth, (unsigned long)spatialOutHeight,
                       sw.spatialDirectInput ? "direct" : "copy", sw.spatialGpuSumNs / 120.0 / 1e6);
              sw.spatialGpuSumNs = 0;
              sw.spatialGpuCount = 0;
            }
          }
        }
      }
      if (b && !redisplay && sw) [sw releaseBuffer:b serial:serial shown:YES];
      if (sw && sw.isOverlay && sw.pendingBuffer && [sw canPresentImmediately]) {
        [sw tickPlane];
      }
    });
  }];
  [cb commit];
}

/* Moves and/or resizes the content area. Pixels are converted with the effective scale (backing_scale()); y counts
 * down from the top of the main screen (Cocoa counts up from its bottom). One EV_RESIZE follows a size change. */
- (void)setFramePx:(const struct wsd_window_frame *)f {
  NSWindow *w = self.window;
  if (g_headless) {
    BOOL resized = (f->flags & WSD_FRAME_SIZE) != 0;
    BOOL clamped = NO;
    if (resized) {
      uint32_t cw = MIN(f->width, kHeadlessWidth);
      uint32_t ch = MIN(f->height, kHeadlessHeight);
      clamped = (cw != f->width || ch != f->height);
      NSRect content = NSMakeRect(0, 0, cw, ch);
      self.transitioning = YES;
      [w setFrame:[w frameRectForContentRect:content] display:NO];
      self.view.frame = content;
      self.transitioning = NO;
      [self sendResize];
    }
    if (clamped || (f->flags & WSD_FRAME_MOVE)) [self sendFrame];
    return;
  }
  WsdScale s = backing_scale_xy(w);
  NSRect content = [w contentRectForFrameRect:w.frame];
  if (f->flags & WSD_FRAME_SIZE) content.size = NSMakeSize(f->width / s.x, f->height / s.y);
  if (f->flags & WSD_FRAME_MOVE) {
    double top = NSMaxY(primary_screen_metrics().frame);
    content.origin = NSMakePoint(f->x / s.x, top - f->y / s.y - content.size.height);
  } else {
    content.origin.y += [w contentRectForFrameRect:w.frame].size.height - content.size.height; /* keep the top edge */
  }
  BOOL resized = (f->flags & WSD_FRAME_SIZE) != 0;
  self.transitioning = YES;
  [w setFrame:[w frameRectForContentRect:content] display:YES];
  self.transitioning = NO;
  LOG("window %u frame px (%d,%d %ux%u) flags 0x%x", self.windowId, f->x, f->y, f->width, f->height, f->flags);
  WsdScale now = backing_scale_xy(w);
  BOOL rescaled = s.x != now.x || s.y != now.y;
  if (resized || rescaled) [self sendResize];
  /* AppKit keeps a title bar below the menu bar and inside the screen (a Win32 caption is shorter than the macOS
   * title bar, e.g. a maximized window): the client takes the frame the window really got. */
  NSRect got = [w contentRectForFrameRect:w.frame];
  if (rescaled || fabs(got.origin.x - content.origin.x) > 0.5 || fabs(got.origin.y - content.origin.y) > 0.5 ||
      fabs(got.size.width - content.size.width) > 0.5 || fabs(got.size.height - content.size.height) > 0.5)
    [self sendFrame];
}

/* The level the window's own state asks for (adjust_levels may raise it). A fullscreen window rises above the menu
 * bar and the Dock only while wsd is the active app, as in Wine's Mac driver (-[WineWindow minimumLevelForActive:]).
 * A level outlives the activation: kept up after Cmd-Tab, the window covered the app the user went to, which had the
 * keyboard and the mouse under the game's picture (2026-10-23, Rocket League in fullscreen). The presentation options
 * need nothing of the kind: macOS applies them only while the app is active. */
- (NSWindowLevel)levelForActive:(BOOL)active {
  if (self.fullscreen && active) return self.presentationHidden ? NSNormalWindowLevel : (NSMainMenuWindowLevel + 1);
  return [self floatsForActive:active] ? NSFloatingWindowLevel : NSNormalWindowLevel;
}

/* A topmost window floats above the other apps' windows, except a fullscreen one while wsd is not active, as in Wine's
 * Mac driver by default (TOPMOST_FLOAT_INACTIVE_NONFULLSCREEN). A game in D3D exclusive fullscreen has its window
 * topmost (Neptune's swapchain sets HWND_TOPMOST, as DXMT and Windows do): floating, it stayed over every app the
 * player went to (2026-10-23: the browser a game opened, then Discord, came to the front under its picture). */
- (BOOL)floatsForActive:(BOOL)active {
  return self.topmost && (active || !self.fullscreen);
}

/* A fullscreen window keeps covering its screen when that screen changes (resolution, scale). The client hears of the
 * size in pixels when the frame moved, or when the scale did (rescaled): the same points are other pixels then. */
- (void)fitScreen:(BOOL)rescaled {
  NSScreen *winScreen = self.window.screen;
  NSRect want = winScreen ? winScreen.frame : primary_screen_metrics().frame;
  if (!self.fullscreen) return;
  BOOL moved = !NSEqualRects(self.window.frame, want);
  if (moved) {
    self.transitioning = YES;
    [self.window setFrame:want display:YES];
    self.transitioning = NO;
  }
  if (moved || rescaled) [self sendResize];
}

/* The scale changed from old to the effective one (a game's display mode): a window that is not fullscreen keeps its
 * size and place in pixels, which are the client's, and takes other points. */
- (void)keepPixelsFromScale:(WsdScale)old {
  if (self.fullscreen || self.nativeFullscreen || self.nativeFullscreenTransition || self.window.miniaturized) return;
  NSWindow *w = self.window;
  NSRect content = [w contentRectForFrameRect:w.frame];
  double top = NSMaxY(primary_screen_metrics().frame);
  struct wsd_window_frame f = {self.windowId, WSD_FRAME_MOVE | WSD_FRAME_SIZE, (int32_t)lround(content.origin.x * old.x),
                               (int32_t)lround((top - NSMaxY(content)) * old.y), (uint32_t)lround(content.size.width * old.x),
                               (uint32_t)lround(content.size.height * old.y)};
  [self setFramePx:&f];
}

- (void)setFullscreenMode:(BOOL)on {
  if (g_headless) {
    NSRect content = NSMakeRect(0, 0, kHeadlessWidth, kHeadlessHeight);
    self.transitioning = YES;
    [self.window setFrame:[self.window frameRectForContentRect:content] display:NO];
    self.view.frame = content;
    self.transitioning = NO;
    self.fullscreen = on;
    [self sendResize];
    return;
  }
  if (self.nativeFullscreen || self.nativeFullscreenTransition) {
    if (on) {
      self.clientFullscreen = YES;
      [self sendResize];
    } else if (self.clientFullscreen) {
      self.clientFullscreen = NO;
      if (self.nativeFullscreen) [self.window toggleFullScreen:nil];
    }
    return;
  }
  if (on == self.fullscreen) return;
  NSWindow *w = self.window;
  self.transitioning = YES;
  if (on) {
    self.savedFrame = w.frame;
    self.savedStyle = w.styleMask;
    w.collectionBehavior = NSWindowCollectionBehaviorFullScreenNone;
    w.styleMask = NSWindowStyleMaskBorderless;
    w.hasShadow = NO;
    [w setFrame:w.screen ? w.screen.frame : primary_screen_metrics().frame display:YES];
    @try {
      NSApp.presentationOptions = NSApplicationPresentationHideDock | NSApplicationPresentationHideMenuBar;
      self.presentationHidden = YES;
    } @catch (NSException *ex) {
      self.presentationHidden = NO;
      LOG("presentationOptions refused: %s", ex.reason.UTF8String);
    }
  } else {
    w.styleMask = self.savedStyle;
    w.hasShadow = YES;
    BOOL canNativeFS = (self.savedStyle & NSWindowStyleMaskTitled) && (self.savedStyle & NSWindowStyleMaskResizable);
    w.collectionBehavior = canNativeFS ? NSWindowCollectionBehaviorFullScreenPrimary
                                       : NSWindowCollectionBehaviorFullScreenNone;
    [w setFrame:self.savedFrame display:YES];
    NSApp.presentationOptions = NSApplicationPresentationDefault;
    self.presentationHidden = NO;
  }
  [w makeFirstResponder:self.view];
  self.transitioning = NO;
  self.fullscreen = on;
  self.hasSavedStyle = NO;
  adjust_levels(NSApp.active);
  [self syncDirectScanout];
  [self logState:on ? "fullscreen-on" : "fullscreen-off"];
  [self sendResize];
}

- (void)removeOverlay {
  WsdWindow *o = self.overlay;
  if (!o) return;
  if (o.pendingBuffer) [o releaseBuffer:o.pendingBuffer serial:o.pendingSerial shown:NO];
  [o signalPendingEventIfAny];
  o.pendingBuffer = nil;
  o.lastBuffer = nil;
  [o resetFrameGen];
  reset_overlay_gpu_wait_emas();
  if (o.overlaySublayer.superlayer) [o.overlaySublayer removeFromSuperlayer];
  self.overlay = nil;
  self.directScanout = NO;
  self.overlayGone = YES;
  self.redisplay = YES;
}

/* Places the overlay plane at a rectangle of the content view given in pixels (top-left origin). */
- (WsdWindow *)overlayAt:(NSRect)px {
  WsdWindow *o = self.overlay;
  BOOL created = NO;
  if (!o) {
    created = YES;
    WsdScale s = [self clientScale];
    o = [WsdWindow new];
    o.isOverlay = YES;
    o.base = self;
    o.windowId = self.windowId;
    o.client = self.client;
    o.window = self.window;
    o.overlaySublayer = make_metal_layer();
    o.overlaySublayer.framebufferOnly = !(g_spatial_upscale && !self.directScanout);
    o.overlaySublayer.maximumDrawableCount = g_overlay_max_drawables;
    o.overlaySublayer.contentsScale = s.x;
    o.layer = o.overlaySublayer;
    self.overlay = o;
    LOG("window %u: overlay plane created", self.windowId);
  }
  BOOL rectChanged = created || !NSEqualRects(px, self.overlayPx);
  self.overlayPx = px;
  [self syncDirectScanout];
  /* A new plane is placed even at the rectangle of the one before it: a game that recreates its swapchain removes
   * the plane and presents again to the same rectangle, and the new layer would stay 0x0 (never displayed). */
  if (!self.directScanout && (rectChanged || !o.overlaySublayer.superlayer)) {
    [self layoutOverlay];
    LOG("window %u: overlay at px (%.0f,%.0f %.0fx%.0f)", self.windowId, px.origin.x, px.origin.y, px.size.width, px.size.height);
  } else if (rectChanged && self.directScanout) {
    LOG("window %u: direct-to-display rect px (%.0f,%.0f %.0fx%.0f)", self.windowId, px.origin.x, px.origin.y,
        px.size.width, px.size.height);
  }
  return o;
}

- (void)destroy {
  [self.view cancelComposition];
  [self logState:"destroy"];
  [self removeOverlay];
  if (self.pendingBuffer) [self releaseBuffer:self.pendingBuffer serial:self.pendingSerial shown:NO];
  [self signalPendingEventIfAny];
  self.pendingBuffer = nil;
  [self.link invalidate];
  self.link = nil;
  self.stalled = NO;
  if (self.relative) {
    restore_input_state();
    self.relative = NO;
  }
  sync_cursor();
  if (!g_headless && self.fullscreen) NSApp.presentationOptions = NSApplicationPresentationDefault;
  self.window.delegate = nil;
  [self.window orderOut:nil];
  [self.window close];
  self.window = nil;
  adjust_levels(NSApp.active);
}
@end

/* ---------------------------------------------------------------- client connection */

/* SetCursorPos's screen pixels to global display points (origin top-left of the screen with the menu bar). In a
 * window of the client, the pixel goes where the window shows it, through -pointerScale as the moves come back:
 * with the scale alone, a warp into a window showing a frame taller than its view came back lower (a 1418 px high
 * frame in a 1359 px view, as Killing Floor's: a warp to y=709 comes back as 740). Elsewhere, the screen's scale. */
static CGPoint warp_point(WsdClient *c, int32_t x, int32_t y) {
  double top = NSMaxY(primary_screen_metrics().frame);
  for (NSWindow *nw in NSApp.orderedWindows) {
    if (![nw isKindOfClass:WsdNSWindow.class]) continue;
    WsdWindow *w = (WsdWindow *)nw.delegate;
    if (w.client != c || !w.shown) continue;
    /* client pixels from the content's top-left, as -sendFrame gives it */
    WsdScale ps = [w pointerScale];
    double cx = x, cy = y;
    if (!w.fullscreen) {
      WsdScale s = [w clientScale];
      NSRect r = [nw contentRectForFrameRect:nw.frame];
      cx -= r.origin.x * s.x;
      cy -= (top - NSMaxY(r)) * s.y;
    }
    NSSize v = w.view.bounds.size;
    if (cx >= 0 && cy >= 0 && cx < v.width * ps.x && cy < v.height * ps.y)
      return [w screenPointForPixel:NSMakePoint(cx, cy)];
  }
  WsdScale s = backing_scale_xy(nil);
  return CGPointMake(x / s.x, y / s.y);
}

@implementation WsdClient
- (void)ensureWriteSource {
  if (self.writeSrc) return;
  self.writeSrc = dispatch_source_create(DISPATCH_SOURCE_TYPE_WRITE, self.fd, 0, dispatch_get_main_queue());
  __weak WsdClient *ws = self;
  dispatch_source_set_event_handler(self.writeSrc, ^{
    WsdClient *s = ws;
    [s flush];
    if (s && !s.outbuf.length && s.writeSrc) { dispatch_source_cancel(s.writeSrc); s.writeSrc = nil; }
  });
  dispatch_resume(self.writeSrc);
}
- (void)send:(uint32_t)type payload:(const void *)p len:(uint32_t)n extra:(NSData *)extra {
  if (self.dead) return;
  uint32_t extraLen = (uint32_t)extra.length;
  uint32_t total = n + extraLen;
  if (total > WSD_MAX_PAYLOAD) return;
  struct wsd_hdr h = {type, total};
  if (self.outbuf.length == 0) {
    struct iovec iov[3];
    int niov = 0;
    iov[niov++] = (struct iovec){&h, sizeof(h)};
    if (n) iov[niov++] = (struct iovec){(void *)p, n};
    if (extraLen) iov[niov++] = (struct iovec){(void *)extra.bytes, extraLen};
    ssize_t r;
    do {
      r = writev(self.fd, iov, niov);
    } while (r < 0 && errno == EINTR);
    if (r == (ssize_t)(sizeof(h) + total)) return;
    if (r < 0 && errno != EAGAIN) { [self close]; return; }
    size_t skip = r > 0 ? (size_t)r : 0;
    for (int i = 0; i < niov; i++) {
      if (skip >= iov[i].iov_len) {
        skip -= iov[i].iov_len;
      } else {
        [self.outbuf appendBytes:(const uint8_t *)iov[i].iov_base + skip length:iov[i].iov_len - skip];
        skip = 0;
      }
    }
    [self ensureWriteSource];
    return;
  }
  [self.outbuf appendBytes:&h length:sizeof(h)];
  if (n) [self.outbuf appendBytes:p length:n];
  if (extraLen) [self.outbuf appendData:extra];
  if (self.outbuf.length > (8u << 20)) { /* client stopped reading */
    LOG("client %d output backlog over 8 MiB, dropping it", self.pid);
    [self close];
    return;
  }
  [self flush];
}
- (void)flush {
  while (self.outbuf.length) {
    ssize_t r = write(self.fd, self.outbuf.bytes, self.outbuf.length);
    if (r > 0) {
      [self.outbuf replaceBytesInRange:NSMakeRange(0, (NSUInteger)r) withBytes:NULL length:0];
      continue;
    }
    if (r < 0 && errno == EINTR) continue;
    if (r < 0 && errno == EAGAIN) {
      [self ensureWriteSource];
      return;
    }
    [self close];
    return;
  }
}
- (void)error:(uint32_t)req code:(int32_t)code {
  struct wsd_ev_error e = {req, code};
  LOG("client %d: request %u failed with %d", self.pid, req, code);
  [self send:WSD_EV_ERROR payload:&e len:sizeof(e) extra:nil];
}
- (void)close {
  if (self.dead) return;
  self.dead = YES;
  for (WsdWindow *w in self.windows.allValues) [w destroy];
  [self.windows removeAllObjects];
  /* its planes on other clients' windows go with it */
  for (WsdClient *c in g_clients)
    for (WsdWindow *w in c.windows.allValues)
      if (w.overlay && w.overlay.client == self) [w removeOverlay];
  [self.buffers removeAllObjects]; /* textures die after in-flight command buffers release them */
  for (WsdAudio *a in self.audio.allValues) {
    audio_clock_leave(a);
    dispatch_async(a.input ? g_audio_input_queue : g_audio_queue, ^{ [a teardown]; });
  }
  [self.audio removeAllObjects];
  for (WsdCamera *cam in self.cameras.allValues) {
    dispatch_async(g_camera_queue, ^{ [cam teardown]; });
  }
  [self.cameras removeAllObjects];
  if (g_cursor && [self.cursors.allValues containsObject:g_cursor]) {
    g_cursor = nil;
    apply_cursor();
  }
  [self.cursors removeAllObjects];
  [self.events removeAllObjects];
  if (self.displayAssertion) {
    IOPMAssertionRelease(self.displayAssertion);
    self.displayAssertion = kIOPMNullAssertionID;
  }
  for (NSNumber *f in self.fdQueue) close(f.intValue);
  [self.fdQueue removeAllObjects];
  if (self.readSrc) dispatch_source_cancel(self.readSrc);
  if (self.writeSrc) dispatch_source_cancel(self.writeSrc);
  close(self.fd);
  LOG("client %d disconnected", self.pid);
  [g_clients removeObject:self];
  BOOL samePidAlive = NO;
  for (WsdClient *c in g_clients) {
    if (!c.dead && c.pid == self.pid) { samePidAlive = YES; break; }
  }
  if (g_clients.count == 0) wsd_mach_stash_purge_all();
  else if (!samePidAlive) wsd_mach_stash_purge_pid(self.pid);
  for (WsdClient *c in g_clients) {
    if (c.windows.count > 0 && c.appIconImage) maybe_apply_app_icon(c);
  }
  if (g_mode_owner == self) set_display_mode(nil, 0, 0); /* the game that switched the display is gone */
  if (g_terminate_pending && g_clients.count == 0) {
    g_terminate_pending = NO;
    LOG("the game is gone, the logout, restart or shutdown goes on");
    [NSApp replyToApplicationShouldTerminate:YES];
  }
  if (g_exit_on_disconnect && g_clients.count == 0) {
    restore_input_state();
    exit(0);
  }
}

- (WsdWindow *)win:(uint32_t)wid req:(uint32_t)req {
  WsdWindow *w = self.windows[@(wid)];
  if (!w) [self error:req code:-ENOENT];
  return w;
}

/* The window a client may place an overlay plane on: its own, else the one window of that id another client of this
 * session has. A browser embedded in a game (CEF) draws from its own GPU process into a window of the game's. */
- (WsdWindow *)winToPresent:(uint32_t)wid req:(uint32_t)req {
  WsdWindow *w = self.windows[@(wid)], *found = nil;
  if (w) return w;
  for (WsdClient *c in g_clients) {
    if (c == self || !(w = c.windows[@(wid)])) continue;
    if (found) { [self error:req code:-EEXIST]; return nil; } /* ambiguous */
    found = w;
  }
  if (!found) [self error:req code:-ENOENT];
  return found;
}

- (void)createWindow:(const struct wsd_window_create *)c title:(NSString *)title {
  if (!c->window_id || self.windows[@(c->window_id)] || self.windows.count >= WSD_MAX_WINDOWS ||
      !c->width_px || !c->height_px || c->width_px > 16384 || c->height_px > 16384) {
    [self error:WSD_WINDOW_CREATE code:-EINVAL];
    return;
  }
  uint32_t reqW = g_headless ? MIN(c->width_px, kHeadlessWidth) : c->width_px;
  uint32_t reqH = g_headless ? MIN(c->height_px, kHeadlessHeight) : c->height_px;
  NSWindowStyleMask style = g_headless ? NSWindowStyleMaskBorderless : style_mask(c->style);
  WsdScale s = backing_scale_xy(nil);
  NSRect r = g_headless ? NSMakeRect(0, 0, reqW, reqH) : NSMakeRect(120, 120, reqW / s.x, reqH / s.y);
  WsdWindow *w = [WsdWindow new];
  w.windowId = c->window_id;
  w.client = self;
  w.window = [[WsdNSWindow alloc] initWithContentRect:r styleMask:style backing:NSBackingStoreBuffered defer:g_headless];
  w.window.releasedWhenClosed = NO;
  w.window.opaque = YES;
  w.window.backgroundColor = NSColor.blackColor;
  /* Titled, resizable windows (e.g. VRChat) support native macOS Full Screen via the green button or Ctrl+Cmd+F
   * (Option-clicking the green button still zooms through WSD_EV_ZOOM). Borderless/fixed windows stay non-fullscreen
   * so game-driven WINDOW_FULLSCREEN and splash screens are unaffected. */
  BOOL canNativeFS = !g_headless && (style & NSWindowStyleMaskTitled) && (style & NSWindowStyleMaskResizable);
  w.window.collectionBehavior = canNativeFS ? NSWindowCollectionBehaviorFullScreenPrimary
                                            : NSWindowCollectionBehaviorFullScreenNone;
  w.window.tabbingMode = NSWindowTabbingModeDisallowed;
  w.window.title = title;
  w.window.acceptsMouseMovedEvents = !g_headless;
  w.topmost = (c->style & WSD_STYLE_TOPMOST) != 0;
  ((WsdNSWindow *)w.window).noActivate = g_headless || (c->style & WSD_STYLE_NOACTIVATE) != 0;
  w.window.level = [w levelForActive:NO];
  w.window.delegate = w;
  w.view = [[WsdView alloc] initWithFrame:NSMakeRect(0, 0, r.size.width, r.size.height)];
  w.view.owner = w;
  if (!g_headless) {
    w.view.wantsLayer = YES;
    w.layer = (CAMetalLayer *)w.view.layer;
  }
  w.window.contentView = w.view;
  if (!g_headless) {
    /* the cursor the client set shows over the content (-cursorUpdate:) */
    [w.view addTrackingArea:[[NSTrackingArea alloc]
                                initWithRect:NSZeroRect
                                     options:NSTrackingCursorUpdate | NSTrackingMouseEnteredAndExited |
                                             NSTrackingActiveInActiveApp | NSTrackingInVisibleRect
                                       owner:w.view
                                    userInfo:nil]];
    [w.window makeFirstResponder:w.view];
    w.link = [w.view displayLinkWithTarget:w selector:@selector(tick:)];
    if (g_frame_rate_cap > 0) {
      float hz = (float)g_frame_rate_cap;
      w.link.preferredFrameRateRange = CAFrameRateRangeMake(hz, hz, hz);
    } else {
      float maxHz = (float)[w windowMaxHz];
      w.link.preferredFrameRateRange = CAFrameRateRangeMake(maxHz, maxHz, maxHz);
    }
    [w.link addToRunLoop:NSRunLoop.mainRunLoop forMode:NSRunLoopCommonModes];
  }
  self.windows[@(c->window_id)] = w;
  LOG("client %d: window %u %ux%u px%s style 0x%x", self.pid, c->window_id, reqW, reqH,
      g_headless ? " (headless)" : "", c->style);
}

- (void)audioOpen:(const struct wsd_audio_open *)o input:(BOOL)input {
  uint32_t type = input ? WSD_AUDIO_OPEN_INPUT : WSD_AUDIO_OPEN;
  if (!self.fdQueue.count) { [self error:type code:-EBADF]; return; }
  int fd = self.fdQueue.firstObject.intValue;
  [self.fdQueue removeObjectAtIndex:0];
  uint32_t sample = o->format == WSD_AUDIO_S16 ? 2 : o->format == WSD_AUDIO_S24 ? 3 : o->format == WSD_AUDIO_U8 ? 1
                    : (o->format == WSD_AUDIO_S32 || o->format == WSD_AUDIO_F32) ? 4 : 0;
  struct stat st;
  size_t page = (size_t)getpagesize();
  uint64_t floor_off = o->offset & ~(uint64_t)(page - 1), delta = o->offset - floor_off;
  uint64_t maplen = (delta + o->size + page - 1) & ~(uint64_t)(page - 1);
  if (!o->stream_id || self.audio[@(o->stream_id)] || self.audio.count >= 32 || !sample || !o->channels ||
      o->channels > 8 || o->frame_bytes != sample * o->channels || o->rate < 4000 || o->rate > 384000 ||
      !o->ring_frames || o->ring_frames > (1u << 22) || o->size < sizeof(struct wsd_audio_ring) +
      (uint64_t)o->ring_frames * o->frame_bytes || (delta % 8) || fstat(fd, &st) ||
      (uint64_t)st.st_size < o->offset + o->size) { /* the mapping may end in a partial page past EOF: never read */
    close(fd);
    [self error:type code:-EINVAL];
    return;
  }
  void *p = mmap(NULL, maplen, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)floor_off);
  close(fd);
  if (p == MAP_FAILED) { [self error:type code:-errno]; return; }
  WsdAudio *a = [WsdAudio new];
  a.streamId = o->stream_id;
  a.map = p;
  a.mapLen = (size_t)maplen;
  struct wsd_audio_rt *rt = calloc(1, sizeof(*rt));
  rt->ring = (struct wsd_audio_ring *)((uint8_t *)p + delta);
  rt->data = (uint8_t *)rt->ring + sizeof(struct wsd_audio_ring);
  rt->ring_frames = o->ring_frames;
  rt->frame_bytes = o->frame_bytes;
  rt->silence = o->format == WSD_AUDIO_U8 ? 0x80 : 0;
  rt->channels = o->channels;
  rt->rate = o->rate;
  a.rt = rt;
  a.input = input;
  self.audio[@(o->stream_id)] = a;
  LOG("client %d: audio %s stream %u: format %u, %u Hz, %u channels, ring %u frames", self.pid,
      input ? "input" : "output", o->stream_id, o->format,
      o->rate, o->channels, o->ring_frames);

  struct wsd_audio_open open = *o;
  pid_t pid = self.pid;
  __weak WsdClient *weakSelf = self;
  dispatch_async(input ? g_audio_input_queue : g_audio_queue, ^{
    OSStatus e = input ? [a setUpInput:open] : [a setUp:open sample:sample];
    if (e == noErr) return;
    LOG("client %d: audio stream %u: AudioUnit setup failed (%d)", pid, open.stream_id, (int)e);
    dispatch_async(dispatch_get_main_queue(), ^{
      WsdClient *c = weakSelf;
      if (c.audio[@(open.stream_id)] != a) return; /* closed meanwhile */
      [c.audio removeObjectForKey:@(open.stream_id)];
      audio_clock_leave(a);
      [c error:type code:-EIO];
    });
  });
}
/* A cursor image (SetCursor with a cursor that is not one of the Mac's): pixels are the game's, which the screen
 * shows at the effective scale (backing_scale()). At most 64 per client. */
- (void)defineCursor:(const struct wsd_cursor_define *)c {
  if (!self.fdQueue.count) { [self error:WSD_CURSOR_DEFINE code:-EBADF]; return; }
  int fd = self.fdQueue.firstObject.intValue;
  [self.fdQueue removeObjectAtIndex:0];
  struct stat st;
  if (c->cursor_id < WSD_CURSOR_FIRST_DEFINED || (!self.cursors[@(c->cursor_id)] && self.cursors.count >= 64) ||
      !c->width || !c->height || c->width > 256 || c->height > 256 || c->stride < c->width * 4 ||
      c->size < (uint64_t)c->stride * c->height || c->hot_x < 0 || c->hot_y < 0 || (uint32_t)c->hot_x >= c->width ||
      (uint32_t)c->hot_y >= c->height || fstat(fd, &st) || (uint64_t)st.st_size < c->offset + c->size) {
    close(fd);
    [self error:WSD_CURSOR_DEFINE code:-EINVAL];
    return;
  }
  NSMutableData *pixels = [NSMutableData dataWithLength:(NSUInteger)c->size];
  ssize_t got = pread(fd, pixels.mutableBytes, (size_t)c->size, (off_t)c->offset);
  close(fd);
  if (got != (ssize_t)c->size) { [self error:WSD_CURSOR_DEFINE code:-EIO]; return; }
  CGDataProviderRef provider = CGDataProviderCreateWithCFData((__bridge CFDataRef)pixels);
  CGColorSpaceRef srgb = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGImageRef image = CGImageCreate(c->width, c->height, 8, 32, c->stride, srgb,
                                   kCGBitmapByteOrder32Little | kCGImageAlphaFirst, provider, NULL, false,
                                   kCGRenderingIntentDefault);
  CGColorSpaceRelease(srgb);
  CGDataProviderRelease(provider);
  if (!image) { [self error:WSD_CURSOR_DEFINE code:-EINVAL]; return; }
  double s = backing_scale(nil);
  NSImage *picture = [[NSImage alloc] initWithCGImage:image size:NSMakeSize(c->width / s, c->height / s)];
  CGImageRelease(image);
  NSCursor *cursor = [[NSCursor alloc] initWithImage:picture hotSpot:NSMakePoint(c->hot_x / s, c->hot_y / s)];
  NSCursor *old = self.cursors[@(c->cursor_id)];
  self.cursors[@(c->cursor_id)] = cursor;
  if (old && g_cursor == old) {
    g_cursor = cursor;
    apply_cursor();
  }
}

static BOOL client_has_overlay(WsdClient *c) {
  for (WsdWindow *w in c.windows.allValues) {
    if (w.overlay) return YES;
  }
  return NO;
}

static void maybe_apply_app_icon(WsdClient *client) {
  if (g_headless || !client || client.dead || !client.appIconImage || client.appIconApplied) return;
  BOOL otherHasWindow = NO, otherHasOverlay = NO;
  for (WsdClient *c in g_clients) {
    if (c == client || c.dead) continue;
    if (c.windows.count > 0) {
      otherHasWindow = YES;
      if (client_has_overlay(c)) otherHasOverlay = YES;
    }
  }
  BOOL selfHasWindow = client.windows.count > 0;
  BOOL selfHasOverlay = client_has_overlay(client);
  BOOL allow = !NSApp.applicationIconImage ||
               (!selfHasWindow && !otherHasWindow) ||
               (selfHasWindow && (selfHasOverlay || !otherHasOverlay));
  if (!allow) return;
  for (WsdClient *c in g_clients) c.appIconApplied = NO;
  NSApp.applicationIconImage = client.appIconImage;
  client.appIconApplied = YES;
  LOG("client %d: applied application icon (%.0fx%.0f)", client.pid,
      client.appIconImage.size.width, client.appIconImage.size.height);
}

/* The Dock and Cmd-Tab icon of the whole server (one game per wsd): the client's program icon. */
- (void)appIcon:(const struct wsd_app_icon *)a {
  if (!self.fdQueue.count) { [self error:WSD_APP_ICON code:-EBADF]; return; }
  int fd = self.fdQueue.firstObject.intValue;
  [self.fdQueue removeObjectAtIndex:0];
  struct stat st;
  if (!a->width || !a->height || a->width > 1024 || a->height > 1024 || a->stride < a->width * 4 ||
      a->size < (uint64_t)a->stride * a->height || fstat(fd, &st) || (uint64_t)st.st_size < a->offset + a->size) {
    close(fd);
    [self error:WSD_APP_ICON code:-EINVAL];
    return;
  }
  NSMutableData *pixels = [NSMutableData dataWithLength:(NSUInteger)a->size];
  ssize_t got = pread(fd, pixels.mutableBytes, (size_t)a->size, (off_t)a->offset);
  close(fd);
  if (got != (ssize_t)a->size) { [self error:WSD_APP_ICON code:-EIO]; return; }
  CGDataProviderRef provider = CGDataProviderCreateWithCFData((__bridge CFDataRef)pixels);
  CGColorSpaceRef srgb = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGImageRef image = CGImageCreate(a->width, a->height, 8, 32, a->stride, srgb,
                                   kCGBitmapByteOrder32Little | kCGImageAlphaFirst, provider, NULL, false,
                                   kCGRenderingIntentDefault);
  CGColorSpaceRelease(srgb);
  CGDataProviderRelease(provider);
  if (!image) { [self error:WSD_APP_ICON code:-EINVAL]; return; }
  self.appIconImage = [[NSImage alloc] initWithCGImage:image size:NSZeroSize];
  self.appIconApplied = NO;
  CGImageRelease(image);
  maybe_apply_app_icon(self);
  if (!self.appIconApplied) {
    LOG("client %d: deferring application icon %ux%u (waiting for window)", self.pid, a->width, a->height);
  }
}

- (void)attachBuffer:(const struct wsd_buffer_attach *)a {
  if (!self.fdQueue.count) { [self error:WSD_BUFFER_ATTACH code:-EBADF]; return; }
  int fd = self.fdQueue.firstObject.intValue;
  [self.fdQueue removeObjectAtIndex:0];
  if (g_headless) {
    close(fd);
    if (!a->buffer_id || self.buffers[@(a->buffer_id)] || self.buffers.count >= WSD_MAX_BUFFERS ||
        !a->width || !a->height || a->width > 16384 || a->height > 16384) {
      [self error:WSD_BUFFER_ATTACH code:-EINVAL];
      return;
    }
    WsdBuffer *b = [WsdBuffer new];
    b.bufferId = a->buffer_id; b.width = a->width; b.height = a->height; b.stride = a->stride; b.format = a->format;
    self.buffers[@(a->buffer_id)] = b;
    return;
  }
  /* All 4 bytes per pixel; sampling converts each to the BGRA8 drawable. */
  MTLPixelFormat pf = a->format == WSD_FMT_BGRA8 ? MTLPixelFormatBGRA8Unorm
                      : a->format == WSD_FMT_RGBA8 ? MTLPixelFormatRGBA8Unorm
                      : a->format == WSD_FMT_RGB10A2 ? MTLPixelFormatRGB10A2Unorm : MTLPixelFormatInvalid;
  NSUInteger align = pf != MTLPixelFormatInvalid ? [g_dev minimumLinearTextureAlignmentForPixelFormat:pf] : 1;
  struct stat st;
  size_t page = (size_t)getpagesize();
  uint64_t floor_off = a->offset & ~(uint64_t)(page - 1), delta = a->offset - floor_off;
  uint64_t maplen = (delta + a->size + page - 1) & ~(uint64_t)(page - 1);
  if (!a->buffer_id || self.buffers[@(a->buffer_id)] || self.buffers.count >= WSD_MAX_BUFFERS ||
      pf == MTLPixelFormatInvalid || !a->width || !a->height || a->width > 16384 || a->height > 16384 ||
      a->stride < (uint64_t)a->width * 4 || a->size < (uint64_t)a->stride * a->height || (a->stride % align) ||
      (delta % align) || fstat(fd, &st) || (uint64_t)st.st_size < floor_off + maplen) {
    close(fd);
    [self error:WSD_BUFFER_ATTACH code:-EINVAL];
    return;
  }
  void *p = mmap(NULL, maplen, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)floor_off);
  close(fd); /* the mapping keeps the object alive */
  if (p == MAP_FAILED) { [self error:WSD_BUFFER_ATTACH code:-errno]; return; }
  size_t len = (size_t)maplen;
  id<MTLBuffer> mb = [g_dev newBufferWithBytesNoCopy:p length:len options:MTLResourceStorageModeShared
                                         deallocator:^(void *ptr, NSUInteger l) { munmap(ptr, l); }];
  if (!mb) { munmap(p, len); [self error:WSD_BUFFER_ATTACH code:-ENOMEM]; return; }
  MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:pf width:a->width
                                                                               height:a->height mipmapped:NO];
  td.usage = MTLTextureUsageShaderRead;
  td.storageMode = MTLStorageModeShared;
  id<MTLTexture> tex = [mb newTextureWithDescriptor:td offset:(NSUInteger)delta bytesPerRow:a->stride];
  if (!tex) { [self error:WSD_BUFFER_ATTACH code:-EINVAL]; return; }
  WsdBuffer *b = [WsdBuffer new];
  b.bufferId = a->buffer_id; b.width = a->width; b.height = a->height; b.stride = a->stride; b.format = a->format;
  b.texture = tex;
  b.cpu = (uint8_t *)p + delta;
  self.buffers[@(a->buffer_id)] = b;
  LOG("client %d: buffer %u %ux%u stride %u fmt %u mapped %zu bytes (no copy)", self.pid, a->buffer_id, a->width,
      a->height, a->stride, a->format, len);
}

- (void)attachSurface:(const struct wsd_buffer_attach_surface *)a {
  mach_port_t port = wsd_mach_stash_pop(a->mach_token, WSD_MACH_KIND_IOSURFACE);
  MTLPixelFormat pf = a->format == WSD_FMT_BGRA8 ? MTLPixelFormatBGRA8Unorm
                      : a->format == WSD_FMT_RGBA8 ? MTLPixelFormatRGBA8Unorm
                      : a->format == WSD_FMT_RGB10A2 ? MTLPixelFormatRGB10A2Unorm : MTLPixelFormatInvalid;
  if (!a->buffer_id || self.buffers[@(a->buffer_id)] || self.buffers.count >= WSD_MAX_BUFFERS ||
      pf == MTLPixelFormatInvalid || !a->width || !a->height || a->width > 16384 || a->height > 16384) {
    wsd_mach_dealloc_send(port);
    [self error:WSD_BUFFER_ATTACH_SURFACE code:-EINVAL];
    return;
  }
  IOSurfaceRef surf = NULL;
  if (port != MACH_PORT_NULL) {
    surf = IOSurfaceLookupFromMachPort(port);
    wsd_mach_dealloc_send(port);
  }
  if (!surf && a->iosurface_id) surf = IOSurfaceLookup(a->iosurface_id);
  if (!surf) {
    [self error:WSD_BUFFER_ATTACH_SURFACE code:-ENOENT];
    return;
  }
  if (IOSurfaceGetWidth(surf) < a->width || IOSurfaceGetHeight(surf) < a->height ||
      IOSurfaceGetBytesPerElement(surf) < 4) {
    CFRelease(surf);
    [self error:WSD_BUFFER_ATTACH_SURFACE code:-EINVAL];
    return;
  }
  WsdBuffer *b = [WsdBuffer new];
  b.bufferId = a->buffer_id;
  b.width = a->width;
  b.height = a->height;
  b.stride = (uint32_t)IOSurfaceGetBytesPerRow(surf);
  b.format = a->format;
  b.surface = surf; /* owned (+1) */
  if (!g_headless) {
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:pf width:a->width
                                                                                 height:a->height mipmapped:NO];
    td.usage = MTLTextureUsageShaderRead;
    td.storageMode = MTLStorageModeShared;
    id<MTLTexture> tex = [g_dev newTextureWithDescriptor:td iosurface:surf plane:0];
    if (!tex) {
      [self error:WSD_BUFFER_ATTACH_SURFACE code:-EIO];
      return;
    }
    b.texture = tex;
  }
  self.buffers[@(a->buffer_id)] = b;
  LOG("client %d: buffer %u %ux%u fmt %u attached via IOSurface (id=%u)", self.pid, a->buffer_id, a->width,
      a->height, a->format, (unsigned)IOSurfaceGetID(surf));
}

- (void)debugInject:(WsdWindow *)w scenario:(uint32_t)sc {
  NSWindow *nw = w.window;
  WsdScale s = [w clientScale];
  NSInteger wn = nw.windowNumber;
  NSTimeInterval t = NSProcessInfo.processInfo.systemUptime;
  NSPoint p = NSMakePoint(10 / s.x, w.view.bounds.size.height - 20 / s.y); /* pixel (10,20) */
  g_injecting = YES;
  if (sc == 1) {
    NSEvent *kd = [NSEvent keyEventWithType:NSEventTypeKeyDown location:NSZeroPoint modifierFlags:0 timestamp:t
                               windowNumber:wn context:nil characters:@"a" charactersIgnoringModifiers:@"a"
                                  isARepeat:NO keyCode:kVK_ANSI_A];
    NSEvent *ku = [NSEvent keyEventWithType:NSEventTypeKeyUp location:NSZeroPoint modifierFlags:0 timestamp:t
                               windowNumber:wn context:nil characters:@"a" charactersIgnoringModifiers:@"a"
                                  isARepeat:NO keyCode:kVK_ANSI_A];
    NSEvent *sd = [NSEvent keyEventWithType:NSEventTypeFlagsChanged location:NSZeroPoint
                              modifierFlags:NSEventModifierFlagShift timestamp:t windowNumber:wn context:nil
                                 characters:@"" charactersIgnoringModifiers:@"" isARepeat:NO keyCode:kVK_Shift];
    NSEvent *su = [NSEvent keyEventWithType:NSEventTypeFlagsChanged location:NSZeroPoint modifierFlags:0 timestamp:t
                               windowNumber:wn context:nil characters:@"" charactersIgnoringModifiers:@""
                                  isARepeat:NO keyCode:kVK_Shift];
    NSEvent *md = [NSEvent mouseEventWithType:NSEventTypeLeftMouseDown location:p modifierFlags:0 timestamp:t
                                 windowNumber:wn context:nil eventNumber:1 clickCount:1 pressure:1];
    NSEvent *mu = [NSEvent mouseEventWithType:NSEventTypeLeftMouseUp location:p modifierFlags:0 timestamp:t
                                 windowNumber:wn context:nil eventNumber:2 clickCount:1 pressure:0];
    NSEvent *rd = [NSEvent mouseEventWithType:NSEventTypeRightMouseDown location:p modifierFlags:0 timestamp:t
                                 windowNumber:wn context:nil eventNumber:3 clickCount:1 pressure:1];
    NSEvent *ru = [NSEvent mouseEventWithType:NSEventTypeRightMouseUp location:p modifierFlags:0 timestamp:t
                                 windowNumber:wn context:nil eventNumber:4 clickCount:1 pressure:0];
    NSEvent *mm = [NSEvent mouseEventWithType:NSEventTypeMouseMoved location:p modifierFlags:0 timestamp:t
                                 windowNumber:wn context:nil eventNumber:5 clickCount:0 pressure:0];
    for (NSEvent *e in @[ kd, ku, sd, su, md, mu, rd, ru, mm ]) [nw sendEvent:e];
    CGEventRef sw = CGEventCreateScrollWheelEvent(NULL, kCGScrollEventUnitLine, 2, -3, 1);
    [w.view scrollWheel:[NSEvent eventWithCGEvent:sw]];
    CFRelease(sw);
  } else if (sc == 2) {
    /* Raw delta path: CGEvent mouse-moved carrying deltas, handed to the view. */
    CGEventRef mv = CGEventCreateMouseEvent(NULL, kCGEventMouseMoved, CGPointMake(100, 100), kCGMouseButtonLeft);
    CGEventSetIntegerValueField(mv, kCGMouseEventDeltaX, 5);
    CGEventSetIntegerValueField(mv, kCGMouseEventDeltaY, -7);
    [w.view mouseMoved:[NSEvent eventWithCGEvent:mv]];
    CFRelease(mv);
  } else if (sc == 3) {
    /* Motion outside the clip rect: expect clamped coordinates (flag bit 0). */
    NSPoint far = NSMakePoint(w.view.bounds.size.width - 1, 1);
    NSEvent *mm = [NSEvent mouseEventWithType:NSEventTypeMouseMoved location:far modifierFlags:0 timestamp:t
                                 windowNumber:wn context:nil eventNumber:6 clickCount:0 pressure:0];
    [nw sendEvent:mm];
  }
  g_injecting = NO;
}

- (void)handle:(uint32_t)type data:(const uint8_t *)d len:(uint32_t)n {
#define NEED(T) if (n < sizeof(struct T)) { [self error:type code:-EMSGSIZE]; return; } const struct T *m = (const void *)d
  switch (type) {
  case WSD_HELLO: {
    NEED(wsd_hello);
    struct wsd_hello_reply r = display_info();
    g_display = r;
    LOG("client %d hello version %u", self.pid, m->version);
    [self send:WSD_EV_HELLO payload:&r len:sizeof(r) extra:nil];
    if (g_mach_service_name[0]) {
      struct wsd_ev_mach_port mp;
      memset(&mp, 0, sizeof(mp));
      mp.server_pid = (uint32_t)getpid();
      mp.flags = g_mach_caps;
      snprintf(mp.service_name, sizeof(mp.service_name), "%s", g_mach_service_name);
      [self send:WSD_EV_MACH_PORT payload:&mp len:sizeof(mp) extra:nil];
    }
    push_clipboard_to_client(self);
    break;
  }
  case WSD_WINDOW_CREATE: {
    NEED(wsd_window_create);
    NSString *title = [[NSString alloc] initWithBytes:d + sizeof(*m) length:n - sizeof(*m)
                                             encoding:NSUTF8StringEncoding] ?: @"";
    [self createWindow:m title:title];
    break;
  }
  case WSD_WINDOW_DESTROY: {
    NEED(wsd_window);
    WsdWindow *w = [self win:m->window_id req:type];
    if (w) { [w destroy]; [self.windows removeObjectForKey:@(m->window_id)]; }
    break;
  }
  case WSD_WINDOW_SHOW: {
    NEED(wsd_window_flag);
    WsdWindow *w = [self win:m->window_id req:type];
    if (!w) break;
    w.minimizedOut = NO;
    if (g_headless) {
      if (m->value) {
        [w sendResize];
        [w sendFrame];
        if (m->value == 1) {
          struct wsd_window_flag f = {w.windowId, 1};
          [w sendEvent:WSD_EV_FOCUS payload:&f len:sizeof(f) extra:nil];
        }
      }
      break;
    }
    if (m->value) {
      if (w.pendingHide) {
        w.pendingHide = 0; /* still on screen: the hide never happened */
        LOG("window %u: hidden and shown again within %llu ms, kept on screen", w.windowId,
            (unsigned long long)(HIDE_DELAY_NS / NSEC_PER_MSEC));
      }
      if (m->value == 1) {
        if (!g_ever_active) [NSApp activateIgnoringOtherApps:YES];
        else [NSApp activate];
      }
      BOOL tempMoveToSpace = (m->value == 1) && (!w.window.onActiveSpace || !g_ever_active) &&
                             !w.nativeFullscreen && !w.nativeFullscreenTransition;
      if (tempMoveToSpace)
        w.window.collectionBehavior |= NSWindowCollectionBehaviorMoveToActiveSpace;
      [w orderInFront:m->value == 1];
      if (tempMoveToSpace) {
        __weak WsdWindow *ww = w;
        dispatch_async(dispatch_get_main_queue(), ^{
          WsdWindow *sw = ww;
          if (sw && sw.window && !sw.nativeFullscreenTransition)
            sw.window.collectionBehavior &= ~NSWindowCollectionBehaviorMoveToActiveSpace;
        });
      }
      [w sendResize];
      maybe_apply_app_icon(self);
      [w logState:"show"];
      __weak WsdWindow *ww = w;
      dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 1000000000), dispatch_get_main_queue(), ^{ [ww logState:"show+1s"]; });
    } else {
      [w hideSoon];
    }
    break;
  }
  case WSD_WINDOW_FULLSCREEN: {
    NEED(wsd_window_flag);
    WsdWindow *w = [self win:m->window_id req:type];
    if (w) [w setFullscreenMode:m->value != 0];
    break;
  }
  case WSD_IME_SET_STATE: {
    NEED(wsd_ime_state);
    WsdView *view = [self win:m->window_id req:type].view;
    view.imeEnabled = !g_ime_disabled && (m->state == WSD_IME_AUTO || m->state == WSD_IME_OPEN);
    if (view.imeEnabled && m->state == WSD_IME_OPEN) view.imeOpen = YES;
    else [view resetTextFocus];
    break;
  }
  case WSD_IME_SET_RECT: {
    NEED(wsd_ime_rect);
    WsdView *view = [self win:m->window_id req:type].view;
    if (!view.imeEnabled) break;
    view.imeRectPx = NSMakeRect(m->x, m->y, m->width, m->height);
    view.hasImeRect = YES;
    if (view.hasMarkedText) [view.inputContext invalidateCharacterCoordinates];
    break;
  }
  case WSD_CURSOR_VISIBLE: {
    NEED(wsd_window_flag);
    BOOL hiding = !m->value && !g_cursor_hide_wanted;
    g_cursor_hide_wanted = !m->value;
    /* Wine can hide the pointer for a few ms as its composition window appears.
     * Automatic mode passes keys through immediately. Allow time for the cursor to
     * return before discarding the preedit unless input or focus has already changed. */
    if (hiding) {
      static unsigned generation;
      unsigned hide = ++generation;
      dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 100 * NSEC_PER_MSEC), dispatch_get_main_queue(), ^{
        if (generation != hide || !g_cursor_hide_wanted) return;
        for (WsdClient *c in g_clients.allObjects)
          for (WsdWindow *w in c.windows.allValues)
            if (![w.view manualTextInput]) [w.view resetTextFocus];
      });
    }
    sync_cursor();
    break;
  }
  case WSD_CURSOR_CLIP: {
    NEED(wsd_cursor_clip);
    WsdWindow *w = [self win:m->window_id req:type];
    if (!w) break;
    w.clip = m->enable && m->width && m->height;
    w.clipPx = NSMakeRect(m->x, m->y, m->width, m->height);
    break;
  }
  case WSD_RELATIVE_MOUSE: {
    NEED(wsd_window_flag);
    if (g_headless) break;
    WsdWindow *w = [self win:m->window_id req:type];
    if (!w) break;
    BOOL on = m->value != 0;
    if (on) [w.view resetTextFocus];
    /* The pointer belongs to the game only while its window is key and shows frames, since disassociating it is
     * global: a request made before waits, and -windowDidBecomeKey: or the next frame shown takes the pointer. */
    if (on && (w.stalled || !w.window.keyWindow)) {
      w.relative = YES;
      LOG("client %d: relative mouse on, waiting for %s", self.pid,
          !w.stalled ? "the window to be key" : w.window.keyWindow ? "a frame" : "a frame and the window to be key");
      break;
    }
    if (on != w.relative) {
      CGError e = CGAssociateMouseAndMouseCursorPosition(!on);
      LOG("client %d: relative mouse %s -> CGAssociateMouseAndMouseCursorPosition(%d) = %d", self.pid,
          on ? "on" : "off", !on, e);
      if (e != kCGErrorSuccess) { [self error:type code:e]; break; }
      w.relative = on;
      g_relative_global = on;
    }
    break;
  }
  case WSD_BUFFER_ATTACH: {
    NEED(wsd_buffer_attach);
    [self attachBuffer:m];
    break;
  }
  case WSD_BUFFER_ATTACH_SURFACE: {
    NEED(wsd_buffer_attach_surface);
    [self attachSurface:m];
    break;
  }
  case WSD_EVENT_IMPORT: {
    NEED(wsd_event_import);
    mach_port_t port = wsd_mach_stash_pop(m->mach_token, WSD_MACH_KIND_SHARED_EVENT);
    if (!m->event_id || self.events[@(m->event_id)] || port == MACH_PORT_NULL) {
      wsd_mach_dealloc_send(port);
      [self error:type code:port == MACH_PORT_NULL ? -ENOENT : -EINVAL];
      break;
    }
    if (!g_dev || ![g_dev respondsToSelector:@selector(newSharedEventWithMachPort:)]) {
      wsd_mach_dealloc_send(port);
      [self error:type code:-ENOTSUP];
      break;
    }
    id<MTLSharedEvent> ev = [(id<WsdMTLDeviceSPI>)g_dev newSharedEventWithMachPort:port];
    wsd_mach_dealloc_send(port);
    if (!ev) { [self error:type code:-EIO]; break; }
    self.events[@(m->event_id)] = ev;
    break;
  }
  case WSD_EVENT_DESTROY: {
    NEED(wsd_event_destroy);
    if (!self.events[@(m->event_id)]) { [self error:type code:-ENOENT]; break; }
    [self.events removeObjectForKey:@(m->event_id)];
    break;
  }
  case WSD_AUDIO_OPEN:
  case WSD_AUDIO_OPEN_INPUT: {
    NEED(wsd_audio_open);
    [self audioOpen:m input:type == WSD_AUDIO_OPEN_INPUT];
    break;
  }
  case WSD_AUDIO_START:
  case WSD_AUDIO_STOP:
  case WSD_AUDIO_RESET:
  case WSD_AUDIO_CLOSE: {
    NEED(wsd_audio_stream);
    WsdAudio *a = self.audio[@(m->stream_id)];
    if (!a) { [self error:type code:-ENOENT]; break; }
    if (type == WSD_AUDIO_START) {
      if (!a.input) { /* the device has AUDIO_PATIENCE_NS to read the ring before the clock does */
        atomic_store_explicit(&a.rt->patience_ns, AUDIO_PATIENCE_NS, memory_order_relaxed);
        atomic_store_explicit(&a.rt->pulled_ns, now_ns(), memory_order_release);
        dispatch_async(g_audio_clock_queue, ^{ audio_clock_follow(a, YES); });
      }
      atomic_store_explicit(&a.rt->running, 1, memory_order_release);
      uint32_t stream = m->stream_id;
      pid_t pid = self.pid;
      __weak WsdClient *weakSelf = self;
      dispatch_async(a.input ? g_audio_input_queue : g_audio_queue, ^{
        OSStatus e = [a startUnit];
        if (e == noErr) return;
        LOG("client %d: audio stream %u: start failed (%d)", pid, stream, (int)e);
        dispatch_async(dispatch_get_main_queue(), ^{
          WsdClient *c = weakSelf;
          if (c && !c.dead) [c error:WSD_AUDIO_START code:-EIO];
        });
      });
    } else if (type == WSD_AUDIO_STOP) {
      atomic_store_explicit(&a.rt->running, 0, memory_order_release); /* silence from the next render on */
      audio_clock_leave(a);
      dispatch_async(a.input ? g_audio_input_queue : g_audio_queue, ^{ [a stopUnit]; });
    } else if (type == WSD_AUDIO_RESET) {
      if (a.input) { [self error:type code:-EINVAL]; break; } /* the client reads the ring: it resets it itself */
      _Atomic uint64_t *wp = (_Atomic uint64_t *)&a.rt->ring->write_frames;
      atomic_store_explicit((_Atomic uint64_t *)&a.rt->ring->read_frames,
                            atomic_load_explicit(wp, memory_order_acquire), memory_order_release);
    } else {
      [self.audio removeObjectForKey:@(m->stream_id)];
      audio_clock_leave(a);
      dispatch_async(a.input ? g_audio_input_queue : g_audio_queue, ^{ [a teardown]; });
    }
    break;
  }
  case WSD_BUFFER_DETACH: {
    NEED(wsd_buffer);
    ((WsdBuffer *)self.buffers[@(m->buffer_id)]).detached = YES;
    [self.buffers removeObjectForKey:@(m->buffer_id)];
    break;
  }
  case WSD_PRESENT: {
    NEED(wsd_present);
    uint64_t rx = now_ns();
    WsdWindow *w = [self win:m->window_id req:type];
    WsdBuffer *b = self.buffers[@(m->buffer_id)];
    if (!w) break;
    if (!b) { [self error:type code:-ENOENT]; break; }
    if (g_headless) {
      struct wsd_ev_presented ev = {w.windowId, b.bufferId, m->serial, m->client_time_ns, rx, rx, rx, 0, 0};
      w.lastBuffer = b;
      w.nPresented++;
      [w frameShownAt:rx];
      [w sendEvent:WSD_EV_PRESENTED payload:&ev len:sizeof(ev) extra:nil];
      [w releaseBuffer:b serial:m->serial shown:YES];
      break;
    }
    if (w.pendingBuffer) { /* mailbox: the newer frame replaces the unshown one */
      [w releaseBuffer:w.pendingBuffer serial:w.pendingSerial shown:NO];
      w.replaced++;
    }
    w.pendingBuffer = b;
    w.pendingSerial = m->serial;
    w.pendingClientNs = m->client_time_ns;
    w.pendingReceivedNs = rx;
    break;
  }
  case WSD_DEBUG_INPUT: {
    NEED(wsd_debug_input);
    /* test only (driving a game from a host-side script): the target is the largest visible window of any client */
    WsdWindow *best = nil;
    double area = 0;
    for (WsdClient *c in g_clients)
      for (WsdWindow *w in c.windows.allValues) {
        NSSize sz = w.window.frame.size;
        if ((w.shown || g_headless || (m->kind == 4 && w.window.miniaturized)) && sz.width * sz.height > area) {
          area = sz.width * sz.height;
          best = w;
        }
      }
    if (!best) { [self error:type code:-ENOENT]; break; }
    NSWindow *nw = best.window;
    if (m->kind == 4) {
      /* the AppKit calls behind the title bar, its buttons and the Dock: the delegate sees what a user does */
      double top = NSMaxY(primary_screen_metrics().frame);
      NSRect f = nw.frame;
      switch (m->a) {
      case WSD_DEBUG_WINDOW_MOVE: [nw setFrameTopLeftPoint:NSMakePoint(m->b, top - m->reserved)]; break;
      case WSD_DEBUG_WINDOW_SIZE: {
        NSRect c = [nw contentRectForFrameRect:f];
        c.origin.y += c.size.height - m->reserved;
        c.size = NSMakeSize(m->b, m->reserved);
        [nw setFrame:[nw frameRectForContentRect:c] display:YES];
        break;
      }
      case WSD_DEBUG_WINDOW_MINIMIZE: [nw performMiniaturize:nil]; break;
      case WSD_DEBUG_WINDOW_RESTORE: [nw deminiaturize:nil]; break;
      case WSD_DEBUG_WINDOW_ZOOM: [nw performZoom:nil]; break;
      case WSD_DEBUG_WINDOW_CLOSE: [nw performClose:nil]; break;
      case WSD_DEBUG_APP_QUIT: [NSApp terminate:nil]; break;
      }
      LOG("debug window action %u (%u, %u) -> window %u", m->a, m->b, m->reserved, best.windowId);
      break;
    }
    NSTimeInterval t = NSProcessInfo.processInfo.systemUptime;
    if (g_probe_enabled && (m->kind == 2 || (m->kind == 1 && m->b)))
      probe_arm(m->kind == 1 ? "key" : "click");
    g_injecting = YES;
    if (m->kind == 3) {
      /* raw mouse motion (relative mode test): delta x = a - 10000, delta y = b - 10000, through the view as a real
       * mouse-moved event carrying deltas */
      CGEventRef mv = CGEventCreateMouseEvent(NULL, kCGEventMouseMoved, CGPointMake(100, 100), kCGMouseButtonLeft);
      CGEventSetIntegerValueField(mv, kCGMouseEventDeltaX, (int64_t)m->a - 10000);
      CGEventSetIntegerValueField(mv, kCGMouseEventDeltaY, (int64_t)m->b - 10000);
      [best.view mouseMoved:[NSEvent eventWithCGEvent:mv]];
      CFRelease(mv);
      g_injecting = NO;
      break;
    }
    /* kinds 2 and 5: view pixels (a, b) are view points at the client scale; the view reports them back through
     * -pointerScale, as a real pointer's */
    WsdScale sc = [best clientScale];
    NSPoint p = NSMakePoint(m->a / sc.x, best.view.bounds.size.height - m->b / sc.y);
    if (m->kind == 1) {
      NSEvent *e = [NSEvent keyEventWithType:m->b ? NSEventTypeKeyDown : NSEventTypeKeyUp location:NSZeroPoint
                               modifierFlags:0 timestamp:t windowNumber:nw.windowNumber context:nil characters:@""
                 charactersIgnoringModifiers:@"" isARepeat:NO keyCode:(unsigned short)m->a];
      [nw sendEvent:e];
    } else if (m->kind == 5 || m->kind == 6) {
      /* pointer motion into the view, which unlike a click neither activates wsd nor makes the window key: 5 at view
       * pixels (a, b), 6 where CURSOR_WARP to screen pixels (a, b) would put the pointer (warp_point, for the
       * window's client), without moving it */
      if (m->kind == 6) {
        CGPoint g = warp_point(best.client, (int32_t)m->a, (int32_t)m->b);
        p = [nw convertPointFromScreen:NSMakePoint(g.x, NSMaxY(primary_screen_metrics().frame) - g.y)];
      }
      NSEvent *e = [NSEvent mouseEventWithType:NSEventTypeMouseMoved location:p modifierFlags:0 timestamp:t
                                windowNumber:nw.windowNumber context:nil eventNumber:0 clickCount:0 pressure:0];
      [best.view mouseMoved:e];
    } else if (m->kind == 2) {
      for (int i = 0; i < 2; i++) {
        NSEvent *e = [NSEvent mouseEventWithType:i ? NSEventTypeLeftMouseUp : NSEventTypeLeftMouseDown location:p
                                   modifierFlags:0 timestamp:t windowNumber:nw.windowNumber context:nil
                                     eventNumber:100 + i clickCount:1 pressure:i ? 0 : 1];
        [nw sendEvent:e];
      }
    }
    g_injecting = NO;
    if (m->kind == 5 || m->kind == 6) {
      WsdScale ps = [best pointerScale];
      LOG("debug input kind %u a %u b %u -> window %u: view %.0fx%.0f pt, frame shown %ux%u px, pointer scale %.4f x %.4f",
          m->kind, m->a, m->b, best.windowId, best.view.bounds.size.width, best.view.bounds.size.height,
          best.lastBuffer.width, best.lastBuffer.height, ps.x, ps.y);
    } else {
      LOG("debug input kind %u a %u b %u -> window %u", m->kind, m->a, m->b, best.windowId);
    }
    break;
  }
  case WSD_PRESENT_REGION: {
    NEED(wsd_present_region);
    uint64_t rx = now_ns();
    WsdWindow *w = [self winToPresent:m->present.window_id req:type];
    if (!w) break;
    if (!m->width || !m->height) {
      if (w.client == self || w.overlay.client == self) [w removeOverlay];
      break;
    }
    WsdBuffer *b = self.buffers[@(m->present.buffer_id)];
    if (!b) { [self error:type code:-ENOENT]; break; }
    if (g_headless) {
      struct wsd_ev_presented ev = {w.windowId, b.bufferId, m->present.serial, m->present.client_time_ns,
                                    rx, rx, rx, 0, 0};
      w.lastBuffer = b;
      w.nPresented++;
      [w frameShownAt:rx];
      [self send:WSD_EV_PRESENTED payload:&ev len:sizeof(ev) extra:nil];
      struct wsd_ev_release rel = {b.bufferId, 1, m->present.serial};
      [self send:WSD_EV_RELEASE payload:&rel len:sizeof(rel) extra:nil];
      break;
    }
    if (w.overlay && w.overlay.client != self) [w removeOverlay]; /* the plane's events go to who presents to it */
    WsdWindow *o = [w overlayAt:NSMakeRect(m->x, m->y, m->width, m->height)];
    o.client = self;
    maybe_apply_app_icon(self);
    if (o.pendingBuffer) {
      [o releaseBuffer:o.pendingBuffer serial:o.pendingSerial shown:NO];
      o.replaced++;
    }
    [o signalPendingEventIfAny];
    probe_frame(b, m->present.client_time_ns, rx);
    o.pendingBuffer = b;
    o.pendingSerial = m->present.serial;
    o.pendingClientNs = m->present.client_time_ns;
    o.pendingReceivedNs = rx;
    if ([o canPresentImmediately]) {
      [o tickPlane];
    } else if (o.window.visible && !(o.window.occlusionState & NSWindowOcclusionStateVisible)) {
      if (rx - o.occludedDrainNs >= 33 * NSEC_PER_MSEC) [o tickPlane];
      else [o scheduleOccludedDrain];
    }
    break;
  }
  case WSD_PRESENT_REGION2: {
    NEED(wsd_present_region2);
    uint64_t rx = now_ns();
    WsdWindow *w = [self winToPresent:m->region.present.window_id req:type];
    if (!w) break;
    if (!m->region.width || !m->region.height) {
      if (w.client == self || w.overlay.client == self) [w removeOverlay];
      break;
    }
    WsdBuffer *b = self.buffers[@(m->region.present.buffer_id)];
    if (!b) { [self error:type code:-ENOENT]; break; }
    id<MTLSharedEvent> waitEv = m->wait_event_id ? self.events[@(m->wait_event_id)] : nil;
    id<MTLSharedEvent> sigEv = m->signal_event_id ? self.events[@(m->signal_event_id)] : nil;
    if ((m->wait_event_id && !waitEv) || (m->signal_event_id && !sigEv)) {
      [self error:type code:-ENOENT];
      break;
    }
    if (g_headless) {
      struct wsd_ev_presented ev = {w.windowId, b.bufferId, m->region.present.serial, m->region.present.client_time_ns,
                                    rx, rx, rx, 0, 0};
      w.lastBuffer = b;
      w.nPresented++;
      [w frameShownAt:rx];
      [self send:WSD_EV_PRESENTED payload:&ev len:sizeof(ev) extra:nil];
      struct wsd_ev_release rel = {b.bufferId, 1, m->region.present.serial};
      [self send:WSD_EV_RELEASE payload:&rel len:sizeof(rel) extra:nil];
      signal_event_monotonic(sigEv, m->signal_value);
      break;
    }
    if (w.overlay && w.overlay.client != self) [w removeOverlay]; /* the plane's events go to who presents to it */
    WsdWindow *o = [w overlayAt:NSMakeRect(m->region.x, m->region.y, m->region.width, m->region.height)];
    o.client = self;
    maybe_apply_app_icon(self);
    if (o.pendingBuffer) {
      [o releaseBuffer:o.pendingBuffer serial:o.pendingSerial shown:NO];
      o.replaced++;
    }
    [o signalPendingEventIfAny];
    probe_frame(b, m->region.present.client_time_ns, rx);
    o.pendingBuffer = b;
    o.pendingWaitEvent = waitEv;
    o.pendingWaitValue = m->wait_value;
    o.pendingSignalEvent = sigEv;
    o.pendingSignalValue = m->signal_value;
    o.pendingSerial = m->region.present.serial;
    o.pendingClientNs = m->region.present.client_time_ns;
    o.pendingReceivedNs = rx;
    if ([o canPresentImmediately]) {
      [o tickPlane];
    } else if (o.window.visible && !(o.window.occlusionState & NSWindowOcclusionStateVisible)) {
      if (rx - o.occludedDrainNs >= 33 * NSEC_PER_MSEC) [o tickPlane];
      else [o scheduleOccludedDrain];
    }
    break;
  }
  case WSD_SET_TITLE: {
    NEED(wsd_window);
    WsdWindow *w = [self win:m->window_id req:type];
    if (w)
      w.window.title = [[NSString alloc] initWithBytes:d + sizeof(*m) length:n - sizeof(*m)
                                              encoding:NSUTF8StringEncoding] ?: @"";
    break;
  }
  case WSD_SET_FRAME_RATE: {
    NEED(wsd_window_flag);
    WsdWindow *w = [self win:m->window_id req:type];
    if (!w) break;
    float hz = (float)m->value;
    CAFrameRateRange range;
    if (g_frame_rate_cap > 0) {
      float cap = (float)g_frame_rate_cap;
      float eff = (hz > 0 && hz < cap) ? hz : cap;
      range = CAFrameRateRangeMake(eff, eff, eff);
    } else if (hz > 0) {
      range = CAFrameRateRangeMake(hz, hz, hz);
    } else {
      float maxHz = (float)[w windowMaxHz];
      range = CAFrameRateRangeMake(maxHz, maxHz, maxHz);
    }
    w.link.preferredFrameRateRange = range;
    if (w.overlay && w.overlay.link) w.overlay.link.preferredFrameRateRange = range;
    LOG("client %d: window %u preferred frame rate %u Hz", self.pid, m->window_id, m->value);
    break;
  }
  case WSD_PING: {
    NEED(wsd_ping);
    struct wsd_ping r = *m;
    r.time_ns = now_ns();
    [self send:WSD_EV_PONG payload:&r len:sizeof(r) extra:nil];
    break;
  }
  case WSD_DEBUG_INJECT: {
    NEED(wsd_window_flag);
    WsdWindow *w = [self win:m->window_id req:type];
    if (w) [self debugInject:w scenario:m->value];
    break;
  }
  case WSD_WINDOW_SET_FRAME: {
    NEED(wsd_window_frame);
    WsdWindow *w = [self win:m->window_id req:type];
    if (!w) break;
    if (((m->flags & WSD_FRAME_SIZE) && (!m->width || !m->height || m->width > 16384 || m->height > 16384)) ||
        w.fullscreen) {
      [self error:type code:-EINVAL];
      break;
    }
    if (w.nativeFullscreen || w.nativeFullscreenTransition) {
      if (m->flags & WSD_FRAME_SIZE) [w sendResize];
      break;
    }
    [w setFramePx:m];
    break;
  }
  case WSD_WINDOW_SET_STYLE: {
    NEED(wsd_window_flag);
    WsdWindow *w = [self win:m->window_id req:type];
    if (w) [w setStyle:m->value];
    break;
  }
  case WSD_WINDOW_MINIMIZE: {
    NEED(wsd_window_flag);
    WsdWindow *w = [self win:m->window_id req:type];
    if (w) [w minimize:m->value != 0];
    break;
  }
  case WSD_APP_ICON: {
    NEED(wsd_app_icon);
    [self appIcon:m];
    break;
  }
  case WSD_OPEN_URL: {
    /* A link the game opens (the guest's xdg-open sends it): web addresses only, never a file or another app's
     * scheme. The log names the host alone: the rest may hold a sign-in code. */
    NSString *text = [[NSString alloc] initWithBytes:d length:n encoding:NSUTF8StringEncoding];
    NSURL *url = text ? [NSURL URLWithString:text] : nil;
    NSString *scheme = url.scheme.lowercaseString;
    if (!url.host.length || !([scheme isEqualToString:@"https"] || [scheme isEqualToString:@"http"])) {
      [self error:type code:-EINVAL];
      break;
    }
    LOG("client %d: opening a %s link to %s", self.pid, scheme.UTF8String, url.host.UTF8String);
    if (![NSWorkspace.sharedWorkspace openURL:url]) [self error:type code:-EIO];
    break;
  }
  case WSD_SET_DISPLAY_MODE: {
    NEED(wsd_display_mode);
    /* ChangeDisplaySettings of a game: wsd has no display mode to switch, it lowers the scale it converts between pixels
     * and points with, as --render-percent does, so the picture the game renders at that size is stretched to the
     * screen and the pointer comes back in the pixels of that size. See PROTOCOL.md, "Display mode". */
    set_display_mode(self, m->width_px, m->height_px);
    break;
  }
  case WSD_CLIPBOARD_SET: {
    NSString *text = n ? [[NSString alloc] initWithBytes:d length:n encoding:NSUTF8StringEncoding] : @"";
    if (text) {
      NSPasteboard *pb = [NSPasteboard generalPasteboard];
      [pb clearContents];
      if (text.length) [pb setString:text forType:NSPasteboardTypeString];
      g_clipboard_change_count = pb.changeCount;
      LOG("client %d: updated macOS clipboard (%u UTF-8 bytes)", self.pid, n);
    }
    break;
  }
  case WSD_CURSOR_WARP: {
    NEED(wsd_cursor_pos);
    if (g_headless) break;
    /* SetCursorPos, only while wsd is the active app (a game behind another app must not move the user's pointer) and
     * outside relative mode (the pointer stands still there and the game reads deltas). As in Wine's Mac driver
     * (-[WineApplicationController setCursorPosition:]), without the 0.25 s after a warp during which macOS keeps the
     * pointer still, then the mouse moves already queued are dropped (-motion:). In a window, the pixel is the one
     * its moves report (warp_point). */
    if (!NSApp.active || g_relative_global) break;
    CGPoint to = warp_point(self, m->x, m->y);
    CGEventRef now_ev = CGEventCreate(NULL);
    CGPoint from = now_ev ? CGEventGetLocation(now_ev) : to;
    if (now_ev) CFRelease(now_ev);
    CGSetLocalEventsSuppressionInterval(0);
    CGError e = CGWarpMouseCursorPosition(to);
    CGSetLocalEventsSuppressionInterval(0.25);
    if (e != kCGErrorSuccess) { [self error:type code:-EIO]; break; }
    g_warp_time = NSProcessInfo.processInfo.systemUptime;
    CGPoint jump = CGPointMake(to.x - from.x, to.y - from.y);
    BOOL keep = fabs(jump.x) + fabs(jump.y) >= 1 && [NSApp.keyWindow isKindOfClass:WsdNSWindow.class];
    g_warp_jump = keep ? jump : CGPointZero;
    CGAssociateMouseAndMouseCursorPosition(true);
    break;
  }
  case WSD_CURSOR_DEFINE: {
    NEED(wsd_cursor_define);
    [self defineCursor:m];
    break;
  }
  case WSD_CURSOR_SET: {
    NEED(wsd_cursor_set);
    NSCursor *c = m->cursor >= WSD_CURSOR_FIRST_DEFINED ? self.cursors[@(m->cursor)] : system_cursor(m->cursor);
    if (!c) { [self error:type code:-ENOENT]; break; }
    g_cursor = c;
    apply_cursor();
    break;
  }
  case WSD_WINDOW_FOCUS: {
    NEED(wsd_window);
    if (g_headless) break;
    WsdWindow *w = [self win:m->window_id req:type];
    if (!w || !w.shown || ((WsdNSWindow *)w.window).noActivate) break;
    /* Wine activated the window (SetForegroundWindow, a dialog taking the focus): the key window follows, as Wine's
     * Mac driver gives it in ActivateWindow. wsd itself becomes active this way only at the game's start; later, a
     * window activated while another app is in front becomes key once wsd is active again. */
    if (NSApp.active) [w orderInFront:YES];
    else if (!g_ever_active) {
      [NSApp activateIgnoringOtherApps:YES];
      [w orderInFront:YES];
    } else
      g_focus_wanted = w;
    break;
  }
  case WSD_SCREEN_SAVER: {
    NEED(wsd_window_flag);
    /* SystemParametersInfo(SPI_SETSCREENSAVEACTIVE): while the client asks, the display does not sleep on its own,
     * as Wine's Mac driver does it (macdrv_SystemParametersInfo); the assertion goes with the client */
    if (!m->value && !self.displayAssertion) {
      IOPMAssertionID a = kIOPMNullAssertionID;
      if (IOPMAssertionCreateWithName(kIOPMAssertionTypePreventUserIdleDisplaySleep, kIOPMAssertionLevelOn,
                                      CFSTR("A Windows game asked to keep the display on"), &a) != kIOReturnSuccess) {
        [self error:type code:-EIO];
        break;
      }
      self.displayAssertion = a;
      LOG("client %d: the display stays on", self.pid);
    } else if (m->value && self.displayAssertion) {
      IOPMAssertionRelease(self.displayAssertion);
      self.displayAssertion = kIOPMNullAssertionID;
      LOG("client %d: the display may sleep again", self.pid);
    }
    break;
  }
  case WSD_CAMERA_LIST: {
    NSArray<AVCaptureDevice *> *devs = wsd_discover_cameras();
    uint32_t count = (uint32_t)MIN(devs.count, (NSUInteger)WSD_CAMERA_MAX_DEVS);
    struct wsd_ev_camera_list hdr = {count, 0};
    NSMutableData *extra = [NSMutableData dataWithLength:(NSUInteger)count * sizeof(struct wsd_camera_info)];
    struct wsd_camera_info *infos = extra.mutableBytes;
    for (uint32_t i = 0; i < count; i++) {
      wsd_populate_camera_info(devs[i], i, &infos[i]);
    }
    [self send:WSD_EV_CAMERA_LIST payload:&hdr len:sizeof(hdr) extra:(count ? extra : nil)];
    break;
  }
  case WSD_CAMERA_OPEN: {
    NEED(wsd_camera_open);
    if (!self.fdQueue.count) {
      struct wsd_ev_camera_opened rep = {m->stream_id, 0, 0, WSD_CAMERA_STATUS_ERROR, -EBADF, 0};
      [self send:WSD_EV_CAMERA_OPENED payload:&rep len:sizeof(rep) extra:nil];
      break;
    }
    int fd = self.fdQueue.firstObject.intValue;
    [self.fdQueue removeObjectAtIndex:0];
    struct stat st;
    size_t page = (size_t)getpagesize();
    uint64_t floor_off = m->offset & ~(uint64_t)(page - 1), delta = m->offset - floor_off;
    uint64_t maplen = (delta + m->size + page - 1) & ~(uint64_t)(page - 1);
    uint64_t frame_bytes = (uint64_t)m->width * (uint64_t)m->height * 3ULL;
    uint64_t need_bytes = sizeof(struct wsd_camera_shm) + 2ULL * frame_bytes;
    if (!m->stream_id || self.cameras[@(m->stream_id)] || self.cameras.count >= 8 ||
        m->width < 16 || m->height < 16 || m->width > 1920 || m->height > 1080 ||
        m->size < need_bytes || (delta % 8) || fstat(fd, &st) ||
        (uint64_t)st.st_size < m->offset + m->size) {
      close(fd);
      struct wsd_ev_camera_opened rep = {m->stream_id, 0, 0, WSD_CAMERA_STATUS_ERROR, -EINVAL, 0};
      [self send:WSD_EV_CAMERA_OPENED payload:&rep len:sizeof(rep) extra:nil];
      break;
    }
    void *p = mmap(NULL, (size_t)maplen, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)floor_off);
    close(fd);
    if (p == MAP_FAILED) {
      struct wsd_ev_camera_opened rep = {m->stream_id, 0, 0, WSD_CAMERA_STATUS_ERROR, -errno, 0};
      [self send:WSD_EV_CAMERA_OPENED payload:&rep len:sizeof(rep) extra:nil];
      break;
    }
    WsdCamera *cam = [WsdCamera new];
    cam.streamId = m->stream_id;
    cam.cameraIndex = m->camera_index;
    cam.width = m->width;
    cam.height = m->height;
    cam.frameBytes = (uint32_t)frame_bytes;
    cam.map = p;
    cam.mapLen = (size_t)maplen;
    cam.shm = (struct wsd_camera_shm *)((uint8_t *)p + delta);
    cam.pixels = (uint8_t *)cam.shm + sizeof(struct wsd_camera_shm);
    cam.client = self;
    memset(cam.shm, 0, sizeof(struct wsd_camera_shm));
    cam.shm->width = m->width;
    cam.shm->height = m->height;
    cam.shm->stride = m->width * 3u;
    cam.shm->status = WSD_CAMERA_STATUS_STARTING;
    self.cameras[@(m->stream_id)] = cam;

    uint32_t sid = m->stream_id, w = m->width, h = m->height, fps = m->fps_den ? m->fps_den : 30u;
    __weak WsdClient *weakSelf = self;
    dispatch_async(g_camera_queue, ^{
      int rc = [cam startOnCameraQueueWithFps:fps];
      dispatch_async(dispatch_get_main_queue(), ^{
        WsdClient *c = weakSelf;
        if (!c || c.dead || c.cameras[@(sid)] != cam) {
          if (rc == 0) dispatch_async(g_camera_queue, ^{ [cam teardown]; });
          return;
        }
        if (rc != 0) {
          [c.cameras removeObjectForKey:@(sid)];
          dispatch_async(g_camera_queue, ^{ [cam teardown]; });
          struct wsd_ev_camera_opened rep = {
              sid, 0, 0, (rc == -EACCES) ? WSD_CAMERA_STATUS_DENIED : WSD_CAMERA_STATUS_ERROR, rc, 0};
          [c send:WSD_EV_CAMERA_OPENED payload:&rep len:sizeof(rep) extra:nil];
        } else {
          struct wsd_ev_camera_opened rep = {sid, w, h, WSD_CAMERA_STATUS_STREAMING, 0, 0};
          [c send:WSD_EV_CAMERA_OPENED payload:&rep len:sizeof(rep) extra:nil];
        }
      });
    });
    break;
  }
  case WSD_CAMERA_CLOSE: {
    NEED(wsd_camera_stream);
    WsdCamera *cam = self.cameras[@(m->stream_id)];
    if (!cam) break;
    [self.cameras removeObjectForKey:@(m->stream_id)];
    dispatch_async(g_camera_queue, ^{ [cam teardown]; });
    break;
  }
  case WSD_QUIT:
    LOG("client %d asked the server to quit", self.pid);
    restore_input_state();
    [self flush];
    exit(0);
  default:
    [self error:type code:-ENOSYS];
  }
#undef NEED
}

- (void)readable {
  for (int iter = 0; iter < 32 && !self.dead; iter++) {
    uint8_t buf[16384];
    char ctl[CMSG_SPACE(sizeof(int) * 4)];
    struct iovec iov = {buf, sizeof(buf)};
    struct msghdr mh = {0};
    mh.msg_iov = &iov; mh.msg_iovlen = 1;
    mh.msg_control = ctl; mh.msg_controllen = sizeof(ctl);
    ssize_t r = recvmsg(self.fd, &mh, 0);
    if (r == 0 || (r < 0 && errno != EAGAIN && errno != EINTR)) { [self close]; return; }
    if (r < 0) {
      if (errno == EINTR) continue;
      break;
    }
    for (struct cmsghdr *c = CMSG_FIRSTHDR(&mh); c; c = CMSG_NXTHDR(&mh, c))
      if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
        int nfd = (int)((c->cmsg_len - CMSG_LEN(0)) / sizeof(int));
        for (int i = 0; i < nfd; i++) {
          int f;
          memcpy(&f, CMSG_DATA(c) + i * sizeof(int), sizeof(int));
          if (self.fdQueue.count >= 8) close(f); else [self.fdQueue addObject:@(f)];
        }
      }
    [self.inbuf appendBytes:buf length:(NSUInteger)r];
    NSUInteger off = 0;
    while (!self.dead && self.inbuf.length - off >= sizeof(struct wsd_hdr)) {
      struct wsd_hdr h;
      memcpy(&h, (const uint8_t *)self.inbuf.bytes + off, sizeof(h));
      if (h.len > WSD_MAX_PAYLOAD) { LOG("client %d: oversized message", self.pid); [self close]; return; }
      if (self.inbuf.length - off < sizeof(h) + h.len) break;
      uint8_t payload[WSD_MAX_PAYLOAD];
      memcpy(payload, (const uint8_t *)self.inbuf.bytes + off + sizeof(h), h.len);
      off += sizeof(h) + h.len;
      [self handle:h.type data:payload len:h.len];
    }
    if (!self.dead && off) [self.inbuf replaceBytesInRange:NSMakeRange(0, off) withBytes:NULL length:0];
  }
}
@end

/* ---------------------------------------------------------------- main */

/* The screen with the menu bar changed (resolution, scale, a screen plugged in or out): fullscreen windows take the
 * new frame and the clients hear of it (EV_DISPLAY), as Wine's Mac driver tells Wine
 * (-applicationDidChangeScreenParameters:). A work area alone (the Dock shown or hidden) is not news: the client
 * gives the game the whole screen. */
static BOOL screens_changed(void) {
  invalidate_primary_screen_cache();
  struct wsd_hello_reply r = display_info();
  BOOL rescaled = r.backing_scale_x1000 != g_display.backing_scale_x1000 ||
                  r.display_width_px != g_display.display_width_px || r.display_height_px != g_display.display_height_px;
  BOOL changed = rescaled || r.max_refresh_hz != g_display.max_refresh_hz ||
                 r.native_width_px != g_display.native_width_px || r.native_height_px != g_display.native_height_px;
  g_display = r; /* fitScreen already needs the new size to place the overlay and send EV_RESIZE */
  for (WsdClient *c in g_clients)
    for (WsdWindow *w in c.windows.allValues) [w fitScreen:rescaled];
  if (!changed) return NO;
  LOG("main screen now %ux%u px at %u Hz, scale %.2f (native %ux%u)", r.display_width_px, r.display_height_px,
      r.max_refresh_hz, r.backing_scale_x1000 / 1000.0, r.native_width_px, r.native_height_px);
  for (WsdClient *c in g_clients) [c send:WSD_EV_DISPLAY payload:&r len:sizeof(r) extra:nil];
  return YES;
}

/* SET_DISPLAY_MODE, or its owner going away (client nil, 0x0): the screen the clients see takes the size a game
 * chose, whatever its aspect ratio, or goes back to the native one. A side of the native screen or more is not lowered.
 * The client that asked always hears the screen as it is now (EV_DISPLAY), even when nothing changed: the driver
 * waits for it. */
static void set_display_mode(WsdClient *client, uint32_t width, uint32_t height) {
  if (g_headless) {
    if (client && !client.dead) {
      struct wsd_hello_reply r = display_info();
      [client send:WSD_EV_DISPLAY payload:&r len:sizeof(r) extra:nil];
    }
    return;
  }
  WsdScale base = scale_at(nil, NO);
  NSSize pt = primary_screen_metrics().frame.size;
  uint32_t native_w = (uint32_t)lround(pt.width * base.x), native_h = (uint32_t)lround(pt.height * base.y);
  uint32_t want_w = width && width < native_w ? width : 0, want_h = height && height < native_h ? height : 0;
  WsdScale old = backing_scale_xy(nil);
  if (want_w != g_mode_width_px || want_h != g_mode_height_px) {
    LOG("display mode %ux%u: %s", width, height,
        want_w || want_h ? "the clients see that size" : "back to the native screen");
    g_mode_width_px = want_w;
    g_mode_height_px = want_h;
  }
  g_mode_owner = want_w || want_h ? client : nil;
  WsdScale now = backing_scale_xy(nil);
  if (fabs(now.x - old.x) > 1e-9 || fabs(now.y - old.y) > 1e-9)
    for (WsdClient *c in g_clients)
      for (WsdWindow *w in c.windows.allValues) [w keepPixelsFromScale:old];
  if (!screens_changed() && client && !client.dead) {
    struct wsd_hello_reply r = display_info();
    [client send:WSD_EV_DISPLAY payload:&r len:sizeof(r) extra:nil];
  }
}

/* Back in wsd (Cmd-Tab, the Dock) with none of its windows visible: the largest of those in the Dock or minimized out
 * of sight comes back, as Wine's Mac driver brings one back (-unminimizeWindowIfNoneVisible). A game in exclusive
 * fullscreen minimizes itself when it goes to the background (Wine's D3D9, Unreal), and nothing was left to come back
 * to. The client hears it as the user's restore (EV_MINIMIZE 0). */
static void unminimize_if_none_visible(void) {
  if (g_headless) return;
  WsdWindow *best = nil;
  double area = 0;
  for (WsdClient *c in g_clients)
    for (WsdWindow *w in c.windows.allValues) {
      if (w.shown) return;
      NSSize sz = w.window.frame.size;
      if ((w.window.miniaturized || w.minimizedOut) && sz.width * sz.height > area) {
        area = sz.width * sz.height;
        best = w;
      }
    }
  if (!best) return;
  LOG("window %u comes back: no window was visible", best.windowId);
  if (best.window.miniaturized) {
    [best.window deminiaturize:nil]; /* -windowDidDeminiaturize: tells the client */
    return;
  }
  best.minimizedOut = NO;
  [best orderInFront:YES];
  struct wsd_window_flag f = {best.windowId, 0};
  [best sendEvent:WSD_EV_MINIMIZE payload:&f len:sizeof(f) extra:nil];
}

/* Whether the quit is a logout, a restart or a shutdown: the reason the Apple event gives, as Wine's Mac driver reads
 * it (-applicationShouldTerminate:). */
static BOOL session_ending(void) {
  NSAppleEventDescriptor *e = NSAppleEventManager.sharedAppleEventManager.currentAppleEvent;
  switch ([e attributeDescriptorForKeyword:kAEQuitReason].typeCodeValue) {
  case kAELogOut:
  case kAEReallyLogOut:
  case kAERestart:
  case kAEShowRestartDialog:
  case kAEShutDown:
  case kAEShowShutdownDialog:
    return YES;
  }
  return NO;
}

/* A logout, restart or shutdown leaves the game the time to close */
#define SESSION_END_WAIT (30 * NSEC_PER_SEC)

static void tell_deactivated(void) {
  for (WsdClient *c in g_clients) [c send:WSD_EV_APP_DEACTIVATED payload:NULL len:0 extra:nil];
}

/* Obelisk's overlay closed and left wsd behind, or Obelisk ended under it: wsd goes to the background as it would
 * have when it resigned. */
static void overlay_left(void) {
  if (!g_under_overlay || covered_by_overlay()) return;
  g_under_overlay = NO;
  if (NSApp.active) return;
  adjust_levels(NO);
  tell_deactivated();
}

/* Quit (Cmd-Q, the Dock) asks the game to close its windows, as the close button does, instead of ending the server
 * under a running game (which then lost its windows and input but kept running); whoever started the game ends the
 * server after it. Without any window, Quit ends the server. */
@interface WsdAppDelegate : NSObject <NSApplicationDelegate>
@end
@implementation WsdAppDelegate
- (NSApplicationTerminateReply)applicationShouldTerminate:(NSApplication *)app {
  NSUInteger asked = 0;
  for (WsdClient *c in g_clients)
    for (WsdWindow *w in c.windows.allValues) {
      struct wsd_window m = {w.windowId};
      [w sendEvent:WSD_EV_CLOSE payload:&m len:sizeof(m) extra:nil];
      asked++;
    }
  if (!asked) return NSTerminateNow;
  /* The Mac waits for the game to close during a logout, restart or shutdown (Wine's Mac driver answers
   * NSTerminateLater the same way): cancelling stopped the logout as long as a game ran. The answer comes once the
   * last client is gone, or a refusal after SESSION_END_WAIT if the game is still there (it may be asking the player
   * something). */
  if (session_ending()) {
    if (!g_terminate_pending) {
      g_terminate_pending = YES;
      dispatch_after(dispatch_time(DISPATCH_TIME_NOW, SESSION_END_WAIT), dispatch_get_main_queue(), ^{
        if (!g_terminate_pending) return;
        g_terminate_pending = NO;
        LOG("the game is still there, the logout, restart or shutdown is refused");
        [NSApp replyToApplicationShouldTerminate:NO];
      });
    }
    LOG("logout, restart or shutdown: asked %lu windows to close", (unsigned long)asked);
    return NSTerminateLater;
  }
  LOG("quit requested: asked %lu windows to close", (unsigned long)asked);
  return NSTerminateCancel;
}
/* The windows above the menu bar (fullscreen, and those in front of one) come down as wsd resigns, before the other
 * app's windows come to the front (Wine's Mac driver also does it in -applicationWillResignActive:), and go back up
 * once wsd is active again. They stay up under Obelisk's game overlay (see OVERLAY_NOTIFICATION). */
- (void)applicationWillResignActive:(NSNotification *)n {
  g_under_overlay = covered_by_overlay();
  adjust_levels(NO);
}
/* The game goes to the background as it does on Windows: its client puts the desktop in the foreground, as Wine's Mac
 * driver does on the same notification (APP_DEACTIVATED, macdrv_app_deactivated), and the game gets WM_ACTIVATEAPP
 * (it may pause, mute or minimize itself). Wine kept the game in the foreground until then, whatever app the user
 * was in. On request, wineobelisk.drv may keep a fullscreen game in the foreground instead; its window is no longer key
 * all the same, so the game does not take the user's pointer (see WSD_RELATIVE_MOUSE). Under Obelisk's game overlay
 * the client is not told at all. */
- (void)applicationDidResignActive:(NSNotification *)n {
  if (!g_under_overlay) tell_deactivated();
}
- (BOOL)applicationShouldHandleReopen:(NSApplication *)app hasVisibleWindows:(BOOL)flag {
  unminimize_if_none_visible();
  return YES;
}
- (void)applicationDidBecomeActive:(NSNotification *)n {
  g_under_overlay = NO;
  if (g_ever_active) unminimize_if_none_visible();
  g_ever_active = YES;
  WsdWindow *w = g_focus_wanted;
  g_focus_wanted = nil;
  if (w.shown && !((WsdNSWindow *)w.window).noActivate) [w orderInFront:YES];
  adjust_levels(YES);
  sync_clipboard_if_changed(NO);
  reassert_cursor_hide();
}
@end

/* The application menu: the bundle's name (Obelisk starts wsd from a bundle named after the game), Hide and Quit. */
static void make_menu(void) {
  NSString *name = NSBundle.mainBundle.infoDictionary[@"CFBundleName"] ?: NSProcessInfo.processInfo.processName;
  BOOL fr = [NSLocale.preferredLanguages.firstObject hasPrefix:@"fr"];
  NSMenu *bar = [NSMenu new], *menu = [[NSMenu alloc] initWithTitle:name];
  NSMenuItem *item = [NSMenuItem new];
  [menu addItemWithTitle:[(fr ? @"Masquer " : @"Hide ") stringByAppendingString:name] action:@selector(hide:)
           keyEquivalent:@"h"];
  [menu addItem:NSMenuItem.separatorItem];
  [menu addItemWithTitle:[(fr ? @"Quitter " : @"Quit ") stringByAppendingString:name] action:@selector(terminate:)
           keyEquivalent:@"q"];
  item.submenu = menu;
  [bar addItem:item];

  NSMenu *winMenu = [[NSMenu alloc] initWithTitle:fr ? @"Fenêtre" : @"Window"];
  NSMenuItem *winItem = [NSMenuItem new];
  [winMenu addItemWithTitle:fr ? @"Réduire" : @"Minimize" action:@selector(performMiniaturize:) keyEquivalent:@""];
  [winMenu addItemWithTitle:fr ? @"Réduire/agrandir" : @"Zoom" action:@selector(performZoom:) keyEquivalent:@""];
  [winMenu addItem:NSMenuItem.separatorItem];
  NSMenuItem *fsItem = [winMenu addItemWithTitle:fr ? @"Activer le mode plein écran" : @"Enter Full Screen"
                                          action:@selector(toggleFullScreen:)
                                   keyEquivalent:@"f"];
  fsItem.keyEquivalentModifierMask = NSEventModifierFlagControl | NSEventModifierFlagCommand;
  [winMenu addItem:NSMenuItem.separatorItem];
  NSString *title = fr ? @"Méthode de saisie" : @"Input Method";
  NSMenu *input = [[NSMenu alloc] initWithTitle:title];
  [input addItemWithTitle:fr ? @"Automatique" : @"Automatic" action:@selector(chooseInputMode:)
            keyEquivalent:@""].tag = InputAutomatic;
  [input addItemWithTitle:fr ? @"Quand la souris est libre" : @"When Mouse Is Unlocked"
                   action:@selector(chooseInputMode:) keyEquivalent:@""].tag = InputUnlocked;
  [input addItemWithTitle:fr ? @"Désactivée" : @"Off" action:@selector(chooseInputMode:)
            keyEquivalent:@""].tag = InputRawKeys;
  [winMenu addItemWithTitle:title action:nil keyEquivalent:@""].submenu = input;
  winItem.submenu = winMenu;
  [bar addItem:winItem];
  NSApp.windowsMenu = winMenu;

  NSApp.mainMenu = bar;
}

static int make_listener(const char *dir, char *path_out, size_t path_cap) {
  if (mkdir(dir, 0700) && errno != EEXIST) { LOG("mkdir %s: %s", dir, strerror(errno)); return -1; }
  struct stat st;
  if (lstat(dir, &st) || !S_ISDIR(st.st_mode) || st.st_uid != getuid() || (st.st_mode & 0077)) {
    LOG("refusing %s: must be a directory owned by uid %d with mode 0700", dir, getuid());
    return -1;
  }
  struct sockaddr_un sa = {.sun_family = AF_UNIX};
  int n = snprintf(sa.sun_path, sizeof(sa.sun_path), "%s/wsd.sock", dir);
  if (n < 0 || (size_t)n >= sizeof(sa.sun_path)) { LOG("socket path too long (limit %zu)", sizeof(sa.sun_path) - 1); return -1; }
  unlink(sa.sun_path);
  int s = socket(AF_UNIX, SOCK_STREAM, 0);
  if (s < 0 || bind(s, (struct sockaddr *)&sa, sizeof(sa)) || chmod(sa.sun_path, 0600) || listen(s, 8)) {
    LOG("listen %s: %s", sa.sun_path, strerror(errno));
    return -1;
  }
  fcntl(s, F_SETFL, O_NONBLOCK);
  snprintf(path_out, path_cap, "%s", sa.sun_path);
  return s;
}

static void accept_one(int ls) {
  int fd = accept(ls, NULL, NULL);
  if (fd < 0) return;
  uid_t uid; gid_t gid;
  pid_t pid = -1;
  socklen_t pl = sizeof(pid);
  getsockopt(fd, SOL_LOCAL, LOCAL_PEERPID, &pid, &pl);
  if (getpeereid(fd, &uid, &gid) || uid != getuid()) {
    LOG("rejecting peer pid %d uid %d (server uid %d)", pid, (int)uid, (int)getuid());
    close(fd);
    return;
  }
  int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
  fcntl(fd, F_SETFL, O_NONBLOCK);
  WsdClient *c = [WsdClient new];
  c.fd = fd; c.pid = pid;
  c.inbuf = [NSMutableData data]; c.outbuf = [NSMutableData data];
  c.fdQueue = [NSMutableArray array];
  c.windows = [NSMutableDictionary dictionary]; c.buffers = [NSMutableDictionary dictionary];
  c.audio = [NSMutableDictionary dictionary];
  c.cameras = [NSMutableDictionary dictionary];
  c.cursors = [NSMutableDictionary dictionary];
  c.events = [NSMutableDictionary dictionary];
  c.readSrc = dispatch_source_create(DISPATCH_SOURCE_TYPE_READ, fd, 0, dispatch_get_main_queue());
  __weak WsdClient *wc = c;
  dispatch_source_set_event_handler(c.readSrc, ^{ [wc readable]; });
  dispatch_resume(c.readSrc);
  [g_clients addObject:c];
  LOG("client pid %d uid %d accepted", pid, (int)uid);
}

/* --render-percent N: a whole number kept between 1 and 100; anything not made of digits only is ignored (100). */
static int parse_render_percent(const char *arg) {
  char *end = NULL;
  long v = strtol(arg, &end, 10);
  if (*arg < '0' || *arg > '9' || *end) {
    LOG("--render-percent \"%s\" is not an integer, ignored", arg);
    return 100;
  }
  return (int)MIN(MAX(v, 1L), 100L);
}

/* --frame-rate N: 0 for uncapped, or 1..240 Hz; invalid values are ignored (-1). */
static int parse_frame_rate(const char *arg) {
  char *end = NULL;
  long v = strtol(arg, &end, 10);
  if (*arg < '0' || *arg > '9' || *end) {
    LOG("--frame-rate \"%s\" is not an integer, ignored", arg);
    return -1;
  }
  return (int)MIN(MAX(v, 0L), 240L);
}

/* --metalfx-output-cap F: >= 0.0 output scale cap (0 = full layer size); invalid values are ignored (0). */
static double parse_metalfx_output_cap(const char *arg, double fallback) {
  if (!arg || !*arg) return fallback;
  char *end = NULL;
  double v = strtod(arg, &end);
  if (end == arg || *end || !isfinite(v) || v < 0.0 || v > 8.0) {
    LOG("--metalfx-output-cap / WSD_METALFX_OUTPUT_SCALE \"%s\" is invalid, ignored", arg);
    return fallback;
  }
  return v;
}

int main(int argc, char **argv) {
  @autoreleasepool {
    const char *dir = NULL, *render_percent = NULL, *frame_rate = NULL, *metalfx_output_cap = NULL;
    int spatial_cli = -1, framegen_cli = -1, voice_cli = -1, headless_cli = -1, lowlat_cli = -1;
    for (int i = 1; i < argc; i++) {
      if (!strcmp(argv[i], "--dir") && i + 1 < argc) dir = argv[++i];
      else if (!strcmp(argv[i], "--exit-on-disconnect")) g_exit_on_disconnect = YES;
      else if (!strcmp(argv[i], "--metalfx-spatial")) spatial_cli = 1;
      else if (!strcmp(argv[i], "--no-metalfx-spatial")) spatial_cli = 0;
      else if (!strcmp(argv[i], "--metalfx-output-cap"))
        metalfx_output_cap = i + 1 < argc && strncmp(argv[i + 1], "--", 2) ? argv[++i] : "(no value)";
      else if (!strncmp(argv[i], "--metalfx-output-cap=", 21))
        metalfx_output_cap = argv[i] + 21;
      else if (!strcmp(argv[i], "--metalfx-framegen")) framegen_cli = 1;
      else if (!strcmp(argv[i], "--no-metalfx-framegen")) framegen_cli = 0;
      else if (!strcmp(argv[i], "--voice-processing")) voice_cli = 1;
      else if (!strcmp(argv[i], "--no-voice-processing")) voice_cli = 0;
      else if (!strcmp(argv[i], "--headless")) headless_cli = 1;
      else if (!strcmp(argv[i], "--no-headless")) headless_cli = 0;
      else if (!strcmp(argv[i], "--low-latency")) lowlat_cli = 1;
      else if (!strcmp(argv[i], "--no-low-latency")) lowlat_cli = 0;
      else if (!strcmp(argv[i], "--frame-rate"))
        frame_rate = i + 1 < argc && strncmp(argv[i + 1], "--", 2) ? argv[++i] : "(no value)";
      else if (!strcmp(argv[i], "--render-percent")) /* a following option is not its value */
        render_percent = i + 1 < argc && strncmp(argv[i + 1], "--", 2) ? argv[++i] : "(no value)";
    }
    if (!dir) {
      fprintf(stderr, "usage: wsd --dir <private-dir> [--exit-on-disconnect] [--render-percent N] [--frame-rate N] [--low-latency] [--metalfx-spatial] [--metalfx-output-cap F] [--metalfx-framegen] [--voice-processing] [--headless]\n");
      return 2;
    }
    setvbuf(stderr, NULL, _IOLBF, 0);
    g_log_queue = dispatch_queue_create("wsd.log", dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_UTILITY, 0));
    const char *perf_log_env = getenv("WSD_PERF_LOG");
    if (perf_log_env && *perf_log_env && strcmp(perf_log_env, "0") != 0) g_perf_log = YES;
    if (render_percent) g_render_percent = parse_render_percent(render_percent);
    if (frame_rate) g_frame_rate_cap = parse_frame_rate(frame_rate);
    const char *lowlat_env = getenv("WSD_LOW_LATENCY");
    if (lowlat_env && *lowlat_env) g_low_latency = strcmp(lowlat_env, "0") != 0;
    if (lowlat_cli >= 0) g_low_latency = lowlat_cli != 0;
    const char *imm_env = getenv("WSD_IMMEDIATE_PRESENT");
    if (imm_env && !strcmp(imm_env, "0")) {
      g_immediate_present = NO;
      g_immediate_present_env_off = YES;
    }
    if (g_frame_rate_cap > 0 &&
        g_frame_rate_cap < (int)lround((double)primary_screen_metrics().maximumFramesPerSecond)) {
      g_immediate_present = NO;
    }
    const char *pres_imm_env = getenv("WSD_PRESENT_IMMEDIATE");
    if (pres_imm_env && *pres_imm_env) g_present_immediate_env = strcmp(pres_imm_env, "0") != 0;
    const char *dsync_env = getenv("WSD_DISPLAY_SYNC");
    if (dsync_env && !strcmp(dsync_env, "0")) g_display_sync_disabled = YES;
    const char *fg_force_env = getenv("WSD_METALFX_FRAMEGEN_FORCE");
    if (fg_force_env && *fg_force_env && strcmp(fg_force_env, "0") != 0)
      g_frame_gen_mode = WsdFrameGenModeForce;
    const char *fg_mode_env = getenv("WSD_FRAMEGEN_MODE");
    if (fg_mode_env && *fg_mode_env) {
      if (!strcasecmp(fg_mode_env, "force")) g_frame_gen_mode = WsdFrameGenModeForce;
      else if (!strcasecmp(fg_mode_env, "off")) g_frame_gen_mode = WsdFrameGenModeOff;
      else if (!strcasecmp(fg_mode_env, "adaptive")) g_frame_gen_mode = WsdFrameGenModeAdaptive;
      else LOG("WSD_FRAMEGEN_MODE \"%s\" is invalid, using default", fg_mode_env);
    }
    g_frame_gen_force = (g_frame_gen_mode == WsdFrameGenModeForce);
    const char *output_scale_env = getenv("WSD_METALFX_OUTPUT_SCALE");
    if (output_scale_env && *output_scale_env)
      g_metalfx_output_scale = parse_metalfx_output_cap(output_scale_env, g_metalfx_output_scale);
    if (metalfx_output_cap)
      g_metalfx_output_scale = parse_metalfx_output_cap(metalfx_output_cap, g_metalfx_output_scale);
    NSUserDefaults *preferences = NSUserDefaults.standardUserDefaults;
    double preferredFraction = [preferences doubleForKey:@"WsdRenderFraction"];
    g_render_fraction = !render_percent && isfinite(preferredFraction) &&
                        preferredFraction > 0.0 && preferredFraction <= 1.0
                        ? preferredFraction : g_render_percent / 100.0;
    const char *probe_env = getenv("WSD_LATENCY_PROBE");
    g_probe_enabled = probe_env && strcmp(probe_env, "1") == 0;

    BOOL want_headless = NO;
    const char *headless_env = getenv("WSD_HEADLESS");
    if (headless_env && *headless_env) want_headless = strcmp(headless_env, "0") != 0;
    if (headless_cli >= 0) want_headless = headless_cli != 0;
    if (want_headless) {
      g_headless = YES;
      LOG("headless mode enabled (no macOS window, %ux%u virtual display, zero-cost frame release)",
          kHeadlessWidth, kHeadlessHeight);
    }

    if (!g_headless) {
      g_dev = MTLCreateSystemDefaultDevice();
      BOOL want_spatial = [preferences boolForKey:@"WsdMetalFXSpatial"];
      const char *spatial_env = getenv("WSD_METALFX_SPATIAL");
      if (spatial_env && *spatial_env) want_spatial = strcmp(spatial_env, "0") != 0;
      if (spatial_cli >= 0) want_spatial = spatial_cli != 0;
      if (want_spatial) {
        g_spatial_upscale = g_dev && [MTLFXSpatialScalerDescriptor supportsDevice:g_dev];
        LOG("MetalFX Spatial %s", g_spatial_upscale ? "enabled for upscaled presentation" : "unsupported; using linear presentation");
        if (g_spatial_upscale && g_metalfx_output_scale > 0.0) {
          LOG("MetalFX Spatial output scale cap: %.2fx", g_metalfx_output_scale);
        }
      }
      BOOL want_framegen = [preferences boolForKey:@"WsdMetalFXFrameGen"];
      const char *framegen_env = getenv("WSD_METALFX_FRAMEGEN");
      if (framegen_cli < 0 && (!framegen_env || !*framegen_env) && g_low_latency && !g_frame_gen_force)
        want_framegen = NO;
      if (framegen_env && *framegen_env) want_framegen = strcmp(framegen_env, "0") != 0;
      if (framegen_cli >= 0) want_framegen = framegen_cli != 0;
      if (g_low_latency && !g_frame_gen_force && framegen_cli != 1) want_framegen = NO;
      if (fg_mode_env && !strcasecmp(fg_mode_env, "force") && framegen_cli != 0 &&
          (!framegen_env || strcmp(framegen_env, "0") != 0))
        want_framegen = YES;
      if (g_frame_gen_mode == WsdFrameGenModeOff) want_framegen = NO;
      if (want_framegen) {
        if (@available(macOS 26.0, *)) {
          g_frame_gen = g_dev && [MTLFXFrameInterpolatorDescriptor supportsDevice:g_dev];
        }
        const char *modeName = g_frame_gen_mode == WsdFrameGenModeForce ? "force" : "adaptive";
        LOG("MetalFX FrameGen %s (mode=%s)",
            g_frame_gen ? "enabled (2x color-only optical flow)" : "unsupported on this OS/GPU",
            modeName);
      }
      /* Keep 3 drawables (maxInFlightDrawables == 2) by default: with 2 drawables,
       * maxInFlightDrawables drops to 1 and macOS CoreAnimation's ~2-refresh presentation
       * pipeline halves 120 Hz displays to 60 FPS and starves MetalFX FrameGen's held real frame. */
      g_overlay_max_drawables = 3;
      const char *maxd_env = getenv("WSD_MAX_DRAWABLES");
      if (maxd_env && *maxd_env) {
        int md = atoi(maxd_env);
        if (md == 2 || md == 3) {
          if (md < 3 && g_frame_gen) {
            LOG("ignoring WSD_MAX_DRAWABLES=%d because MetalFX FrameGen requires 3 drawables", md);
          } else {
            g_overlay_max_drawables = (NSUInteger)md;
          }
        }
      }
    }
    BOOL want_voice = [preferences boolForKey:@"WsdVoiceProcessing"];
    const char *voice_env = getenv("WSD_VOICE_PROCESSING");
    if (voice_env && *voice_env) want_voice = strcmp(voice_env, "0") != 0;
    if (voice_cli >= 0) want_voice = voice_cli != 0;
    if (want_voice) {
      g_voice_processing = YES;
      LOG("VoiceProcessingIO enabled (echo cancellation + Voice Isolation mic mode)");
    }
    if (!g_headless && g_render_fraction != g_render_percent / 100.0)
      LOG("per-application guest render fraction %.6f", g_render_fraction);
    g_audio_queue = dispatch_queue_create("wsd.audio", DISPATCH_QUEUE_SERIAL);
    g_audio_input_queue = dispatch_queue_create(
        "wsd.audio.input", dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_UTILITY, 0));
    /* as urgent as the game's own sound: its turns are a few loads and stores */
    g_audio_clock_queue = dispatch_queue_create(
        "wsd.audio.clock", dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INTERACTIVE, 0));
    g_camera_queue = dispatch_queue_create(
        "wsd.camera", dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INITIATED, 0));
    g_audio_run = [NSMutableArray array];
    if (!g_headless) {
      g_queue = [g_dev newCommandQueue];
      NSError *err = nil;
      id<MTLLibrary> lib = [g_dev newLibraryWithSource:kShader options:nil error:&err];
      MTLRenderPipelineDescriptor *pd = [MTLRenderPipelineDescriptor new];
      pd.vertexFunction = [lib newFunctionWithName:@"vmain"];
      pd.fragmentFunction = [lib newFunctionWithName:@"fmain"];
      pd.colorAttachments[0].pixelFormat = MTLPixelFormatBGRA8Unorm;
      g_pipe = lib ? [g_dev newRenderPipelineStateWithDescriptor:pd error:&err] : nil;
      if (!g_pipe) { LOG("Metal setup failed: %s", err.localizedDescription.UTF8String); return 1; }
    }

    static char path[128];
    int ls = make_listener(dir, path, sizeof(path));
    if (ls < 0) return 1;
    g_clients = [NSMutableSet set];

    /* Termination (timeout wrapper sends SIGALRM): restore pointer state, then exit. */
    static dispatch_source_t sigsrc[4];
    int sigs[4] = {SIGTERM, SIGINT, SIGALRM, SIGHUP};
    for (int i = 0; i < 4; i++) {
      signal(sigs[i], SIG_IGN);
      sigsrc[i] = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, (uintptr_t)sigs[i], 0, dispatch_get_main_queue());
      int sn = sigs[i];
      dispatch_source_set_event_handler(sigsrc[i], ^{
        /* Stopped while the game still has windows, as by a Force Quit of the game's app (wsd): the game would run on
         * unseen and its launcher would wait for it. The launcher, wsd's parent, ends it as Obelisk's Stop does.
         * SIGALRM, the test wrapper's timeout, leaves it alone. */
        NSUInteger windows = 0;
        for (WsdClient *c in g_clients) windows += c.windows.count;
        pid_t parent = getppid();
        if (windows && sn != SIGALRM && parent > 1) {
          LOG("signal %d with %lu window(s) open: asking the launcher (pid %d) to end the game", sn,
              (unsigned long)windows, (int)parent);
          kill(parent, SIGTERM);
        }
        LOG("signal %d, restoring input state and exiting", sn);
        restore_input_state();
        unlink(path);
        exit(0);
      });
      dispatch_resume(sigsrc[i]);
    }
    atexit(restore_input_state);
    /* a Quit from the Dock or the app menu ends the process through -terminate: say so in the log */
    [[NSNotificationCenter defaultCenter] addObserverForName:NSApplicationWillTerminateNotification object:nil
                                                       queue:nil usingBlock:^(NSNotification *note) {
      LOG("application quit requested (Dock or menu), restoring input state");
      restore_input_state();
    }];

    notify_register_dispatch(OVERLAY_NOTIFICATION, &g_overlay_token, dispatch_get_main_queue(), ^(int token) {
      overlay_left();
    });
    [NSWorkspace.sharedWorkspace.notificationCenter addObserverForName:NSWorkspaceDidTerminateApplicationNotification
                                                                object:nil queue:NSOperationQueue.mainQueue
                                                            usingBlock:^(NSNotification *note) {
      overlay_left();
    }];

    /* windows on the Space just shown may have kept a level of when wsd was active (adjust_levels) */
    [NSWorkspace.sharedWorkspace.notificationCenter addObserverForName:NSWorkspaceActiveSpaceDidChangeNotification
                                                                object:nil queue:NSOperationQueue.mainQueue
                                                            usingBlock:^(NSNotification *note) {
      adjust_levels(NSApp.active);
    }];

    [NSApplication sharedApplication];
    [NSNotificationCenter.defaultCenter addObserverForName:NSTextInputContextKeyboardSelectionDidChangeNotification
        object:nil queue:NSOperationQueue.mainQueue usingBlock:^(NSNotification *note) { g_ime_source = -1; }];
    const char *disable_ime = getenv("WSD_DISABLE_IME");
    g_ime_disabled = disable_ime && !strcmp(disable_ime, "1");
    [NSDistributedNotificationCenter.defaultCenter
        addObserverForName:(__bridge NSString *)kTISNotifySelectedKeyboardInputSourceChanged
                    object:nil queue:NSOperationQueue.mainQueue usingBlock:^(NSNotification *note) {
      g_ime_source = -1;
    }];
    static WsdAppDelegate *delegate;
    delegate = [WsdAppDelegate new];
    NSApp.delegate = delegate;
    [NSApp setActivationPolicy:g_headless ? NSApplicationActivationPolicyAccessory : NSApplicationActivationPolicyRegular];
    if (!g_headless) make_menu();
    [NSApp finishLaunching];
    /* App Nap would slow wsd down while its windows are covered and nothing plays, with the game waiting on it (its
     * frames, its input, a match being found meanwhile); Wine's Mac driver turns it off the same way
     * (-[WineApplicationController transformProcessToForeground:]). Idle system sleep stays allowed. */
    g_app_nap_off = [NSProcessInfo.processInfo beginActivityWithOptions:NSActivityUserInitiatedAllowingIdleSystemSleep
                                                                 reason:@"Running a Windows game"];
    CGDisplayRegisterReconfigurationCallback(display_reconfig_cb, NULL);
    [[NSNotificationCenter defaultCenter] addObserverForName:NSApplicationDidChangeScreenParametersNotification
                                                      object:nil queue:NSOperationQueue.mainQueue
                                                  usingBlock:^(NSNotification *note) {
      screens_changed();
    }];

    wsd_mach_init();
    static dispatch_source_t acc;
    acc = dispatch_source_create(DISPATCH_SOURCE_TYPE_READ, (uintptr_t)ls, 0, dispatch_get_main_queue());
    dispatch_source_set_event_handler(acc, ^{ accept_one(ls); });
    dispatch_resume(acc);

    /* every second, not per frame: windows holding the pointer without new frames give it back */
    static dispatch_source_t stall_timer;
    stall_timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
    dispatch_source_set_timer(stall_timer, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), NSEC_PER_SEC,
                              NSEC_PER_SEC / 20);
    dispatch_source_set_event_handler(stall_timer, ^{
      uint64_t now = now_ns();
      for (WsdClient *c in g_clients)
        for (WsdWindow *w in c.windows.allValues) [w checkStalled:now];
    });
    dispatch_resume(stall_timer);

    dispatch_source_t clip_timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, dispatch_get_main_queue());
    dispatch_source_set_timer(clip_timer, dispatch_time(DISPATCH_TIME_NOW, 2000 * NSEC_PER_MSEC),
                              2000 * NSEC_PER_MSEC, 200 * NSEC_PER_MSEC);
    dispatch_source_set_event_handler(clip_timer, ^{
      sync_clipboard_if_changed(NO);
    });
    dispatch_resume(clip_timer);

    struct WsdPrimaryScreenCache pm0 = primary_screen_metrics();
    LOG("listening on %s (pid %d, device %s, max %ld Hz)", path, getpid(),
        g_headless ? "headless" : (g_dev.name.UTF8String ?: "none"),
        (long)pm0.maximumFramesPerSecond);
    struct wsd_hello_reply shown = display_info();
    LOG("render percent: requested %s, applied %d; the screen's scale %.3f reaches the clients as %.3f (desktop %ux%u px)",
        render_percent ?: "none", g_render_percent, pm0.backingScaleFactor, backing_scale(nil),
        shown.display_width_px, shown.display_height_px);
    [NSApp run];
  }
  return 0;
}
