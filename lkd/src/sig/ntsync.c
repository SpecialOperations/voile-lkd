/* ntsync.c: /dev/ntsync (semaphores, mutexes, events and multi-object waits). Owner: sig.
 * Models drivers/misc/ntsync.c (Linux 6.14).
 *
 * Locking & Fast-Path Hierarchy:
 *   - Wait-all rwlock  (g_nt->wait_all_rwlock.wlock): exclusive write lock acquired only by
 *     wait_objs(..., all=1), multi-object/alert waits, wakeups when multi-waiters exist,
 *     and host-exit cleanup. Acquires all 64 bucket locks + meta_lock in order.
 *   - 64 cache-line-padded bucket spinlocks (g_nt->buckets[0..63]): guard per-object state
 *     and single-object waits/wakes on slot `s` (bucket = (s - 1) & 63).
 *   - Global metadata spinlock (g_nt->meta_lock): lowest rank; guards free list, inode hash,
 *     waiter table (active[]), devices, and nmulti_wait.
 *   - Lock-free / per-object atomic fast path: uncontended single-object EVENT_SET, EVENT_RESET,
 *     and WAIT_ANY(count == 1, alert == 0) on NT_EVENT when nwait == 0 and wait_all_rwlock is
 *     idle operate directly on o->ev_word via seq_cst CAS without touching any spinlock.
 *
 * All locks in struct nt_shm use sig_spin_lock (PID-based robust spinlocks) because ntsync.shm
 * is MAP_SHARED across forked host processes.
 */
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ntsync.h"
#include "sig_priv.h"

#define NT_OBJS 65536u
#define NT_HASH 131072u /* power of two >= 2 * NT_OBJS */
#define NT_WAITERS 2048u
#define NT_MAX_WAIT 64u
#define NT_WAIT_REALTIME 0x1u
#define NT_BUCKETS 64u

/* include/uapi/linux/ntsync.h: _IOW / _IOR / _IOWR('N', nr, type), asm-generic/ioctl.h encoding */
#define NT_IOC(dir, nr, size) (((uint32_t)(dir) << 30) | ((uint32_t)(size) << 16) | ((uint32_t)'N' << 8) | (uint32_t)(nr))
#define NT_W 1u
#define NT_R 2u
#define NTSYNC_IOC_CREATE_SEM   NT_IOC(NT_W, 0x80, 8)
#define NTSYNC_IOC_SEM_RELEASE  NT_IOC(NT_W | NT_R, 0x81, 4)
#define NTSYNC_IOC_WAIT_ANY     NT_IOC(NT_W | NT_R, 0x82, 40)
#define NTSYNC_IOC_WAIT_ALL     NT_IOC(NT_W | NT_R, 0x83, 40)
#define NTSYNC_IOC_CREATE_MUTEX NT_IOC(NT_W, 0x84, 8)
#define NTSYNC_IOC_MUTEX_UNLOCK NT_IOC(NT_W | NT_R, 0x85, 8)
#define NTSYNC_IOC_MUTEX_KILL   NT_IOC(NT_W, 0x86, 4)
#define NTSYNC_IOC_CREATE_EVENT NT_IOC(NT_W, 0x87, 8)
#define NTSYNC_IOC_EVENT_SET    NT_IOC(NT_R, 0x88, 4)
#define NTSYNC_IOC_EVENT_RESET  NT_IOC(NT_R, 0x89, 4)
#define NTSYNC_IOC_EVENT_PULSE  NT_IOC(NT_R, 0x8a, 4)
#define NTSYNC_IOC_SEM_READ     NT_IOC(NT_R, 0x8b, 8)
#define NTSYNC_IOC_MUTEX_READ   NT_IOC(NT_R, 0x8c, 8)
#define NTSYNC_IOC_EVENT_READ   NT_IOC(NT_R, 0x8d, 8)

struct nt_wait_args { uint64_t timeout, objs; uint32_t count, index, flags, owner, alert, pad; };
_Static_assert(sizeof(struct nt_wait_args) == 40, "struct ntsync_wait_args");

enum { NT_FREE = 0, NT_DEV, NT_SEM, NT_MUTEX, NT_EVENT };

/* Per-object lock-free event word bit layout (ABA-free with 32-bit generation):
 *   bits 32..63 : gen (nonzero while live)
 *   bit  0      : signaled
 *   bit  1      : manual reset
 *   bit  2      : is_event (1 iff NT_EVENT)
 *   bit  3      : slow_lock (set under bucket lock while slow path mutates/waits)
 *   bits 4..31  : nwait (queued waiters referencing this event)
 */
#define EV_SIGNALED    (1ull << 0)
#define EV_MANUAL      (1ull << 1)
#define EV_IS_EVENT    (1ull << 2)
#define EV_SLOW_LOCK   (1ull << 3)
#define EV_NWAIT_SHIFT 4u
#define EV_NWAIT_MASK  (0x0fffffffull << EV_NWAIT_SHIFT)
#define EV_GEN_SHIFT   32u

struct nt_obj {
    _Atomic uint64_t ev_word;      /* lock-free fast-path word for NT_EVENT */
    _Atomic uint32_t type, gen, dev; /* dev: slot of the object's device (1-based), 0 for a device */
    uint32_t refs;
    uint64_t ino;                  /* anchor identity */
    uint32_t a, b, c;              /* sem: count, max; mutex: owner, count, abandoned; event: manual, signaled */
    uint32_t nwait;                /* queued waits that name it (objects and alerts) */
    uint32_t next_free, _pad;
};

struct nt_waiter {
    uint32_t used, all, count, alert; /* alert: slot (1-based) or 0 */
    uint32_t owner, sleeper;          /* sleeper: shared sleeper index of futex.c */
    uint32_t done, index;             /* done: a waker acquired for it; index: its result */
    int32_t err, pid;                 /* err: 0 or -LX_EOWNERDEAD; pid: host pid of the waiting process */
    uint32_t obj[NT_MAX_WAIT];        /* slots (1-based) */
};

struct nt_hent { uint64_t ino; uint32_t slot, _pad; };

struct nt_bucket {
    _Alignas(64) _Atomic uint32_t lock;
    uint8_t pad[60];
};
_Static_assert(sizeof(struct nt_bucket) == 64, "nt_bucket cache line");

struct nt_rwlock {
    _Alignas(64) _Atomic uint32_t wlock;
    uint8_t pad[60];
};
_Static_assert(sizeof(struct nt_rwlock) == 64, "nt_rwlock cache line");

struct nt_shm {
    struct nt_rwlock wait_all_rwlock;
    struct nt_bucket buckets[NT_BUCKETS];
    _Alignas(64) _Atomic uint32_t meta_lock;
    _Atomic uint32_t nmulti_wait;
    uint32_t high, free_head, nactive, whint;
    uint32_t active[NT_WAITERS];      /* queued waiters (index + 1), oldest first */
    struct nt_hent hash[NT_HASH];
    struct nt_obj o[NT_OBJS];
    struct nt_waiter w[NT_WAITERS];
};

struct nt_file { uint32_t slot, gen; pid_t pid; int anchor; struct nt_file *prev, *next; };

static struct nt_shm *g_nt;
/* The descriptors of this host process, released at its exit (sig_ntsync_host_exit). */
static pthread_mutex_t g_files_lock = PTHREAD_MUTEX_INITIALIZER;
static struct nt_file *g_files;
static pthread_mutex_t g_map_lock = PTHREAD_MUTEX_INITIALIZER;
static const lkd_fd_ops g_dev_ops, g_obj_ops;

/* ---- the shared file ---------------------------------------------------------------------------- */

static struct nt_shm *nt_map(void)
{
    struct nt_shm *m = __atomic_load_n(&g_nt, __ATOMIC_ACQUIRE);
    if (m) return m;
    pthread_mutex_lock(&g_map_lock);
    if (!g_nt) {
        const char *d = lkd_famsvc_dir();
        char path[1024];
        if (d && snprintf(path, sizeof path, "%s/ntsync.shm", d) < (int)sizeof path) {
            int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0600);
            if (fd >= 0) {
                struct stat st;
                if (fstat(fd, &st) == 0 && (st.st_size >= (off_t)sizeof(struct nt_shm) ||
                                            ftruncate(fd, (off_t)sizeof(struct nt_shm)) == 0)) {
                    void *p = mmap(NULL, sizeof(struct nt_shm), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
                    if (p != MAP_FAILED) __atomic_store_n(&g_nt, (struct nt_shm *)p, __ATOMIC_RELEASE);
                }
                close(fd);
            }
        }
    }
    pthread_mutex_unlock(&g_map_lock);
    return g_nt;
}

int lkd_ntsync_available(void)
{
    const char *e = getenv("LKD_NTSYNC");
    if (e && !strcmp(e, "0")) return 0;
    return lkd_famsvc_dir() != NULL;
}

static inline uint32_t bucket_idx(uint32_t slot) { return (slot - 1u) & (NT_BUCKETS - 1u); }
static inline void bucket_lock(uint32_t slot) { sig_spin_lock(&g_nt->buckets[bucket_idx(slot)].lock); }
static inline void bucket_unlock(uint32_t slot) { sig_spin_unlock(&g_nt->buckets[bucket_idx(slot)].lock); }
static inline void meta_lock(void) { sig_spin_lock(&g_nt->meta_lock); }
static inline void meta_unlock(void) { sig_spin_unlock(&g_nt->meta_lock); }
static inline int wait_all_active(void)
{
    return atomic_load_explicit(&g_nt->wait_all_rwlock.wlock, memory_order_acquire) != 0;
}

static void wait_all_lock(void)
{
    sig_spin_lock(&g_nt->wait_all_rwlock.wlock);
    for (uint32_t i = 0; i < NT_BUCKETS; i++)
        sig_spin_lock(&g_nt->buckets[i].lock);
    meta_lock();
}

static void wait_all_unlock(void)
{
    meta_unlock();
    for (int i = (int)NT_BUCKETS - 1; i >= 0; i--)
        sig_spin_unlock(&g_nt->buckets[i].lock);
    sig_spin_unlock(&g_nt->wait_all_rwlock.wlock);
}

static struct nt_obj *obj(uint32_t slot) { return &g_nt->o[slot - 1]; }
static struct nt_waiter *waiter(uint32_t i) { return &g_nt->w[i - 1]; }

/* ---- event atomic word sync (bucket lock held) -------------------------------------------------- */

static inline uint64_t ev_pack(struct nt_obj *o)
{
    uint32_t gen = atomic_load_explicit(&o->gen, memory_order_relaxed);
    return ((uint64_t)gen << EV_GEN_SHIFT) | EV_IS_EVENT
           | (o->a ? EV_MANUAL : 0ull)
           | (o->b ? EV_SIGNALED : 0ull)
           | (((uint64_t)o->nwait << EV_NWAIT_SHIFT) & EV_NWAIT_MASK);
}

/* Enter slow section for `o`: stalls any concurrent lock-free CAS and pulls latest signaled state.
 * Returns 1 if EV_SLOW_LOCK was already held by an enclosing slow section (nested call), 0 otherwise. */
static inline int ev_slow_enter(struct nt_obj *o)
{
    if (!o || atomic_load_explicit(&o->type, memory_order_relaxed) != NT_EVENT) return 1;
    uint64_t prev = atomic_fetch_or_explicit(&o->ev_word, EV_SLOW_LOCK, memory_order_seq_cst);
    if (prev & EV_SLOW_LOCK) return 1;
    uint32_t gen = atomic_load_explicit(&o->gen, memory_order_relaxed);
    if ((prev & EV_IS_EVENT) && (uint32_t)(prev >> EV_GEN_SHIFT) == gen)
        o->b = (prev & EV_SIGNALED) ? 1u : 0u;
    return 0;
}

/* Publish slow-path event state and release EV_SLOW_LOCK so lock-free fast path may resume. */
static inline void ev_slow_exit(struct nt_obj *o)
{
    if (!o || atomic_load_explicit(&o->type, memory_order_relaxed) != NT_EVENT) return;
    atomic_store_explicit(&o->ev_word, ev_pack(o), memory_order_release);
}

/* ---- anchors and the inode hash (meta_lock held) ------------------------------------------------ */

static uint32_t hash_home(uint64_t ino) { return (uint32_t)((ino * 0x9e3779b97f4a7c15ull) >> 40) & (NT_HASH - 1); }

static void hash_put(uint64_t ino, uint32_t slot)
{
    for (uint32_t i = hash_home(ino);; i = (i + 1) & (NT_HASH - 1))
        if (!g_nt->hash[i].ino) { g_nt->hash[i].ino = ino; g_nt->hash[i].slot = slot; return; }
}

static uint32_t hash_get(uint64_t ino)
{
    for (uint32_t i = hash_home(ino);; i = (i + 1) & (NT_HASH - 1)) {
        if (!g_nt->hash[i].ino) return 0;
        if (g_nt->hash[i].ino == ino) return g_nt->hash[i].slot;
    }
}

/* Removes the entry of slot under ino, unless a newer slot took the inode (slot_retire). Linear probing deletion
 * without tombstones: shift back the entries whose home lies before the hole. */
static void hash_del(uint64_t ino, uint32_t slot)
{
    uint32_t i = hash_home(ino);
    while (g_nt->hash[i].ino && (g_nt->hash[i].ino != ino || g_nt->hash[i].slot != slot)) i = (i + 1) & (NT_HASH - 1);
    if (!g_nt->hash[i].ino) return;
    for (uint32_t j = i;;) {
        j = (j + 1) & (NT_HASH - 1);
        if (!g_nt->hash[j].ino) break;
        uint32_t k = hash_home(g_nt->hash[j].ino);
        if (((j - k) & (NT_HASH - 1)) >= ((j - i) & (NT_HASH - 1))) { g_nt->hash[i] = g_nt->hash[j]; i = j; }
    }
    g_nt->hash[i].ino = 0;
    g_nt->hash[i].slot = 0;
}

/* A new anchor: the read end of a pipe whose write end is closed. */
static int anchor_new(uint64_t *ino)
{
    int p[2];
    if (pipe(p) < 0) return (int)LKD_HOST_ERR();
    close(p[1]);
    fcntl(p[0], F_SETFD, FD_CLOEXEC);
    struct stat st;
    if (fstat(p[0], &st) < 0 || !st.st_ino) { close(p[0]); return -LX_ENFILE; }
    *ino = st.st_ino;
    return p[0];
}

/* ---- slots (buckets[slot] + meta_lock held, or meta_lock alone for NT_DEV) ----------------------- */

/* Caller holds meta_lock; also holds buckets[s] whenever s may be a non-device object. */
static void slot_put_locked(uint32_t s)
{
    struct nt_obj *o = obj(s);
    if (atomic_load_explicit(&o->type, memory_order_relaxed) == NT_FREE || !o->refs || --o->refs) return;
    hash_del(o->ino, s);
    uint32_t dev = atomic_load_explicit(&o->dev, memory_order_relaxed);
    atomic_store_explicit(&o->ev_word, 0, memory_order_seq_cst);
    atomic_store_explicit(&o->type, NT_FREE, memory_order_release);
    o->next_free = g_nt->free_head;
    g_nt->free_head = s;
    /* NT_DEV has no waiters or ev_word and is modified only under meta_lock. */
    if (dev && dev != s) slot_put_locked(dev);
}

/* Retire stale slot holding an old pipe inode now reused for a new anchor.
 * Caller holds buckets[s] + meta_lock. */
static void slot_retire_locked(uint64_t ino, uint32_t s)
{
    struct nt_obj *o = obj(s);
    hash_del(ino, s);
    if (atomic_load_explicit(&o->type, memory_order_relaxed) == NT_DEV || o->refs <= o->nwait)
        return; /* a device goes with its objects */
    o->refs = o->nwait + 1;
    slot_put_locked(s);
}

/* Reserve a free slot with type == NT_FREE; retire any colliding old inode first. */
static uint32_t slot_reserve(uint64_t ino)
{
    for (;;) {
        meta_lock();
        uint32_t old_s = hash_get(ino);
        if (old_s && atomic_load_explicit(&obj(old_s)->type, memory_order_relaxed) != NT_DEV) {
            uint32_t old_gen = atomic_load_explicit(&obj(old_s)->gen, memory_order_relaxed);
            meta_unlock();
            bucket_lock(old_s);
            meta_lock();
            if (hash_get(ino) == old_s &&
                atomic_load_explicit(&obj(old_s)->gen, memory_order_relaxed) == old_gen &&
                atomic_load_explicit(&obj(old_s)->type, memory_order_relaxed) != NT_DEV)
                slot_retire_locked(ino, old_s);
            meta_unlock();
            bucket_unlock(old_s);
            continue;
        }
        if (old_s && atomic_load_explicit(&obj(old_s)->type, memory_order_relaxed) == NT_DEV)
            hash_del(ino, old_s);
        uint32_t s = g_nt->free_head;
        if (s) g_nt->free_head = obj(s)->next_free;
        else if (g_nt->high < NT_OBJS) s = ++g_nt->high;
        else { meta_unlock(); return 0; }
        meta_unlock();

        bucket_lock(s);
        struct nt_obj *o = obj(s);
        uint32_t gen = atomic_load_explicit(&o->gen, memory_order_relaxed) + 1u;
        if (!gen) gen = 1u;
        atomic_store_explicit(&o->ev_word, 0, memory_order_release);
        atomic_store_explicit(&o->type, NT_FREE, memory_order_release);
        atomic_store_explicit(&o->gen, gen, memory_order_release);
        atomic_store_explicit(&o->dev, 0, memory_order_relaxed);
        o->refs = 0;
        o->ino = 0;
        o->a = o->b = o->c = 0;
        o->nwait = 0;
        o->next_free = 0;
        o->_pad = 0;
        bucket_unlock(s);
        return s;
    }
}

/* The live object of slot/gen with the expected type (NT_DEV, an object type, or 0 for any object). */
static struct nt_obj *live(uint32_t s, uint32_t gen, uint32_t type)
{
    if (!s || s > NT_OBJS) return NULL;
    struct nt_obj *o = obj(s);
    uint32_t t = atomic_load_explicit(&o->type, memory_order_acquire);
    uint32_t g = atomic_load_explicit(&o->gen, memory_order_acquire);
    if (t == NT_FREE || g != gen) return NULL;
    if (type ? t != type : t == NT_DEV) return NULL;
    return o;
}

/* ---- signaled state and acquisition (locked, ev_slow_enter done for NT_EVENT) ------------------- */

static int is_signaled(struct nt_obj *o, uint32_t owner)
{
    switch (atomic_load_explicit(&o->type, memory_order_relaxed)) {
    case NT_SEM: return o->a > 0;
    case NT_MUTEX: return (!o->a || o->a == owner) && o->b < UINT32_MAX;
    case NT_EVENT: return o->b != 0;
    }
    return 0;
}

static void acquire(struct nt_obj *o, uint32_t owner, int32_t *err)
{
    switch (atomic_load_explicit(&o->type, memory_order_relaxed)) {
    case NT_SEM: o->a--; break;
    case NT_MUTEX:
        if (o->c) { *err = -LX_EOWNERDEAD; o->c = 0; }
        o->a = owner;
        o->b++;
        break;
    case NT_EVENT:
        if (!o->a) o->b = 0;
        break;
    }
}

/* ---- waiters (meta_lock + relevant bucket locks held) ------------------------------------------- */

static uint32_t waiter_alloc_locked(void)
{
    for (uint32_t k = 0; k < NT_WAITERS; k++) {
        uint32_t i = (g_nt->whint + k) % NT_WAITERS;
        if (!g_nt->w[i].used) {
            memset(&g_nt->w[i], 0, sizeof g_nt->w[i]);
            g_nt->w[i].used = 1;
            g_nt->whint = (i + 1) % NT_WAITERS;
            g_nt->active[g_nt->nactive++] = i + 1;
            return i + 1;
        }
    }
    return 0;
}

static int waiter_is_multi(const struct nt_waiter *w)
{
    return w->all || w->count > 1 || w->alert != 0;
}

/* Caller holds meta_lock AND every bucket lock for w->obj[0..w->count-1] and w->alert.
 * Calls ev_slow_exit on touched NT_EVENTs when update_ev is nonzero. */
static void waiter_free_locked(uint32_t wi, int update_ev)
{
    struct nt_waiter *w = waiter(wi);
    if (waiter_is_multi(w))
        atomic_fetch_sub_explicit(&g_nt->nmulti_wait, 1, memory_order_release);
    for (uint32_t i = 0; i < w->count; i++) {
        struct nt_obj *o = obj(w->obj[i]);
        int was = update_ev ? ev_slow_enter(o) : 1;
        o->nwait--;
        uint32_t t = atomic_load_explicit(&o->type, memory_order_relaxed);
        slot_put_locked(w->obj[i]);
        if (update_ev && !was && t == NT_EVENT &&
            atomic_load_explicit(&o->type, memory_order_relaxed) == NT_EVENT)
            ev_slow_exit(o);
    }
    if (w->alert) {
        struct nt_obj *ao = obj(w->alert);
        int was = update_ev ? ev_slow_enter(ao) : 1;
        ao->nwait--;
        uint32_t t = atomic_load_explicit(&ao->type, memory_order_relaxed);
        slot_put_locked(w->alert);
        if (update_ev && !was && t == NT_EVENT &&
            atomic_load_explicit(&ao->type, memory_order_relaxed) == NT_EVENT)
            ev_slow_exit(ao);
    }
    for (uint32_t k = 0; k < g_nt->nactive; k++)
        if (g_nt->active[k] == wi) {
            memmove(&g_nt->active[k], &g_nt->active[k + 1], (g_nt->nactive - k - 1) * sizeof g_nt->active[0]);
            g_nt->nactive--;
            break;
        }
    w->used = 0;
}

/* A waiter about to be handed objects: still alive? A dead one is dropped (its sleeper is gone with it). */
static int waiter_alive(uint32_t wi)
{
    struct nt_waiter *w = waiter(wi);
    if (w->pid == (int32_t)getpid() || kill((pid_t)w->pid, 0) == 0 || errno != ESRCH) return 1;
    waiter_free_locked(wi, 1);
    return 0;
}

static void finish(struct nt_waiter *w, uint32_t index, int32_t err)
{
    w->done = 1;
    w->index = index;
    w->err = err;
    sig_shared_sleeper_wake(w->sleeper);
}

static int names(const struct nt_waiter *w, uint32_t s)
{
    for (uint32_t i = 0; i < w->count; i++)
        if (w->obj[i] == s) return (int)i;
    return -1;
}

/* try_wake_all: every object signaled for the owner, then all are acquired at once (wait_all_lock held). */
static int try_wake_all(uint32_t wi)
{
    if (!waiter_alive(wi)) return 1;
    struct nt_waiter *w = waiter(wi);
    int was[NT_MAX_WAIT];
    uint32_t n_entered = 0;
    for (uint32_t i = 0; i < w->count; i++) {
        struct nt_obj *oi = obj(w->obj[i]);
        was[i] = ev_slow_enter(oi);
        n_entered = i + 1;
        if (!is_signaled(oi, w->owner)) {
            for (uint32_t j = 0; j < n_entered; j++)
                if (!was[j]) ev_slow_exit(obj(w->obj[j]));
            return 0;
        }
    }
    int32_t err = 0;
    for (uint32_t i = 0; i < w->count; i++) {
        struct nt_obj *oi = obj(w->obj[i]);
        acquire(oi, w->owner, &err);
        if (!was[i]) ev_slow_exit(oi);
    }
    finish(w, 0, err);
    return 1;
}

/* Wake WAIT_ANY / single-object waiters naming `s`. Caller holds buckets[s] + meta_lock (and if any
 * multi-object waiters exist, caller holds full wait_all_lock). */
static void wake_obj_locked(uint32_t s, int have_wait_all)
{
    struct nt_obj *o = obj(s);
    if (!o->nwait) return;
    if (have_wait_all) {
    again_all:
        for (uint32_t k = 0; k < g_nt->nactive; k++) {
            uint32_t wi = g_nt->active[k];
            struct nt_waiter *w = waiter(wi);
            if (w->done) continue;
            if (!w->all && !waiter_is_multi(w)) continue;
            if (!w->all || names(w, s) < 0) {
                if (!waiter_alive(wi)) goto again_all;
                continue;
            }
            uint32_t before = g_nt->nactive;
            try_wake_all(wi);
            if (g_nt->nactive != before) goto again_all;
        }
    }
again_any:
    for (uint32_t k = 0; k < g_nt->nactive && o->nwait; k++) {
        uint32_t wi = g_nt->active[k];
        struct nt_waiter *w = waiter(wi);
        if (w->done) continue;
        int pos = w->all ? -1 : names(w, s);
        if (pos < 0 && w->alert == s) pos = (int)w->count;
        if (pos < 0 || !is_signaled(o, w->owner)) continue;
        if (waiter_is_multi(w) && !have_wait_all) continue;
        if (!waiter_alive(wi)) goto again_any;
        int32_t err = 0;
        acquire(o, w->owner, &err);
        finish(w, (uint32_t)pos, err);
    }
}

/* A wait that can be satisfied now (no waiter queued yet): 1 with index and err, else 0. */
static int try_now(int all, const uint32_t *s, uint32_t count, uint32_t alert, uint32_t owner, uint32_t *index,
                   int32_t *err)
{
    if (all) {
        int ok = count > 0;
        for (uint32_t i = 0; ok && i < count; i++) ok = is_signaled(obj(s[i]), owner);
        if (ok) {
            for (uint32_t i = 0; i < count; i++) acquire(obj(s[i]), owner, err);
            *index = 0;
            return 1;
        }
    } else {
        for (uint32_t i = 0; i < count; i++)
            if (is_signaled(obj(s[i]), owner)) { acquire(obj(s[i]), owner, err); *index = i; return 1; }
    }
    if (alert && is_signaled(obj(alert), owner)) { acquire(obj(alert), owner, err); *index = count; return 1; }
    return 0;
}

/* ---- guest descriptors -------------------------------------------------------------------------- */

static lkd_fdobj *file_new(uint32_t slot, uint32_t gen, uint64_t ino, int anchor, int dev)
{
    struct nt_file *f = malloc(sizeof *f);
    if (!f) return NULL;
    f->slot = slot;
    f->gen = gen;
    f->pid = getpid();
    f->anchor = anchor;
    lkd_fdobj *o = lkd_fdobj_new(LKD_FD_DEV, dev ? &g_dev_ops : &g_obj_ops, -1, LX_O_RDWR, f);
    if (!o) { free(f); return NULL; }
    pthread_mutex_lock(&g_files_lock);
    f->prev = NULL;
    f->next = g_files;
    if (g_files) g_files->prev = f;
    g_files = f;
    pthread_mutex_unlock(&g_files_lock);
    o->ino = ino;
    return o;
}

/* Slot and generation behind guest fd `fd` when it is an ntsync object (not a device). */
static int fd_object(lkd_task *t, int fd, uint32_t *slot, uint32_t *gen)
{
    lkd_fdobj *o = lkd_fd_get(t, fd, NULL);
    if (!o) return -LX_EINVAL;
    int r = -LX_EINVAL;
    if (o->ops == &g_obj_ops) {
        struct nt_file *f = o->priv;
        *slot = f->slot;
        *gen = f->gen;
        r = 0;
    }
    lkd_fdobj_put(o);
    return r;
}

static void nt_release(lkd_fdobj *o)
{
    struct nt_file *f = o->priv;
    if (!f) return;
    /* Out of the list and out of the slot under the list's lock: the process's exit, which another thread may run
     * meanwhile (sig_ntsync_host_exit), then releases the slot there or leaves it to here, never neither. */
    pthread_mutex_lock(&g_files_lock);
    if (f->prev) f->prev->next = f->next;
    else if (g_files == f) g_files = f->next;
    if (f->next) f->next->prev = f->prev;
    if (f->pid == getpid() && nt_map()) {
        if (o->ops == &g_dev_ops) {
            meta_lock();
            if (f->slot && f->slot <= NT_OBJS &&
                atomic_load_explicit(&obj(f->slot)->gen, memory_order_relaxed) == f->gen)
                slot_put_locked(f->slot);
            meta_unlock();
        } else if (f->slot && f->slot <= NT_OBJS) {
            bucket_lock(f->slot);
            meta_lock();
            if (atomic_load_explicit(&obj(f->slot)->gen, memory_order_relaxed) == f->gen)
                slot_put_locked(f->slot);
            meta_unlock();
            bucket_unlock(f->slot);
        }
    }
    pthread_mutex_unlock(&g_files_lock);
    close(f->anchor);
    free(f);
    o->priv = NULL;
}

static int nt_describe(lkd_fdobj *o, char *buf, size_t cap)
{
    int n = snprintf(buf, cap, "%s", o->ops == &g_dev_ops ? "/dev/ntsync" : "anon_inode:ntsync");
    return n < 0 ? -LX_EINVAL : ((size_t)n >= cap ? (int)cap : n);
}

static int nt_fstat(lkd_task *t, lkd_fdobj *o, struct lx_stat *out)
{
    (void)t;
    memset(out, 0, sizeof *out);
    out->st_ino = o->ino;
    out->st_nlink = 1;
    out->st_blksize = 4096;
    if (o->ops == &g_dev_ops) {
        out->st_mode = LX_S_IFCHR | 0666;
        out->st_rdev = (10u << 8) | 126u; /* misc major 10 */
    } else {
        out->st_mode = 0600; /* anon inode: no file type bits */
    }
    return 0;
}

/* ---- device ioctls ------------------------------------------------------------------------------ */

static int64_t create(lkd_task *t, struct nt_file *dev, uint32_t type, uint32_t a, uint32_t b, uint32_t c)
{
    uint64_t ino;
    int anchor = anchor_new(&ino);
    if (anchor < 0) return anchor;
    uint32_t s = slot_reserve(ino);
    if (!s) { close(anchor); return -LX_ENOMEM; }
    bucket_lock(s);
    meta_lock();
    if (!live(dev->slot, dev->gen, NT_DEV)) {
        struct nt_obj *o = obj(s);
        o->next_free = g_nt->free_head;
        g_nt->free_head = s;
        meta_unlock();
        bucket_unlock(s);
        close(anchor);
        return -LX_EINVAL;
    }
    struct nt_obj *o = obj(s);
    o->refs = 1;
    o->ino = ino;
    atomic_store_explicit(&o->dev, dev->slot, memory_order_relaxed);
    obj(dev->slot)->refs++;
    o->a = a;
    o->b = b;
    o->c = c;
    if (type == NT_EVENT)
        atomic_store_explicit(&o->ev_word, ev_pack(o), memory_order_release);
    hash_put(ino, s);
    uint32_t gen = atomic_load_explicit(&o->gen, memory_order_relaxed);
    atomic_store_explicit(&o->type, type, memory_order_release);
    meta_unlock();
    bucket_unlock(s);
    lkd_fdobj *f = file_new(s, gen, ino, anchor, 0);
    if (!f) {
        bucket_lock(s);
        meta_lock();
        if (atomic_load_explicit(&obj(s)->gen, memory_order_relaxed) == gen) slot_put_locked(s);
        meta_unlock();
        bucket_unlock(s);
        close(anchor);
        return -LX_ENOMEM;
    }
    int fd = lkd_fd_alloc(t, f, 0, 1); /* O_CLOEXEC, as anon_inode_getfd in ntsync_*_create */
    lkd_fdobj_put(f);
    return fd;
}

/* Lock-free fast path for single-object WAIT_ANY on an uncontended NT_EVENT (nwait == 0). */
static int try_fast_wait_event(uint32_t s, uint32_t gen, uint32_t dev_slot, uint32_t dev_gen)
{
    if (wait_all_active()) return 0;
    if (!s || s > NT_OBJS || !dev_slot || dev_slot > NT_OBJS) return 0;
    struct nt_obj *d = obj(dev_slot);
    if (atomic_load_explicit(&d->type, memory_order_acquire) != NT_DEV ||
        atomic_load_explicit(&d->gen, memory_order_acquire) != dev_gen)
        return 0;
    struct nt_obj *o = obj(s);
    for (int tries = 0; tries < 8; tries++) {
        uint64_t cur = atomic_load_explicit(&o->ev_word, memory_order_acquire);
        if ((uint32_t)(cur >> EV_GEN_SHIFT) != gen || !(cur & EV_IS_EVENT)) return 0;
        if (cur & (EV_SLOW_LOCK | EV_NWAIT_MASK)) return 0;
        if (!(cur & EV_SIGNALED)) return 0;
        if (atomic_load_explicit(&o->dev, memory_order_relaxed) != dev_slot) return 0;
        if (cur & EV_MANUAL) {
            atomic_thread_fence(memory_order_seq_cst);
            if (!wait_all_active() && atomic_load_explicit(&o->ev_word, memory_order_acquire) == cur)
                return 1;
            continue;
        }
        uint64_t next = cur & ~EV_SIGNALED;
        if (atomic_compare_exchange_strong_explicit(&o->ev_word, &cur, next,
                                                    memory_order_seq_cst, memory_order_acquire))
            return 1;
    }
    return 0;
}

static int64_t wait_objs(lkd_task *t, struct nt_file *dev, uint64_t arg, int all)
{
    struct nt_wait_args a;
    if (lkd_user_read(arg, &a, sizeof a) < 0) return -LX_EFAULT;
    if (a.count > NT_MAX_WAIT || a.pad || (a.flags & ~NT_WAIT_REALTIME)) return -LX_EINVAL;
    uint32_t fds[NT_MAX_WAIT], s[NT_MAX_WAIT], gen[NT_MAX_WAIT], alert = 0, agen = 0;
    if (a.count && lkd_user_read(a.objs, fds, a.count * sizeof fds[0]) < 0) return -LX_EFAULT;
    for (uint32_t i = 0; i < a.count; i++)
        if (fd_object(t, (int)fds[i], &s[i], &gen[i]) < 0) return -LX_EINVAL;
    if (a.alert && fd_object(t, (int)a.alert, &alert, &agen) < 0) return -LX_EINVAL;

    if (!all && a.count == 1 && !a.alert && try_fast_wait_event(s[0], gen[0], dev->slot, dev->gen)) {
        uint32_t index = 0;
        if (lkd_user_write(arg + offsetof(struct nt_wait_args, index), &index, sizeof index) < 0) return -LX_EFAULT;
        return 0;
    }

    int64_t deadline = -1;
    if (a.timeout != UINT64_MAX) {
        int64_t now = lkd_guest_clock_ns((a.flags & NT_WAIT_REALTIME) ? LX_CLOCK_REALTIME : LX_CLOCK_MONOTONIC);
        int64_t left = a.timeout > (uint64_t)INT64_MAX ? INT64_MAX : (int64_t)a.timeout - now;
        if (left < 0) left = 0;
        deadline = left > INT64_MAX / 2 ? -1 : lkd_host_mono_ns() + left;
    }

    struct fx_sleeper *sl = sig_shared_sleeper_get(t);
    if (!sl) return -LX_ENOMEM;

    const int single_obj = (!all && a.count == 1 && !a.alert);
    uint32_t index = 0;
    int32_t err = 0;

    if (single_obj) {
        uint32_t slot = s[0];
        bucket_lock(slot);
        int64_t ret = 0;
        struct nt_obj *o = live(slot, gen[0], 0);
        if (!o || atomic_load_explicit(&o->dev, memory_order_relaxed) != dev->slot ||
            !live(dev->slot, dev->gen, NT_DEV))
            ret = -LX_EINVAL;
        if (ret) { bucket_unlock(slot); sig_shared_sleeper_put(sl); return ret; }
        ev_slow_enter(o);
        if (try_now(0, s, 1, 0, a.owner, &index, &err)) {
            ev_slow_exit(o);
            bucket_unlock(slot);
            sig_shared_sleeper_put(sl);
            if (lkd_user_write(arg + offsetof(struct nt_wait_args, index), &index, sizeof index) < 0) return -LX_EFAULT;
            return err;
        }
        if (deadline >= 0 && lkd_host_mono_ns() >= deadline) {
            ev_slow_exit(o);
            bucket_unlock(slot);
            sig_shared_sleeper_put(sl);
            return -LX_ETIMEDOUT;
        }
        meta_lock();
        uint32_t wi = waiter_alloc_locked();
        if (!wi) {
            meta_unlock();
            ev_slow_exit(o);
            bucket_unlock(slot);
            sig_shared_sleeper_put(sl);
            return -LX_ENOMEM;
        }
        struct nt_waiter *w = waiter(wi);
        w->all = 0;
        w->count = 1;
        w->alert = 0;
        w->owner = a.owner;
        w->pid = (int32_t)getpid();
        w->sleeper = sig_shared_sleeper_index(sl);
        w->obj[0] = slot;
        o->nwait++;
        o->refs++;
        meta_unlock();
        ev_slow_exit(o);
        bucket_unlock(slot);

        int r = sig_shared_sleep(t, sl, deadline);

        bucket_lock(slot);
        ev_slow_enter(obj(slot));
        meta_lock();
        int done = w->done;
        if (done) { index = w->index; err = w->err; }
        waiter_free_locked(wi, 0);
        if (atomic_load_explicit(&obj(slot)->type, memory_order_relaxed) == NT_EVENT)
            ev_slow_exit(obj(slot));
        meta_unlock();
        bucket_unlock(slot);
        sig_shared_sleeper_put(sl);
        if (!done) return r < 0 ? -LX_ERESTARTSYS : -LX_ETIMEDOUT;
        if (lkd_user_write(arg + offsetof(struct nt_wait_args, index), &index, sizeof index) < 0) return -LX_EFAULT;
        return err;
    }

    /* Multi-object WAIT_ANY, alert wait, or WAIT_ALL: acquire global wait_all_lock. */
    wait_all_lock();
    int64_t ret = 0;
    for (uint32_t i = 0; i < a.count && !ret; i++) {
        struct nt_obj *o = live(s[i], gen[i], 0);
        if (!o || atomic_load_explicit(&o->dev, memory_order_relaxed) != dev->slot) ret = -LX_EINVAL;
        for (uint32_t j = 0; all && !ret && j < i; j++)
            if (s[j] == s[i]) ret = -LX_EINVAL; /* WAIT_ALL names each object once */
    }
    if (!ret && alert) {
        struct nt_obj *ao = live(alert, agen, NT_EVENT);
        if (!ao || atomic_load_explicit(&ao->dev, memory_order_relaxed) != dev->slot) ret = -LX_EINVAL;
    }
    if (!live(dev->slot, dev->gen, NT_DEV)) ret = -LX_EINVAL;
    if (ret) { wait_all_unlock(); sig_shared_sleeper_put(sl); return ret; }

    int was[NT_MAX_WAIT];
    for (uint32_t i = 0; i < a.count; i++) was[i] = ev_slow_enter(obj(s[i]));
    int awas = alert ? ev_slow_enter(obj(alert)) : 1;

    if (try_now(all, s, a.count, alert, a.owner, &index, &err)) {
        for (uint32_t i = 0; i < a.count; i++) if (!was[i]) ev_slow_exit(obj(s[i]));
        if (alert && !awas) ev_slow_exit(obj(alert));
        wait_all_unlock();
        sig_shared_sleeper_put(sl);
        if (lkd_user_write(arg + offsetof(struct nt_wait_args, index), &index, sizeof index) < 0) return -LX_EFAULT;
        return err;
    }
    if (deadline >= 0 && lkd_host_mono_ns() >= deadline) {
        for (uint32_t i = 0; i < a.count; i++) if (!was[i]) ev_slow_exit(obj(s[i]));
        if (alert && !awas) ev_slow_exit(obj(alert));
        wait_all_unlock();
        sig_shared_sleeper_put(sl);
        return -LX_ETIMEDOUT;
    }
    uint32_t wi = waiter_alloc_locked();
    if (!wi) {
        for (uint32_t i = 0; i < a.count; i++) if (!was[i]) ev_slow_exit(obj(s[i]));
        if (alert && !awas) ev_slow_exit(obj(alert));
        wait_all_unlock();
        sig_shared_sleeper_put(sl);
        return -LX_ENOMEM;
    }
    struct nt_waiter *w = waiter(wi);
    w->all = (uint32_t)all;
    w->count = a.count;
    w->alert = alert;
    w->owner = a.owner;
    w->pid = (int32_t)getpid();
    w->sleeper = sig_shared_sleeper_index(sl);
    if (waiter_is_multi(w))
        atomic_fetch_add_explicit(&g_nt->nmulti_wait, 1, memory_order_release);
    for (uint32_t i = 0; i < a.count; i++) {
        w->obj[i] = s[i];
        obj(s[i])->nwait++;
        obj(s[i])->refs++;
    }
    if (alert) {
        obj(alert)->nwait++;
        obj(alert)->refs++;
    }
    for (uint32_t i = 0; i < a.count; i++)
        if (!was[i]) ev_slow_exit(obj(s[i]));
    if (alert && !awas) ev_slow_exit(obj(alert));
    wait_all_unlock();

    int r = sig_shared_sleep(t, sl, deadline);

    wait_all_lock();
    int done = w->done;
    if (done) { index = w->index; err = w->err; }
    waiter_free_locked(wi, 1);
    wait_all_unlock();
    sig_shared_sleeper_put(sl);
    if (!done) return r < 0 ? -LX_ERESTARTSYS : -LX_ETIMEDOUT;
    if (lkd_user_write(arg + offsetof(struct nt_wait_args, index), &index, sizeof index) < 0) return -LX_EFAULT;
    return err;
}

static int64_t dev_ioctl(lkd_task *t, lkd_fdobj *fo, uint32_t cmd, uint64_t arg)
{
    struct nt_file *dev = fo->priv;
    uint32_t v[2];
    switch (cmd) {
    case NTSYNC_IOC_CREATE_SEM:
        if (lkd_user_read(arg, v, 8) < 0) return -LX_EFAULT;
        if (v[0] > v[1]) return -LX_EINVAL;
        return create(t, dev, NT_SEM, v[0], v[1], 0);
    case NTSYNC_IOC_CREATE_MUTEX:
        if (lkd_user_read(arg, v, 8) < 0) return -LX_EFAULT;
        if (!v[0] != !v[1]) return -LX_EINVAL;
        return create(t, dev, NT_MUTEX, v[0], v[1], 0);
    case NTSYNC_IOC_CREATE_EVENT:
        if (lkd_user_read(arg, v, 8) < 0) return -LX_EFAULT;
        return create(t, dev, NT_EVENT, !!v[0], !!v[1], 0);
    case NTSYNC_IOC_WAIT_ANY: return wait_objs(t, dev, arg, 0);
    case NTSYNC_IOC_WAIT_ALL: return wait_objs(t, dev, arg, 1);
    }
    return -LX_ENOTTY;
}

/* ---- object ioctls ------------------------------------------------------------------------------ */

static int try_fast_event_set_reset(struct nt_file *f, int set, uint32_t *prev_out)
{
    if (wait_all_active()) return 0;
    if (!f->slot || f->slot > NT_OBJS) return 0;
    struct nt_obj *o = obj(f->slot);
    for (int tries = 0; tries < 8; tries++) {
        uint64_t cur = atomic_load_explicit(&o->ev_word, memory_order_acquire);
        if ((uint32_t)(cur >> EV_GEN_SHIFT) != f->gen || !(cur & EV_IS_EVENT)) return 0;
        if (cur & (EV_SLOW_LOCK | EV_NWAIT_MASK)) return 0;
        uint32_t was = (cur & EV_SIGNALED) ? 1u : 0u;
        if ((uint32_t)(set != 0) == was) {
            atomic_thread_fence(memory_order_seq_cst);
            if (!wait_all_active() && atomic_load_explicit(&o->ev_word, memory_order_acquire) == cur) {
                *prev_out = was;
                return 1;
            }
            continue;
        }
        uint64_t next = set ? (cur | EV_SIGNALED) : (cur & ~EV_SIGNALED);
        if (atomic_compare_exchange_strong_explicit(&o->ev_word, &cur, next,
                                                    memory_order_seq_cst, memory_order_acquire)) {
            *prev_out = was;
            return 1;
        }
    }
    return 0;
}

static int64_t obj_ioctl(lkd_task *t, lkd_fdobj *fo, uint32_t cmd, uint64_t arg)
{
    (void)t;
    struct nt_file *f = fo->priv;
    uint32_t type = 0, v[2] = { 0, 0 }, out[2];
    int nout = 0;
    switch (cmd) {
    case NTSYNC_IOC_SEM_RELEASE: case NTSYNC_IOC_SEM_READ: type = NT_SEM; break;
    case NTSYNC_IOC_MUTEX_UNLOCK: case NTSYNC_IOC_MUTEX_KILL: case NTSYNC_IOC_MUTEX_READ: type = NT_MUTEX; break;
    case NTSYNC_IOC_EVENT_SET: case NTSYNC_IOC_EVENT_RESET: case NTSYNC_IOC_EVENT_PULSE:
    case NTSYNC_IOC_EVENT_READ: type = NT_EVENT; break;
    default: return -LX_ENOTTY;
    }

    if (cmd == NTSYNC_IOC_EVENT_SET || cmd == NTSYNC_IOC_EVENT_RESET) {
        uint32_t prev = 0;
        if (try_fast_event_set_reset(f, cmd == NTSYNC_IOC_EVENT_SET, &prev)) {
            if (lkd_user_write(arg, &prev, 4) < 0) return -LX_EFAULT;
            return 0;
        }
    }

    if (cmd == NTSYNC_IOC_SEM_RELEASE || cmd == NTSYNC_IOC_MUTEX_KILL) {
        if (lkd_user_read(arg, v, 4) < 0) return -LX_EFAULT;
    } else if (cmd == NTSYNC_IOC_MUTEX_UNLOCK) {
        if (lkd_user_read(arg, v, 8) < 0) return -LX_EFAULT;
    }
    if ((cmd == NTSYNC_IOC_MUTEX_UNLOCK || cmd == NTSYNC_IOC_MUTEX_KILL) && !v[0]) return -LX_EINVAL; /* owner 0 */

    int have_wait_all = 0;
    bucket_lock(f->slot);
    struct nt_obj *o = live(f->slot, f->gen, type);
    if (!o) { bucket_unlock(f->slot); return -LX_EINVAL; }
    int may_wake = (cmd == NTSYNC_IOC_SEM_RELEASE || cmd == NTSYNC_IOC_MUTEX_UNLOCK ||
                    cmd == NTSYNC_IOC_MUTEX_KILL || cmd == NTSYNC_IOC_EVENT_SET ||
                    cmd == NTSYNC_IOC_EVENT_PULSE);
    if (may_wake && o->nwait > 0 && atomic_load_explicit(&g_nt->nmulti_wait, memory_order_acquire) > 0) {
        bucket_unlock(f->slot);
        wait_all_lock();
        have_wait_all = 1;
        o = live(f->slot, f->gen, type);
        if (!o) { wait_all_unlock(); return -LX_EINVAL; }
    }

    ev_slow_enter(o);
    int64_t ret = 0;
    switch (cmd) {
    case NTSYNC_IOC_SEM_RELEASE:
        if (v[0] > o->b - o->a) { ret = -LX_EOVERFLOW; break; }
        out[0] = o->a;
        nout = 1;
        o->a += v[0];
        if (o->nwait) {
            if (!have_wait_all) meta_lock();
            wake_obj_locked(f->slot, have_wait_all);
            if (!have_wait_all) meta_unlock();
        }
        break;
    case NTSYNC_IOC_MUTEX_UNLOCK:
        if (o->a != v[0]) { ret = -LX_EPERM; break; }
        out[0] = v[0];
        out[1] = o->b;
        nout = 2;
        if (!--o->b) o->a = 0;
        if (o->nwait) {
            if (!have_wait_all) meta_lock();
            wake_obj_locked(f->slot, have_wait_all);
            if (!have_wait_all) meta_unlock();
        }
        break;
    case NTSYNC_IOC_MUTEX_KILL:
        if (o->a != v[0]) { ret = -LX_EPERM; break; }
        o->c = 1;
        o->a = 0;
        o->b = 0;
        if (o->nwait) {
            if (!have_wait_all) meta_lock();
            wake_obj_locked(f->slot, have_wait_all);
            if (!have_wait_all) meta_unlock();
        }
        break;
    case NTSYNC_IOC_EVENT_SET:
    case NTSYNC_IOC_EVENT_RESET:
    case NTSYNC_IOC_EVENT_PULSE:
        out[0] = o->b;
        nout = 1;
        o->b = cmd != NTSYNC_IOC_EVENT_RESET;
        if (o->b && o->nwait) {
            if (!have_wait_all) meta_lock();
            wake_obj_locked(f->slot, have_wait_all);
            if (!have_wait_all) meta_unlock();
        }
        if (cmd == NTSYNC_IOC_EVENT_PULSE) o->b = 0;
        break;
    case NTSYNC_IOC_SEM_READ: out[0] = o->a; out[1] = o->b; nout = 2; break;
    case NTSYNC_IOC_MUTEX_READ:
        out[0] = o->a;
        out[1] = o->b;
        nout = 2;
        if (o->c) ret = -LX_EOWNERDEAD; /* the values are copied out all the same */
        break;
    case NTSYNC_IOC_EVENT_READ: out[0] = o->a; out[1] = o->b; nout = 2; break;
    }
    ev_slow_exit(o);
    if (have_wait_all) wait_all_unlock();
    else bucket_unlock(f->slot);
    if (nout && (ret == 0 || ret == -LX_EOWNERDEAD) && lkd_user_write(arg, out, (size_t)nout * 4) < 0) return -LX_EFAULT;
    return ret;
}

static const lkd_fd_ops g_dev_ops = {
    .name = "ntsync", .ioctl = dev_ioctl, .fstat = nt_fstat, .describe = nt_describe, .release = nt_release,
};
static const lkd_fd_ops g_obj_ops = {
    .name = "ntsync-object", .ioctl = obj_ioctl, .fstat = nt_fstat, .describe = nt_describe, .release = nt_release,
};

/* ---- open, SCM_RIGHTS --------------------------------------------------------------------------- */

int lkd_ntsync_open_device(lkd_task *t, uint32_t lx_flags, lkd_fdobj **out)
{
    (void)t;
    if (!lkd_ntsync_available() || !nt_map()) return -LX_ENODEV;
    uint64_t ino;
    int anchor = anchor_new(&ino);
    if (anchor < 0) return anchor;
    uint32_t s = slot_reserve(ino);
    if (!s) { close(anchor); return -LX_ENOMEM; }
    meta_lock();
    struct nt_obj *o = obj(s);
    o->refs = 1;
    o->ino = ino;
    hash_put(ino, s);
    uint32_t gen = atomic_load_explicit(&o->gen, memory_order_relaxed);
    atomic_store_explicit(&o->type, NT_DEV, memory_order_release);
    meta_unlock();
    lkd_fdobj *o_fd = file_new(s, gen, ino, anchor, 1);
    if (!o_fd) {
        meta_lock();
        if (atomic_load_explicit(&obj(s)->gen, memory_order_relaxed) == gen) slot_put_locked(s);
        meta_unlock();
        close(anchor);
        return -LX_ENOMEM;
    }
    atomic_store(&o_fd->status_flags, (lx_flags & (LX_O_ACCMODE | LX_O_NONBLOCK)) | LX_O_LARGEFILE);
    o_fd->gpath = strdup("/dev/ntsync");
    *out = o_fd;
    return 0;
}

int lkd_ntsync_export(lkd_fdobj *o, int *hfds, int cap)
{
    if (o->ops != &g_dev_ops && o->ops != &g_obj_ops) return 0;
    if (cap < 1) return -LX_ETOOMANYREFS;
    struct nt_file *f = o->priv;
    hfds[0] = fcntl(f->anchor, F_DUPFD_CLOEXEC, 0);
    return hfds[0] < 0 ? (int)LKD_HOST_ERR() : 1;
}

int lkd_ntsync_import(int host_fd, lkd_fdobj **out)
{
    struct stat st;
    if (fstat(host_fd, &st) < 0 || !S_ISFIFO(st.st_mode) || !st.st_ino || !nt_map()) return 0;
    struct pollfd p = { .fd = host_fd, .events = POLLIN, .revents = 0 };
    int avail = 0;
    if (poll(&p, 1, 0) != 1 || !(p.revents & POLLHUP) || ioctl(host_fd, FIONREAD, &avail) < 0 || avail) return 0;
    meta_lock();
    uint32_t s = hash_get(st.st_ino);
    if (!s || atomic_load_explicit(&obj(s)->type, memory_order_relaxed) == NT_FREE) { meta_unlock(); return 0; }
    int is_dev = (atomic_load_explicit(&obj(s)->type, memory_order_relaxed) == NT_DEV);
    uint32_t gen = atomic_load_explicit(&obj(s)->gen, memory_order_relaxed);
    if (is_dev) {
        obj(s)->refs++;
        meta_unlock();
    } else {
        meta_unlock();
        bucket_lock(s);
        meta_lock();
        uint32_t cur_t = atomic_load_explicit(&obj(s)->type, memory_order_relaxed);
        if (hash_get(st.st_ino) != s ||
            atomic_load_explicit(&obj(s)->gen, memory_order_relaxed) != gen ||
            cur_t == NT_FREE || cur_t == NT_DEV) {
            meta_unlock();
            bucket_unlock(s);
            return 0;
        }
        obj(s)->refs++;
        meta_unlock();
        bucket_unlock(s);
    }
    fcntl(host_fd, F_SETFD, FD_CLOEXEC);
    lkd_fdobj *f = file_new(s, gen, st.st_ino, host_fd, is_dev);
    if (!f) {
        if (is_dev) {
            meta_lock();
            if (atomic_load_explicit(&obj(s)->gen, memory_order_relaxed) == gen) slot_put_locked(s);
            meta_unlock();
        } else {
            bucket_lock(s);
            meta_lock();
            if (atomic_load_explicit(&obj(s)->gen, memory_order_relaxed) == gen) slot_put_locked(s);
            meta_unlock();
            bucket_unlock(s);
        }
        return 0;
    }
    if (is_dev) f->gpath = strdup("/dev/ntsync");
    *out = f;
    return 1;
}

/* ---- process life ------------------------------------------------------------------------------- */

/* The last guest process of this host process exits: release the slots its descriptors still hold (the host
 * kernel will close the anchors). */
void sig_ntsync_host_exit(void)
{
    if (!g_nt) return;
    pid_t me = getpid();
    pthread_mutex_lock(&g_files_lock);
    wait_all_lock();
    for (struct nt_file *f = g_files; f; f = f->next) {
        if (f->pid != me) continue;
        if (f->slot && f->slot <= NT_OBJS &&
            atomic_load_explicit(&obj(f->slot)->gen, memory_order_relaxed) == f->gen)
            slot_put_locked(f->slot);
        f->pid = 0;
    }
    wait_all_unlock();
    pthread_mutex_unlock(&g_files_lock);
}

/* In a fork child: the list lock may have been held by a thread that does not exist here. */
void sig_ntsync_fork_child(void) { pthread_mutex_init(&g_files_lock, NULL); }
