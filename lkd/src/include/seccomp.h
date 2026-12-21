/* seccomp.h: seccomp-BPF syscall filtering (SECCOMP_MODE_STRICT / FILTER, SECCOMP_RET_TRAP). */
#ifndef LKD_SECCOMP_H
#define LKD_SECCOMP_H

#include "lkd_internal.h"

/* Seccomp modes (include/uapi/linux/seccomp.h) */
#define LX_SECCOMP_MODE_DISABLED 0
#define LX_SECCOMP_MODE_STRICT   1
#define LX_SECCOMP_MODE_FILTER   2

/* seccomp(2) operations */
#define LX_SECCOMP_SET_MODE_STRICT  0u
#define LX_SECCOMP_SET_MODE_FILTER  1u
#define LX_SECCOMP_GET_ACTION_AVAIL 2u
#define LX_SECCOMP_GET_NOTIF_SIZES  3u

/* SECCOMP_SET_MODE_FILTER flags */
#define LX_SECCOMP_FILTER_FLAG_TSYNC              (1u << 0)
#define LX_SECCOMP_FILTER_FLAG_LOG                (1u << 1)
#define LX_SECCOMP_FILTER_FLAG_SPEC_ALLOW         (1u << 2)
#define LX_SECCOMP_FILTER_FLAG_NEW_LISTENER       (1u << 3)
#define LX_SECCOMP_FILTER_FLAG_TSYNC_ESRCH        (1u << 4)
#define LX_SECCOMP_FILTER_FLAG_WAIT_KILLABLE_RECV (1u << 5)

/* Return values (most severe to least severe in signed 32-bit comparison) */
#define LX_SECCOMP_RET_KILL_PROCESS 0x80000000u
#define LX_SECCOMP_RET_KILL_THREAD  0x00000000u
#define LX_SECCOMP_RET_KILL         LX_SECCOMP_RET_KILL_THREAD
#define LX_SECCOMP_RET_TRAP         0x00030000u
#define LX_SECCOMP_RET_ERRNO        0x00050000u
#define LX_SECCOMP_RET_USER_NOTIF   0x7fc00000u
#define LX_SECCOMP_RET_TRACE        0x7ff00000u
#define LX_SECCOMP_RET_LOG          0x7ffc0000u
#define LX_SECCOMP_RET_ALLOW        0x7fff0000u
#define LX_SECCOMP_RET_ACTION_FULL  0xffff0000u
#define LX_SECCOMP_RET_DATA         0x0000ffffu

struct lx_sock_filter {
    uint16_t code;
    uint8_t jt;
    uint8_t jf;
    uint32_t k;
};
_Static_assert(sizeof(struct lx_sock_filter) == 8, "struct sock_filter");

struct lx_sock_fprog {
    uint16_t len;
    uint16_t _pad[3];
    uint64_t filter;
};
_Static_assert(sizeof(struct lx_sock_fprog) == 16, "struct sock_fprog x86-64");

struct lx_seccomp_data {
    int32_t nr;
    uint32_t arch;
    uint64_t instruction_pointer;
    uint64_t args[6];
};
_Static_assert(sizeof(struct lx_seccomp_data) == 64, "struct seccomp_data");

struct lx_seccomp_notif_sizes {
    uint16_t seccomp_notif;
    uint16_t seccomp_notif_resp;
    uint16_t seccomp_data;
};

struct lkd_seccomp_filter {
    _Atomic uint32_t refcnt;
    struct lkd_seccomp_filter *prev;
    uint32_t total_insns;
    uint16_t len;
    uint16_t flags;
    struct lx_sock_filter insns[];
};

void lkd_seccomp_register(void);
int lkd_seccomp_check(lkd_task *t, const lkd_sysreq *in, int64_t *rax_out, lkd_disp *disp_out);
int64_t lkd_seccomp_prctl_get(lkd_task *t);
int64_t lkd_seccomp_prctl_set(lkd_task *t, uint64_t mode, uint64_t uargs);
void lkd_seccomp_copy(lkd_task *dst, const lkd_task *src);
void lkd_seccomp_release(lkd_task *t);

#endif /* LKD_SECCOMP_H */
