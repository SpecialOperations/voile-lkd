/* seccomp.c: user-space seccomp-BPF filter validation, execution, and SECCOMP_RET_TRAP delivery.
 * Models kernel/seccomp.c + net/core/filter.c (Linux v6.12). */
#include <stdlib.h>
#include <string.h>

#include "seccomp.h"
#include "sig.h"
#include "task.h"

#define SECCOMP_MAX_INSNS_PER_PATH 32768u
#define BPF_MAXINSNS 4096u
#define BPF_MEMWORDS 16u

/* Classic BPF instruction encodings (<linux/bpf_common.h>, <linux/filter.h>). */
#define BPF_CLASS(c) ((c) & 0x07u)
#define BPF_LD       0x00u
#define BPF_LDX      0x01u
#define BPF_ST       0x02u
#define BPF_STX      0x03u
#define BPF_ALU      0x04u
#define BPF_JMP      0x05u
#define BPF_RET      0x06u
#define BPF_MISC     0x07u

#define BPF_SIZE(c)  ((c) & 0x18u)
#define BPF_W        0x00u
#define BPF_H        0x08u
#define BPF_B        0x10u

#define BPF_MODE(c)  ((c) & 0xe0u)
#define BPF_IMM      0x00u
#define BPF_ABS      0x20u
#define BPF_IND      0x40u
#define BPF_MEM      0x60u
#define BPF_LEN      0x80u
#define BPF_MSH      0xa0u

#define BPF_OP(c)    ((c) & 0xf0u)
#define BPF_ADD      0x00u
#define BPF_SUB      0x10u
#define BPF_MUL      0x20u
#define BPF_DIV      0x30u
#define BPF_OR       0x40u
#define BPF_AND      0x50u
#define BPF_LSH      0x60u
#define BPF_RSH      0x70u
#define BPF_NEG      0x80u
#define BPF_MOD      0x90u
#define BPF_XOR      0xa0u

#define BPF_JA       0x00u
#define BPF_JEQ      0x10u
#define BPF_JGT      0x20u
#define BPF_JGE      0x30u
#define BPF_JSET     0x40u

#define BPF_SRC(c)   ((c) & 0x08u)
#define BPF_K        0x00u
#define BPF_X        0x08u

#define BPF_RVAL(c)  ((c) & 0x18u)
#define BPF_A        0x10u

#define BPF_MISCOP(c) ((c) & 0xf8u)
#define BPF_TAX      0x00u
#define BPF_TXA      0x80u

static void filter_get(struct lkd_seccomp_filter *f)
{
    if (f) atomic_fetch_add_explicit(&f->refcnt, 1, memory_order_relaxed);
}

static void filter_put(struct lkd_seccomp_filter *f)
{
    while (f) {
        if (atomic_fetch_sub_explicit(&f->refcnt, 1, memory_order_acq_rel) != 1)
            return;
        struct lkd_seccomp_filter *prev = f->prev;
        free(f);
        f = prev;
    }
}

void lkd_seccomp_copy(lkd_task *dst, const lkd_task *src)
{
    if (!dst || !src) return;
    struct lkd_seccomp_filter *f = atomic_load_explicit(&((lkd_task *)src)->seccomp.filter, memory_order_acquire);
    uint32_t cnt = atomic_load_explicit(&((lkd_task *)src)->seccomp.filter_count, memory_order_acquire);
    int mode = atomic_load_explicit(&((lkd_task *)src)->seccomp.mode, memory_order_acquire);
    filter_get(f);
    atomic_store_explicit(&dst->seccomp.filter, f, memory_order_release);
    atomic_store_explicit(&dst->seccomp.filter_count, cnt, memory_order_release);
    atomic_store_explicit(&dst->seccomp.mode, mode, memory_order_release);
}

void lkd_seccomp_release(lkd_task *t)
{
    if (!t) return;
    struct lkd_seccomp_filter *f = atomic_exchange_explicit(&t->seccomp.filter, NULL, memory_order_acq_rel);
    atomic_store_explicit(&t->seccomp.filter_count, 0, memory_order_release);
    atomic_store_explicit(&t->seccomp.mode, LX_SECCOMP_MODE_DISABLED, memory_order_release);
    filter_put(f);
}

static int validate_insn(const struct lx_sock_filter *insns, uint16_t len, uint16_t idx)
{
    const struct lx_sock_filter *f = &insns[idx];
    uint16_t code = f->code;
    uint16_t cls = BPF_CLASS(code);

    switch (cls) {
    case BPF_LD:
    case BPF_LDX:
        if ((code & 0xff00u) != 0) return -LX_EINVAL;
        if (BPF_MODE(code) == BPF_ABS) {
            if (cls != BPF_LD || BPF_SIZE(code) != BPF_W) return -LX_EINVAL;
            if (f->k >= sizeof(struct lx_seccomp_data) || (f->k & 3u) != 0) return -LX_EINVAL;
            return 0;
        }
        if (BPF_MODE(code) == BPF_LEN) {
            if (BPF_SIZE(code) != BPF_W) return -LX_EINVAL;
            return 0;
        }
        if (BPF_MODE(code) == BPF_IMM) {
            if (BPF_SIZE(code) != BPF_W) return -LX_EINVAL;
            return 0;
        }
        if (BPF_MODE(code) == BPF_MEM) {
            if (BPF_SIZE(code) != BPF_W || f->k >= BPF_MEMWORDS) return -LX_EINVAL;
            return 0;
        }
        return -LX_EINVAL;

    case BPF_ST:
    case BPF_STX:
        if (code != BPF_ST && code != BPF_STX) return -LX_EINVAL;
        if (f->k >= BPF_MEMWORDS) return -LX_EINVAL;
        return 0;

    case BPF_ALU: {
        uint16_t op = BPF_OP(code);
        if (op == BPF_NEG) {
            if (code != (BPF_ALU | BPF_NEG)) return -LX_EINVAL;
            return 0;
        }
        if (op != BPF_ADD && op != BPF_SUB && op != BPF_MUL && op != BPF_DIV &&
            op != BPF_OR && op != BPF_AND && op != BPF_LSH && op != BPF_RSH &&
            op != BPF_MOD && op != BPF_XOR)
            return -LX_EINVAL;
        if ((code & ~(uint16_t)(0x07u | 0x08u | 0xf0u)) != 0) return -LX_EINVAL;
        if (BPF_SRC(code) == BPF_K) {
            if ((op == BPF_DIV || op == BPF_MOD) && f->k == 0) return -LX_EINVAL;
            if ((op == BPF_LSH || op == BPF_RSH) && f->k >= 32u) return -LX_EINVAL;
        }
        return 0;
    }

    case BPF_JMP: {
        uint16_t op = BPF_OP(code);
        if (op == BPF_JA) {
            if (code != (BPF_JMP | BPF_JA)) return -LX_EINVAL;
            if ((uint64_t)idx + 1ull + (uint64_t)f->k >= len) return -LX_EINVAL;
            return 0;
        }
        if (op != BPF_JEQ && op != BPF_JGT && op != BPF_JGE && op != BPF_JSET)
            return -LX_EINVAL;
        if ((code & ~(uint16_t)(0x07u | 0x08u | 0xf0u)) != 0) return -LX_EINVAL;
        if ((uint32_t)idx + 1u + (uint32_t)f->jt >= len) return -LX_EINVAL;
        if ((uint32_t)idx + 1u + (uint32_t)f->jf >= len) return -LX_EINVAL;
        return 0;
    }

    case BPF_RET:
        if (BPF_RVAL(code) != BPF_K && BPF_RVAL(code) != BPF_A) return -LX_EINVAL;
        if ((code & ~(uint16_t)(0x07u | 0x18u)) != 0) return -LX_EINVAL;
        return 0;

    case BPF_MISC:
        if (BPF_MISCOP(code) != BPF_TAX && BPF_MISCOP(code) != BPF_TXA) return -LX_EINVAL;
        if ((code & ~(uint16_t)(0x07u | 0xf8u)) != 0) return -LX_EINVAL;
        return 0;
    }
    return -LX_EINVAL;
}

static int validate_bpf(const struct lx_sock_filter *insns, uint16_t len)
{
    if (len == 0 || len > BPF_MAXINSNS) return -LX_EINVAL;
    for (uint16_t i = 0; i < len; i++) {
        int e = validate_insn(insns, len, i);
        if (e < 0) return e;
    }
    if (BPF_CLASS(insns[len - 1].code) != BPF_RET) return -LX_EINVAL;
    return 0;
}

static uint32_t run_bpf(const struct lkd_seccomp_filter *flt, const struct lx_seccomp_data *sd)
{
    const uint8_t *raw = (const uint8_t *)sd;
    uint32_t A = 0, X = 0;
    uint32_t mem[BPF_MEMWORDS] = { 0 };
    uint32_t pc = 0;

    while (pc < flt->len) {
        const struct lx_sock_filter *f = &flt->insns[pc];
        uint16_t code = f->code;
        switch (BPF_CLASS(code)) {
        case BPF_LD:
            switch (BPF_MODE(code)) {
            case BPF_IMM: A = f->k; break;
            case BPF_LEN: A = (uint32_t)sizeof(*sd); break;
            case BPF_MEM: A = mem[f->k]; break;
            case BPF_ABS: {
                uint32_t v = 0;
                memcpy(&v, raw + f->k, sizeof v);
                A = v;
                break;
            }
            default: return LX_SECCOMP_RET_KILL_THREAD;
            }
            pc++;
            break;

        case BPF_LDX:
            switch (BPF_MODE(code)) {
            case BPF_IMM: X = f->k; break;
            case BPF_LEN: X = (uint32_t)sizeof(*sd); break;
            case BPF_MEM: X = mem[f->k]; break;
            default: return LX_SECCOMP_RET_KILL_THREAD;
            }
            pc++;
            break;

        case BPF_ST:
            mem[f->k] = A;
            pc++;
            break;

        case BPF_STX:
            mem[f->k] = X;
            pc++;
            break;

        case BPF_ALU: {
            uint32_t rhs = (BPF_SRC(code) == BPF_X) ? X : f->k;
            switch (BPF_OP(code)) {
            case BPF_ADD: A += rhs; break;
            case BPF_SUB: A -= rhs; break;
            case BPF_MUL: A *= rhs; break;
            case BPF_DIV:
                if (rhs == 0) return LX_SECCOMP_RET_KILL_THREAD;
                A /= rhs;
                break;
            case BPF_MOD:
                if (rhs == 0) return LX_SECCOMP_RET_KILL_THREAD;
                A %= rhs;
                break;
            case BPF_OR:  A |= rhs; break;
            case BPF_AND: A &= rhs; break;
            case BPF_XOR: A ^= rhs; break;
            case BPF_LSH: A <<= (rhs & 31u); break;
            case BPF_RSH: A >>= (rhs & 31u); break;
            case BPF_NEG: A = 0u - A; break;
            default: return LX_SECCOMP_RET_KILL_THREAD;
            }
            pc++;
            break;
        }

        case BPF_JMP:
            if (BPF_OP(code) == BPF_JA) {
                pc += 1u + f->k;
            } else {
                uint32_t rhs = (BPF_SRC(code) == BPF_X) ? X : f->k;
                int cond = 0;
                switch (BPF_OP(code)) {
                case BPF_JEQ:  cond = (A == rhs); break;
                case BPF_JGT:  cond = (A > rhs); break;
                case BPF_JGE:  cond = (A >= rhs); break;
                case BPF_JSET: cond = ((A & rhs) != 0); break;
                default: return LX_SECCOMP_RET_KILL_THREAD;
                }
                pc += 1u + (cond ? f->jt : f->jf);
            }
            break;

        case BPF_MISC:
            if (BPF_MISCOP(code) == BPF_TAX) X = A;
            else A = X;
            pc++;
            break;

        case BPF_RET:
            return (BPF_RVAL(code) == BPF_K) ? f->k : A;

        default:
            return LX_SECCOMP_RET_KILL_THREAD;
        }
    }
    return LX_SECCOMP_RET_KILL_THREAD;
}

static int is_ancestor_or_same(const struct lkd_seccomp_filter *anc, const struct lkd_seccomp_filter *cur)
{
    for (; cur; cur = cur->prev)
        if (cur == anc) return 1;
    return 0;
}

static int64_t set_mode_strict(lkd_task *t)
{
    struct lkd_proc *p = t->proc;
    pthread_mutex_lock(&p->lock);
    if (atomic_load_explicit(&t->seccomp.mode, memory_order_relaxed) == LX_SECCOMP_MODE_FILTER) {
        pthread_mutex_unlock(&p->lock);
        return -LX_EINVAL;
    }
    atomic_store_explicit(&t->seccomp.mode, LX_SECCOMP_MODE_STRICT, memory_order_release);
    pthread_mutex_unlock(&p->lock);
    lkd_registry_publish(t);
    return 0;
}

static int has_seccomp_priv(const struct lkd_proc *p)
{
    return p->no_new_privs || (p->cred.cap_eff & (1ull << LX_CAP_SYS_ADMIN)) != 0;
}

static int64_t set_mode_filter(lkd_task *t, uint32_t flags, uint64_t uprog)
{
    if (flags & LX_SECCOMP_FILTER_FLAG_NEW_LISTENER) return -LX_EOPNOTSUPP;
    const uint32_t allowed_flags = LX_SECCOMP_FILTER_FLAG_TSYNC | LX_SECCOMP_FILTER_FLAG_LOG |
                                   LX_SECCOMP_FILTER_FLAG_SPEC_ALLOW | LX_SECCOMP_FILTER_FLAG_TSYNC_ESRCH;
    if (flags & ~allowed_flags) return -LX_EINVAL;
    if ((flags & LX_SECCOMP_FILTER_FLAG_TSYNC_ESRCH) && !(flags & LX_SECCOMP_FILTER_FLAG_TSYNC))
        return -LX_EINVAL;

    struct lkd_proc *p = t->proc;
    pthread_mutex_lock(&p->lock);
    if (!has_seccomp_priv(p)) {
        pthread_mutex_unlock(&p->lock);
        return -LX_EACCES;
    }
    if (atomic_load_explicit(&t->seccomp.mode, memory_order_relaxed) == LX_SECCOMP_MODE_STRICT) {
        pthread_mutex_unlock(&p->lock);
        return -LX_EINVAL;
    }
    pthread_mutex_unlock(&p->lock);

    struct lx_sock_fprog prog;
    if (!uprog || lkd_user_read(uprog, &prog, sizeof prog) < 0) return -LX_EFAULT;
    if (prog.len == 0 || prog.len > BPF_MAXINSNS) return -LX_EINVAL;
    if (!prog.filter) return -LX_EFAULT;

    size_t insn_bytes = (size_t)prog.len * sizeof(struct lx_sock_filter);
    struct lkd_seccomp_filter *flt = malloc(sizeof(*flt) + insn_bytes);
    if (!flt) return -LX_ENOMEM;

    if (lkd_user_read(prog.filter, flt->insns, insn_bytes) < 0) {
        free(flt);
        return -LX_EFAULT;
    }
    int ve = validate_bpf(flt->insns, prog.len);
    if (ve < 0) {
        free(flt);
        return ve;
    }

    pthread_mutex_lock(&p->lock);
    if (!has_seccomp_priv(p)) {
        pthread_mutex_unlock(&p->lock);
        free(flt);
        return -LX_EACCES;
    }
    if (atomic_load_explicit(&t->seccomp.mode, memory_order_relaxed) == LX_SECCOMP_MODE_STRICT) {
        pthread_mutex_unlock(&p->lock);
        free(flt);
        return -LX_EINVAL;
    }

    struct lkd_seccomp_filter *cur = atomic_load_explicit(&t->seccomp.filter, memory_order_relaxed);
    uint32_t prev_total = cur ? cur->total_insns : 0;
    uint32_t new_total = prev_total + (uint32_t)prog.len + 4u;
    if (new_total > SECCOMP_MAX_INSNS_PER_PATH) {
        pthread_mutex_unlock(&p->lock);
        free(flt);
        return -LX_ENOMEM;
    }

    atomic_init(&flt->refcnt, 1);
    flt->prev = cur;
    flt->total_insns = new_total;
    flt->len = prog.len;
    flt->flags = (uint16_t)flags;

    if (flags & LX_SECCOMP_FILTER_FLAG_TSYNC) {
        for (lkd_task *x = p->threads; x; x = x->next_in_proc) {
            if (x == t) continue;
            int xm = atomic_load_explicit(&x->seccomp.mode, memory_order_relaxed);
            struct lkd_seccomp_filter *xf = atomic_load_explicit(&x->seccomp.filter, memory_order_relaxed);
            if (xm == LX_SECCOMP_MODE_STRICT ||
                (xm == LX_SECCOMP_MODE_FILTER && !is_ancestor_or_same(xf, cur))) {
                int32_t fail_tid = x->tid;
                pthread_mutex_unlock(&p->lock);
                free(flt);
                return (flags & LX_SECCOMP_FILTER_FLAG_TSYNC_ESRCH) ? -LX_ESRCH : fail_tid;
            }
        }
        uint32_t new_cnt = atomic_load_explicit(&t->seccomp.filter_count, memory_order_relaxed) + 1u;
        atomic_store_explicit(&t->seccomp.filter, flt, memory_order_release);
        atomic_store_explicit(&t->seccomp.filter_count, new_cnt, memory_order_release);
        atomic_store_explicit(&t->seccomp.mode, LX_SECCOMP_MODE_FILTER, memory_order_release);
        for (lkd_task *x = p->threads; x; x = x->next_in_proc) {
            if (x == t) continue;
            struct lkd_seccomp_filter *old = atomic_load_explicit(&x->seccomp.filter, memory_order_relaxed);
            filter_get(flt);
            atomic_store_explicit(&x->seccomp.filter, flt, memory_order_release);
            atomic_store_explicit(&x->seccomp.filter_count, new_cnt, memory_order_release);
            atomic_store_explicit(&x->seccomp.mode, LX_SECCOMP_MODE_FILTER, memory_order_release);
            filter_put(old);
        }
    } else {
        uint32_t new_cnt = atomic_load_explicit(&t->seccomp.filter_count, memory_order_relaxed) + 1u;
        /* Keep flt->prev ref transferred directly into the chain. */
        atomic_store_explicit(&t->seccomp.filter, flt, memory_order_release);
        atomic_store_explicit(&t->seccomp.filter_count, new_cnt, memory_order_release);
        atomic_store_explicit(&t->seccomp.mode, LX_SECCOMP_MODE_FILTER, memory_order_release);
    }
    pthread_mutex_unlock(&p->lock);
    return 0;
}

static int64_t get_action_avail(uint64_t uaction)
{
    uint32_t a = 0;
    if (!uaction || lkd_user_read(uaction, &a, sizeof a) < 0) return -LX_EFAULT;
    switch (a) {
    case LX_SECCOMP_RET_KILL_PROCESS:
    case LX_SECCOMP_RET_KILL_THREAD:
    case LX_SECCOMP_RET_TRAP:
    case LX_SECCOMP_RET_ERRNO:
    case LX_SECCOMP_RET_LOG:
    case LX_SECCOMP_RET_ALLOW:
        return 0;
    default:
        return -LX_EOPNOTSUPP;
    }
}

LKD_SYSCALL(seccomp)
{
    uint32_t op = LKD_ARGUI(0);
    uint32_t flags = LKD_ARGUI(1);
    uint64_t uargs = LKD_ARGP(2);

    switch (op) {
    case LX_SECCOMP_SET_MODE_STRICT:
        if (flags != 0 || uargs != 0) return -LX_EINVAL;
        return set_mode_strict(t);
    case LX_SECCOMP_SET_MODE_FILTER:
        return set_mode_filter(t, flags, uargs);
    case LX_SECCOMP_GET_ACTION_AVAIL:
        if (flags != 0) return -LX_EINVAL;
        return get_action_avail(uargs);
    case LX_SECCOMP_GET_NOTIF_SIZES: {
        if (flags != 0) return -LX_EINVAL;
        struct lx_seccomp_notif_sizes sz = { 80, 24, (uint16_t)sizeof(struct lx_seccomp_data) };
        if (!uargs || lkd_user_write(uargs, &sz, sizeof sz) < 0) return -LX_EFAULT;
        return 0;
    }
    default:
        return -LX_EINVAL;
    }
}

int64_t lkd_seccomp_prctl_get(lkd_task *t)
{
    return t ? atomic_load_explicit(&t->seccomp.mode, memory_order_acquire) : 0;
}

int64_t lkd_seccomp_prctl_set(lkd_task *t, uint64_t mode, uint64_t uargs)
{
    if (!t) return -LX_EINVAL;
    if (mode == LX_SECCOMP_MODE_STRICT)
        return set_mode_strict(t);
    if (mode == LX_SECCOMP_MODE_FILTER)
        return set_mode_filter(t, 0, uargs);
    return -LX_EINVAL;
}

static uint64_t current_ip(lkd_task *t)
{
    const lkd_engine_ops *ops = lkd_engine();
    lkd_regs r;
    if (ops && ops->get_regs && ops->get_regs(t, &r) == 0)
        return r.rip;
    return 0;
}

int lkd_seccomp_check(lkd_task *t, const lkd_sysreq *in, int64_t *rax_out, lkd_disp *disp_out)
{
    if (!t) return 0;
    int mode = atomic_load_explicit(&t->seccomp.mode, memory_order_acquire);
    if (mode == LX_SECCOMP_MODE_DISABLED)
        return 0;

    if (mode == LX_SECCOMP_MODE_STRICT) {
        switch (in->nr) {
        case LKD_NR_read:
        case LKD_NR_write:
        case LKD_NR_exit:
        case LKD_NR_rt_sigreturn:
            return 0;
        default:
            lkd_sig_force_exit(t, LX_SIGKILL);
            *rax_out = (int64_t)in->nr;
            *disp_out = LKD_RETURN;
            return 1;
        }
    }

    const struct lkd_seccomp_filter *head = atomic_load_explicit(&t->seccomp.filter, memory_order_acquire);
    if (!head)
        return 0;

    uint64_t rip = in->rip ? in->rip : current_ip(t);
    struct lx_seccomp_data sd;
    sd.nr = (int32_t)in->nr;
    sd.arch = LX_AUDIT_ARCH_X86_64;
    sd.instruction_pointer = rip;
    for (int i = 0; i < 6; i++)
        sd.args[i] = in->a[i];

    uint32_t ret = LX_SECCOMP_RET_ALLOW;
    for (const struct lkd_seccomp_filter *f = head; f; f = f->prev) {
        uint32_t cur = run_bpf(f, &sd);
        if ((int32_t)(cur & LX_SECCOMP_RET_ACTION_FULL) < (int32_t)(ret & LX_SECCOMP_RET_ACTION_FULL))
            ret = cur;
    }

    uint32_t action = ret & LX_SECCOMP_RET_ACTION_FULL;
    uint32_t data = ret & LX_SECCOMP_RET_DATA;

    switch (action) {
    case LX_SECCOMP_RET_ALLOW:
    case LX_SECCOMP_RET_LOG:
        return 0;

    case LX_SECCOMP_RET_TRACE:
        *rax_out = -LX_ENOSYS;
        *disp_out = LKD_RETURN;
        return 1;

    case LX_SECCOMP_RET_ERRNO: {
        int err = (int)(data < 4096u ? data : 4095u);
        *rax_out = -(int64_t)err;
        *disp_out = LKD_RETURN;
        return 1;
    }

    case LX_SECCOMP_RET_TRAP:
        lkd_sig_seccomp_trap(t, rip, (int)in->nr, (int)data);
        *rax_out = (int64_t)in->nr;
        *disp_out = LKD_RETURN;
        return 1;

    case LX_SECCOMP_RET_KILL_PROCESS:
        lkd_sig_seccomp_kill(t, rip, (int)in->nr, 1);
        *rax_out = (int64_t)in->nr;
        *disp_out = LKD_RETURN;
        return 1;

    case LX_SECCOMP_RET_KILL_THREAD:
    default:
        (void)lkd_task_do_exit_status(t, LX_SIGSYS);
        *rax_out = 0;
        *disp_out = LKD_EXIT_THREAD;
        return 1;
    }
}

void lkd_seccomp_register(void)
{
    LKD_REGISTER(seccomp);
}
