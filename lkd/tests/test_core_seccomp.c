/* test_core_seccomp.c: seccomp-BPF validation, SECCOMP_RET_TRAP SIGSYS delivery,
 * ERRNO, filter stacking, clone/fork inheritance, exec persistence, and /proc/self/status. */
#include <sys/wait.h>
#include "test_procfs_util.h"
#include "seccomp.h"
#include "sig.h"

#define BPF_LD_W_IMM(val) { 0x00u, 0, 0, (uint32_t)(val) }
#define BPF_LD_W_ABS(off) { 0x20u, 0, 0, (uint32_t)(off) }
#define BPF_JMP_JEQ_K(val, jt, jf) { 0x15u, (uint8_t)(jt), (uint8_t)(jf), (uint32_t)(val) }
#define BPF_RET_K(val) { 0x06u, 0, 0, (uint32_t)(val) }
#define BPF_ALU_DIV_K(val) { 0x34u, 0, 0, (uint32_t)(val) }
#define BPF_ALU_NEG { 0x84u, 0, 0, 0 }

static struct lx_sock_filter *g_insns;
static struct lx_sock_fprog *g_prog;

static void install_sigsys_handler(lkd_task *t)
{
    struct lx_sigaction sa = { .handler = 0x500000, .flags = LX_SA_SIGINFO | LX_SA_RESTORER, .restorer = 0x2000 };
    LT_EQ(SC(t, rt_sigaction, LX_SIGSYS, P(&sa), 0, 8), 0);
}

static int64_t attach_prog(lkd_task *t, uint32_t flags, const struct lx_sock_filter *insns, uint16_t len)
{
    memcpy(g_insns, insns, (size_t)len * sizeof(*insns));
    memset(g_prog, 0, sizeof(*g_prog));
    g_prog->len = len;
    g_prog->filter = P(g_insns);
    return SC(t, seccomp, LX_SECCOMP_SET_MODE_FILTER, flags, P(g_prog));
}

LT_TEST(seccomp_queries_and_validation)
{
    LT_EQ(SC(T, prctl, LX_PR_GET_SECCOMP), 0);
    LT_STREQ(lkd_syscall_owner(LKD_NR_seccomp), "task");

    uint32_t *act = (uint32_t *)SB;
    *act = LX_SECCOMP_RET_TRAP;
    LT_EQ(SC(T, seccomp, LX_SECCOMP_GET_ACTION_AVAIL, 0, P(act)), 0);
    *act = LX_SECCOMP_RET_TRACE;
    LT_ERRNO(SC(T, seccomp, LX_SECCOMP_GET_ACTION_AVAIL, 0, P(act)), LX_EOPNOTSUPP);
    *act = LX_SECCOMP_RET_ERRNO | 5u;
    LT_ERRNO(SC(T, seccomp, LX_SECCOMP_GET_ACTION_AVAIL, 0, P(act)), LX_EOPNOTSUPP);

    struct lx_seccomp_notif_sizes *ns = (struct lx_seccomp_notif_sizes *)(SB + 64);
    LT_EQ(SC(T, seccomp, LX_SECCOMP_GET_NOTIF_SIZES, 0, P(ns)), 0);
    LT_EQ(ns->seccomp_data, 64);

    /* M3: NO_NEW_PRIVS bypass checks CAP_SYS_ADMIN, not euid == 0. */
    const struct lx_sock_filter allow_all[] = { BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
    T->proc->cred.euid = 0;
    T->proc->cred.cap_eff = 0;
    LT_ERRNO(attach_prog(T, 0, allow_all, 1), LX_EACCES);

    T->proc->cred.euid = 1000;
    T->proc->cred.cap_eff = (1ull << LX_CAP_SYS_ADMIN);
    fflush(NULL);
    pid_t cap_pid = lkd_fork_host(T, 0);
    if (cap_pid == 0) {
        _exit(attach_prog(T, 0, allow_all, 1) == 0 ? 0 : 1);
    }
    LT_CHECK(cap_pid > 0);
    int cap_st = 0;
    LT_EQ(waitpid(cap_pid, &cap_st, 0), cap_pid);
    LT_CHECK(WIFEXITED(cap_st) && WEXITSTATUS(cap_st) == 0);

    T->proc->cred.cap_eff = 0;
    LT_ERRNO(attach_prog(T, 0, allow_all, 1), LX_EACCES);
    LT_EQ(SC(T, prctl, LX_PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0), 0);

    /* Validation failures */
    const struct lx_sock_filter bad_empty[] = { BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
    LT_ERRNO(attach_prog(T, 0, bad_empty, 0), LX_EINVAL);

    const struct lx_sock_filter bad_oob_abs[] = { BPF_LD_W_ABS(64), BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
    LT_ERRNO(attach_prog(T, 0, bad_oob_abs, 2), LX_EINVAL);

    const struct lx_sock_filter bad_unaligned[] = { BPF_LD_W_ABS(2), BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
    LT_ERRNO(attach_prog(T, 0, bad_unaligned, 2), LX_EINVAL);

    const struct lx_sock_filter bad_div0[] = { BPF_ALU_DIV_K(0), BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
    LT_ERRNO(attach_prog(T, 0, bad_div0, 2), LX_EINVAL);

    const struct lx_sock_filter bad_noret[] = { BPF_LD_W_ABS(0) };
    LT_ERRNO(attach_prog(T, 0, bad_noret, 1), LX_EINVAL);

    const struct lx_sock_filter bad_jmp[] = { BPF_JMP_JEQ_K(0, 1, 0), BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
    LT_ERRNO(attach_prog(T, 0, bad_jmp, 2), LX_EINVAL);

    /* H6: upper-byte opcode validation on BPF_LD and BPF_LDX */
    const struct lx_sock_filter bad_ld_hi[] = { { 0xff20u, 0, 0, 0 }, BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
    LT_ERRNO(attach_prog(T, 0, bad_ld_hi, 2), LX_EINVAL);

    const struct lx_sock_filter bad_ldx_hi[] = { { 0x0101u, 0, 0, 0 }, BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
    LT_ERRNO(attach_prog(T, 0, bad_ldx_hi, 2), LX_EINVAL);
}

LT_TEST(seccomp_trap_errno_and_stacking)
{
    /* Validate arch, then trap getuid(102) with si_errno=0x2a, and return EPERM for geteuid(107). */
    const struct lx_sock_filter flt1[] = {
        BPF_LD_W_ABS(4),                                          /* arch */
        BPF_JMP_JEQ_K(LX_AUDIT_ARCH_X86_64, 1, 0),
        BPF_RET_K(LX_SECCOMP_RET_KILL_PROCESS),
        BPF_LD_W_ABS(0),                                          /* nr */
        BPF_JMP_JEQ_K(LKD_NR_getuid, 0, 1),
        BPF_RET_K(LX_SECCOMP_RET_TRAP | 0x2au),
        BPF_JMP_JEQ_K(LKD_NR_geteuid, 0, 1),
        BPF_RET_K(LX_SECCOMP_RET_ERRNO | LX_EPERM),
        BPF_RET_K(LX_SECCOMP_RET_ALLOW),
    };
    install_sigsys_handler(T);
    LT_EQ(attach_prog(T, 0, flt1, (uint16_t)(sizeof flt1 / sizeof flt1[0])), 0);
    LT_EQ(SC(T, prctl, LX_PR_GET_SECCOMP), 2);

    /* ERRNO filter blocks geteuid */
    LT_ERRNO(SC(T, geteuid), LX_EPERM);
    /* Allowed syscall still executes */
    LT_EQ(SC(T, getpid), T->proc->pid);

    /* TRAP filter delivers forced SIGSYS with SYS_SECCOMP and post-syscall rip, keeping RAX = nr */
    fake_cpu_of(T)->regs.rip = 0x7f1234567892ull;
    fake_frame_build_count = 0;
    LT_EQ(SC(T, getuid), LKD_NR_getuid);
    LT_EQ(lkd_signal_next(T), 1);
    LT_EQ(fake_frame_build_count, 1);
    LT_EQ(fake_last_delivery.info.si_signo, LX_SIGSYS);
    LT_EQ(fake_last_delivery.info.si_code, LX_SYS_SECCOMP);
    LT_EQ(fake_last_delivery.info.si_errno, 0x2a);
    LT_EQ(fake_last_delivery.info.u.sys.call_addr, 0x7f1234567892ull);
    LT_EQ(fake_last_delivery.info.u.sys.syscall, LKD_NR_getuid);
    LT_EQ(fake_last_delivery.info.u.sys.arch, LX_AUDIT_ARCH_X86_64);
    lkd_sig_set_mask(T, 0);

    /* Stacking a second more permissive filter: flt1's ERRNO/TRAP wins over ALLOW, while flt2 can block getgid */
    const struct lx_sock_filter flt2[] = {
        BPF_LD_W_ABS(0),
        BPF_JMP_JEQ_K(LKD_NR_getgid, 0, 1),
        BPF_RET_K(LX_SECCOMP_RET_ERRNO | LX_EACCES),
        BPF_RET_K(LX_SECCOMP_RET_ALLOW),
    };
    LT_EQ(attach_prog(T, 0, flt2, (uint16_t)(sizeof flt2 / sizeof flt2[0])), 0);
    LT_ERRNO(SC(T, geteuid), LX_EPERM);
    LT_ERRNO(SC(T, getgid), LX_EACCES);

    int64_t len = 0;
    char *st = slurp("/proc/self/status", &len);
    LT_CHECK(st != NULL);
    LT_STREQ(fline(st, "Seccomp"), "\t2");
    LT_STREQ(fline(st, "Seccomp_filters"), "\t2");
    free(st);
}

LT_TEST(seccomp_clone_fork_exec_inheritance)
{
    /* Thread clone inherits filters */
    lkd_task *th = fake_make_thread(T);
    LT_CHECK(th != NULL);
    LT_EQ(th->seccomp.mode, LX_SECCOMP_MODE_FILTER);
    LT_EQ(th->seccomp.filter_count, 2);
    LT_ERRNO(SC(th, geteuid), LX_EPERM);

    /* Host fork inherits filters */
    fflush(NULL);
    pid_t pid = lkd_fork_host(T, 0);
    if (pid == 0) {
        int ok = (SC(T, prctl, LX_PR_GET_SECCOMP) == 2 &&
                  SC(T, geteuid) == -LX_EPERM &&
                  SC(T, getgid) == -LX_EACCES);
        _exit(ok ? 0 : 1);
    }
    LT_CHECK(pid > 0);
    int status = 0;
    LT_EQ(waitpid(pid, &status, 0), pid);
    LT_CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);

    lkd_task_unpublish(th);
    lkd_task_put(th);
    /* exec_commit preserves seccomp (unlike SUD which is cleared) */
    T->sud_on = 1;
    lkd_hooks_exec_commit(T);
    LT_EQ(T->sud_on, 0);
    LT_EQ(SC(T, prctl, LX_PR_GET_SECCOMP), 2);
    LT_ERRNO(SC(T, geteuid), LX_EPERM);
}

LT_TEST(seccomp_trace_neg_tsync_and_kills)
{
    /* H5 + H6 + M2: RET_TRACE without tracer returns -ENOSYS, BPF_NEG handles 0x80000000u, cur_nr clears. */
    fflush(NULL);
    pid_t pid = lkd_fork_host(T, 0);
    if (pid == 0) {
        const struct lx_sock_filter trace_and_neg[] = {
            BPF_LD_W_ABS(0),
            BPF_JMP_JEQ_K(LKD_NR_getppid, 0, 1),
            BPF_RET_K(LX_SECCOMP_RET_TRACE),
            BPF_LD_W_IMM(0x80000000u),
            BPF_ALU_NEG,
            BPF_JMP_JEQ_K(0x80000000u, 0, 1),
            BPF_RET_K(LX_SECCOMP_RET_ALLOW),
            BPF_RET_K(LX_SECCOMP_RET_ERRNO | LX_EFAULT),
        };
        if (attach_prog(T, 0, trace_and_neg, (uint16_t)(sizeof trace_and_neg / sizeof trace_and_neg[0])) != 0) _exit(1);
        if (SC(T, getppid) != -LX_ENOSYS) _exit(2);
        if (atomic_load(&T->cur_nr) != -1) _exit(3);
        if (SC(T, getpid) != T->proc->pid) _exit(4);
        _exit(0);
    }
    LT_CHECK(pid > 0);
    int st = 0;
    LT_EQ(waitpid(pid, &st, 0), pid);
    LT_CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);

    /* C7: TSYNC updates sibling threads and rejects diverged chains. */
    fflush(NULL);
    pid = lkd_fork_host(T, 0);
    if (pid == 0) {
        lkd_task *th = fake_make_thread(T);
        if (!th) _exit(10);
        const struct lx_sock_filter block_ppid[] = {
            BPF_LD_W_ABS(0),
            BPF_JMP_JEQ_K(LKD_NR_getppid, 0, 1),
            BPF_RET_K(LX_SECCOMP_RET_ERRNO | LX_EPERM),
            BPF_RET_K(LX_SECCOMP_RET_ALLOW),
        };
        if (attach_prog(T, LX_SECCOMP_FILTER_FLAG_TSYNC, block_ppid,
                        (uint16_t)(sizeof block_ppid / sizeof block_ppid[0])) != 0)
            _exit(11);
        if (atomic_load(&th->seccomp.filter_count) != 3) _exit(12);
        if (SC(th, getppid) != -LX_EPERM) _exit(13);
        if (atomic_load(&th->cur_nr) != -1) _exit(14);

        const struct lx_sock_filter allow_all[] = { BPF_RET_K(LX_SECCOMP_RET_ALLOW) };
        if (attach_prog(th, 0, allow_all, 1) != 0) _exit(15);
        if (attach_prog(T, LX_SECCOMP_FILTER_FLAG_TSYNC, allow_all, 1) != th->tid) _exit(16);
        if (attach_prog(T, LX_SECCOMP_FILTER_FLAG_TSYNC | LX_SECCOMP_FILTER_FLAG_TSYNC_ESRCH, allow_all, 1) != -LX_ESRCH)
            _exit(17);
        lkd_task_unpublish(th);
        lkd_task_put(th);
        _exit(0);
    }
    LT_CHECK(pid > 0);
    LT_EQ(waitpid(pid, &st, 0), pid);
    LT_CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);

    /* C6a: SECCOMP_RET_KILL_THREAD sets SIGSYS exit status, leaves siblings alive, keeps shared SIGSYS handler. */
    fflush(NULL);
    pid = lkd_fork_host(T, 0);
    if (pid == 0) {
        lkd_task *th = fake_make_thread(T);
        if (!th) _exit(20);
        const struct lx_sock_filter kill_th[] = {
            BPF_LD_W_ABS(0),
            BPF_JMP_JEQ_K(LKD_NR_getppid, 0, 1),
            BPF_RET_K(LX_SECCOMP_RET_KILL_THREAD),
            BPF_RET_K(LX_SECCOMP_RET_ALLOW),
        };
        if (attach_prog(th, 0, kill_th, (uint16_t)(sizeof kill_th / sizeof kill_th[0])) != 0) _exit(21);
        lkd_sysreq rq = { .nr = LKD_NR_getppid };
        int64_t rax = 123;
        if (lkd_syscall(th, &rq, &rax) != LKD_EXIT_THREAD) _exit(22);
        if (th->exit_code != LX_SIGSYS) _exit(23);
        if (atomic_load(&T->flags) & LKD_TF_FATAL) _exit(24);
        lkd_task_unpublish(th);
        lkd_task_put(th);

        /* T's SIGSYS handler from flt1 TRAP must still be intact. */
        fake_frame_build_count = 0;
        if (SC(T, getuid) != LKD_NR_getuid) _exit(25);
        if (lkd_signal_next(T) != 1) _exit(26);
        if (fake_frame_build_count != 1) _exit(27);
        lkd_sig_set_mask(T, 0);

        /* Single-threaded KILL_THREAD reports 128 + LX_SIGSYS on release. */
        if (attach_prog(T, 0, kill_th, (uint16_t)(sizeof kill_th / sizeof kill_th[0])) != 0) _exit(28);
        if (lkd_syscall(T, &rq, &rax) != LKD_EXIT_THREAD) _exit(29);
        int rel_st = 0;
        lkd_task_release(T, &rel_st);
        if (rel_st != 128 + LX_SIGSYS) _exit(30);
        _exit(0);
    }
    LT_CHECK(pid > 0);
    LT_EQ(waitpid(pid, &st, 0), pid);
    LT_CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);

    /* C6b: SECCOMP_RET_KILL_PROCESS delivers fatal SIGSYS via lkd_signal_next and kills sibling threads. */
    fflush(NULL);
    pid = lkd_fork_host(T, 0);
    if (pid == 0) {
        lkd_task *th = fake_make_thread(T);
        if (!th) _exit(40);
        const struct lx_sock_filter kill_proc[] = {
            BPF_LD_W_ABS(0),
            BPF_JMP_JEQ_K(LKD_NR_getppid, 0, 1),
            BPF_RET_K(LX_SECCOMP_RET_KILL_PROCESS),
            BPF_RET_K(LX_SECCOMP_RET_ALLOW),
        };
        if (attach_prog(T, 0, kill_proc, (uint16_t)(sizeof kill_proc / sizeof kill_proc[0])) != 0) _exit(41);
        lkd_sysreq rq = { .nr = LKD_NR_getppid };
        int64_t rax = 0;
        if (lkd_syscall(T, &rq, &rax) != LKD_RETURN) _exit(42);
        if (lkd_signal_next(T) != -1) _exit(43);
        if (!(atomic_load(&th->flags) & LKD_TF_FATAL)) _exit(44);
        int rel_st = 0;
        lkd_task_release(T, &rel_st);
        if (rel_st != 128 + LX_SIGSYS) _exit(45);
        _exit(0);
    }
    LT_CHECK(pid > 0);
    LT_EQ(waitpid(pid, &st, 0), pid);
    LT_CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);

    /* C6c: SECCOMP_MODE_STRICT violation delivers fatal SIGKILL via lkd_signal_next and kills sibling threads. */
    fflush(NULL);
    pid = lkd_fork_host(T, 0);
    if (pid == 0) {
        lkd_task *m = fake_make_task();
        if (!m) _exit(50);
        lkd_task *th = fake_make_thread(m);
        if (!th) _exit(51);
        if (SC(m, seccomp, LX_SECCOMP_SET_MODE_STRICT, 0, 0) != 0) _exit(52);
        lkd_sysreq rq = { .nr = LKD_NR_getpid };
        int64_t rax = 0;
        if (lkd_syscall(m, &rq, &rax) != LKD_RETURN) _exit(53);
        if (lkd_signal_next(m) != -1) _exit(54);
        if (!(atomic_load(&th->flags) & LKD_TF_FATAL)) _exit(55);
        int rel_st = 0;
        lkd_task_release(m, &rel_st);
        if (rel_st != 128 + LX_SIGKILL) _exit(56);
        _exit(0);
    }
    LT_CHECK(pid > 0);
    LT_EQ(waitpid(pid, &st, 0), pid);
    LT_CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);
}

int main(void)
{
    procfs_fixture();
    g_insns = (struct lx_sock_filter *)(SB + 4096);
    g_prog = (struct lx_sock_fprog *)(SB + 32768);
    LT_RUN(seccomp_queries_and_validation);
    LT_RUN(seccomp_trap_errno_and_stacking);
    LT_RUN(seccomp_trace_neg_tsync_and_kills);
    LT_RUN(seccomp_clone_fork_exec_inheritance);
    return lt_finish();
}
