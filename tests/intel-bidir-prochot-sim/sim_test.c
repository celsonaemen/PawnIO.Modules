// Software simulation harness for IntelBidirProchot.amx.
// Runs the real compiled AMX on the Pawn VM with fake natives. It validates the
// module LOGIC (state machine, masks, error paths). It does NOT validate real
// hardware behaviour or the PawnIO driver.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "amx.h"
#include "amxaux.h"

#define MAXCPU 300
#define ST(x) ((cell)(int32_t)(x))
#define S_OK            ((cell)0)
#define S_UNSUCCESSFUL  ST(0xC0000001)
#define S_INVALID_PARAM ST(0xC000000D)
#define S_ACCESS_DENIED ST(0xC0000022)
#define S_PRIV_INSTR    ST(0xC0000096)
#define S_NOT_READY     ST(0xC00000A3)
#define S_NOT_SUPPORTED ST(0xC00000BB)

#define B(n) ((uint64_t)1 << (n))

// ---------------- simulated machine ----------------
typedef struct {
    int ncpu, family, model, stepping, intel, max_leaf, has_pkg;
    // MSR_POWER_CTL
    uint64_t power_ctl[MAXCPU];
    int pc_ignore_write;       // writes silently ignored (firmware lock)
    int pc_fault_cpu;          // writes fault on this cpu (-1 none)
    // IA32_THERM_STATUS (per cpu) / PACKAGE (shared)
    uint64_t core_logs[MAXCPU];
    uint64_t pkg_logs;
    uint64_t impl_core, impl_pkg;   // implemented W0C log bits
    int skz57;                      // writing 1 to bit 13/15 faults
    int stuck_core_log3;            // bit 3 cannot be cleared
    int core_event_asserted, pkg_event_asserted;
    int pkg_access_forbidden;       // any access to 0x1B1 -> test failure
    // MSR_CORE_PERF_LIMIT_REASONS
    int perf_present;
    uint64_t perf[MAXCPU];
    int perf_status_asserted;
    // tracking
    int cur_cpu, pinned;
    int pin_errors;
    int fail_pin_cpu;               // cpu_set_affinity fails for this cpu
    int n_power_writes;
    int illegal_one_write;          // wrote 1 to unimplemented log bit
    int forbidden_access;
} Sim;
static Sim S;

static void sim_reset(void) {
    memset(&S, 0, sizeof S);
    S.ncpu = 4; S.family = 6; S.model = 0x7E; S.stepping = 5; S.intel = 1; S.max_leaf = 0x1B; S.has_pkg = 1;
    for (int i = 0; i < MAXCPU; i++) S.power_ctl[i] = 0x24005F;
    S.pc_fault_cpu = -1; S.fail_pin_cpu = -1;
    S.impl_core = B(1)|B(3)|B(5)|B(7)|B(9)|B(11);
    S.impl_pkg  = B(1)|B(3)|B(5)|B(7)|B(9)|B(11)|B(26);
    S.perf_present = 1;
}

static const uint64_t CORE_RO = 0x00000000AB000000ULL | ((uint64_t)0x30 << 16) | (1u << 31);

static uint64_t core_read(int cpu) {
    uint64_t v = S.core_logs[cpu] | CORE_RO | B(0);
    if (S.core_event_asserted) v |= B(2);
    return v;
}
static uint64_t pkg_read(void) {
    uint64_t v = S.pkg_logs | B(0) | ((uint64_t)0x30 << 16);
    if (S.pkg_event_asserted) v |= B(2);
    return v;
}

static cell sim_msr_read(int cpu, uint64_t msr, uint64_t *out) {
    switch (msr) {
    case 0x1FC: *out = S.power_ctl[cpu]; return S_OK;
    case 0x19C: *out = core_read(cpu); return S_OK;
    case 0x1B1:
        if (S.pkg_access_forbidden) { S.forbidden_access++; return S_PRIV_INSTR; }
        if (!S.has_pkg) return S_PRIV_INSTR;
        *out = pkg_read(); return S_OK;
    case 0x64F:
        if (!S.perf_present) return S_PRIV_INSTR;
        *out = S.perf[cpu] | (S.perf_status_asserted ? B(0) : 0); return S_OK;
    }
    return S_PRIV_INSTR;
}

static cell write_w0c(uint64_t *logs, uint64_t value, uint64_t impl, uint64_t candidate_mask) {
    // Writing 1 to a candidate log bit that this CPU does not implement faults
    // (strict model, like the Cascade Lake behaviour described in LKML).
    uint64_t bad = value & candidate_mask & ~impl;
    if (bad) { S.illegal_one_write++; return S_PRIV_INSTR; }
    *logs &= (value | ~impl);   // W0C: bit cleared only if written 0
    return S_OK;
}

#define CORE_CAND (B(1)|B(3)|B(5)|B(7)|B(9)|B(11)|B(13)|B(15))
#define PKG_CAND  (B(1)|B(3)|B(5)|B(7)|B(9)|B(11)|B(26))

static cell sim_msr_write(int cpu, uint64_t msr, uint64_t value) {
    cell r;
    switch (msr) {
    case 0x1FC:
        S.n_power_writes++;
        if (S.pc_fault_cpu == cpu) return S_PRIV_INSTR;
        if (S.pc_ignore_write) return S_OK;
        S.power_ctl[cpu] = value; return S_OK;
    case 0x19C:
        if (S.skz57 && (value & (B(13)|B(15)))) return S_PRIV_INSTR;
        {
            uint64_t before = S.core_logs[cpu];
            r = write_w0c(&S.core_logs[cpu], value, S.impl_core, CORE_CAND);
            if (S.stuck_core_log3) S.core_logs[cpu] |= (before & B(3));
        }
        if (S.core_event_asserted) S.core_logs[cpu] |= B(3);   // re-latches
        return r;
    case 0x1B1:
        if (S.pkg_access_forbidden) { S.forbidden_access++; return S_PRIV_INSTR; }
        if (!S.has_pkg) return S_PRIV_INSTR;
        r = write_w0c(&S.pkg_logs, value, S.impl_pkg, PKG_CAND);
        if (S.pkg_event_asserted) S.pkg_logs |= B(3);
        return r;
    case 0x64F: {
        if (!S.perf_present) return S_PRIV_INSTR;
        uint64_t impl = B(16)|B(17)|B(18);
        r = write_w0c(&S.perf[cpu], value, impl, 0xFFFF0000ULL);
        if (S.perf_status_asserted) S.perf[cpu] |= B(16);
        return r;
    }
    }
    return S_PRIV_INSTR;
}

// ---------------- natives ----------------
static cell AMX_NATIVE_CALL n_get_arch(AMX *a, const cell *p) { (void)a; (void)p; return 1; }
static cell AMX_NATIVE_CALL n_cpu_count(AMX *a, const cell *p) { (void)a; (void)p; return S.ncpu; }

static cell AMX_NATIVE_CALL n_cpuid(AMX *a, const cell *p) {
    cell leaf = p[1], *out; out = (cell *)p[3];
    uint32_t r[4] = {0,0,0,0};
    if (leaf == 0) {
        r[0] = S.max_leaf;
        if (S.intel) { r[1] = 0x756e6547; r[3] = 0x49656e69; r[2] = 0x6c65746e; }
        else         { r[1] = 0x68747541; r[3] = 0x69746e65; r[2] = 0x444d4163; }
    } else if (leaf == 1) {
        uint32_t fam = S.family, base = fam > 0xF ? 0xF : fam, ext = fam > 0xF ? fam - 0xF : 0;
        r[0] = (ext << 20) | ((S.model >> 4) << 16) | (base << 8) | ((S.model & 0xF) << 4) | S.stepping;
    } else if (leaf == 6) {
        r[0] = S.has_pkg ? (1u << 6) : 0;
    }
    for (int i = 0; i < 4; i++) out[i] = r[i];
    return 0;
}

static cell AMX_NATIVE_CALL n_set_aff(AMX *a, const cell *p) {
    cell *old; old = (cell *)p[2];
    int which = (int)p[1];
    if (S.pinned) { S.pin_errors++; return S_UNSUCCESSFUL; }       // nested pin = harness error
    if (which == S.fail_pin_cpu) return S_UNSUCCESSFUL;
    old[0] = S.cur_cpu; old[1] = 0xABCD;
    S.cur_cpu = which; S.pinned = 1;
    return S_OK;
}
static cell AMX_NATIVE_CALL n_restore_aff(AMX *a, const cell *p) {
    cell *old; old = (cell *)p[1];
    if (!S.pinned || old[1] != 0xABCD) { S.pin_errors++; return S_UNSUCCESSFUL; }
    S.cur_cpu = (int)old[0]; S.pinned = 0;
    return S_OK;
}
static cell AMX_NATIVE_CALL n_msr_read(AMX *a, const cell *p) {
    cell *v; v = (cell *)p[2];
    uint64_t out = 0; cell r = sim_msr_read(S.cur_cpu, (uint64_t)p[1], &out);
    if (r == S_OK) *v = (cell)out;
    return r;
}
static cell AMX_NATIVE_CALL n_msr_write(AMX *a, const cell *p) {
    (void)a; return sim_msr_write(S.cur_cpu, (uint64_t)p[1], (uint64_t)p[2]);
}

static const AMX_NATIVE_INFO natives[] = {
    {"get_arch", n_get_arch}, {"cpu_count", n_cpu_count}, {"cpuid", n_cpuid},
    {"cpu_set_affinity", n_set_aff}, {"cpu_restore_affinity", n_restore_aff},
    {"msr_read", n_msr_read}, {"msr_write", n_msr_write}, {0, 0}
};

// ---------------- harness ----------------
static AMX amx; static int loaded;
static const char *AMXFILE;
static int passes, fails;

#define CHECK(c, msg) do { if (c) passes++; else { fails++; printf("  FAIL: %s  (line %d)\n", msg, __LINE__); } } while (0)

static cell load_and_main(void) {
    memset(&amx, 0, sizeof amx);
    if (aux_LoadProgram(&amx, (char *)AMXFILE, NULL) != AMX_ERR_NONE) { printf("load failed\n"); exit(2); }
    int e = amx_Register(&amx, natives, -1);
    if (e != AMX_ERR_NONE) { printf("register failed %d\n", e); exit(2); }
    loaded = 1;
    cell ret = 0;
    e = amx_Exec(&amx, &ret, AMX_EXEC_MAIN);
    if (e != AMX_ERR_NONE) { printf("exec main err %d\n", e); exit(2); }
    return ret;
}
static void unload_prog(void) { if (loaded) { aux_FreeProgram(&amx); loaded = 0; } }

static cell call_unload(void) {
    int idx; cell ret = 0;
    if (amx_FindPublic(&amx, "unload", &idx) != AMX_ERR_NONE) { printf("no unload\n"); exit(2); }
    amx_Exec(&amx, &ret, idx); return ret;
}

// call ioctl(in[], in_size, out[], out_size)
static cell ioctl_call(const char *name, const cell *in, int in_size, int out_size, cell *out) {
    int idx; cell ret = 0, ia, oa, *ip, *op;
    AMX_HEADER *hdr = (AMX_HEADER *)amx.base;
    unsigned char *data = amx.data ? amx.data : amx.base + (int)hdr->dat;
    if (amx_FindPublic(&amx, name, &idx) != AMX_ERR_NONE) { printf("no public %s\n", name); exit(2); }
    cell hea = amx.hea;
    amx_Allot(&amx, in_size > 0 ? in_size : 1, &ip);
    amx_Allot(&amx, out_size > 0 ? out_size : 1, &op);
    ia = (cell)((unsigned char *)ip - data);
    oa = (cell)((unsigned char *)op - data);
    for (int i = 0; i < in_size; i++) ip[i] = in[i];
    for (int i = 0; i < out_size; i++) op[i] = 0x5A5A;
    amx_Push(&amx, out_size); amx_Push(&amx, oa); amx_Push(&amx, in_size); amx_Push(&amx, ia);
    int e = amx_Exec(&amx, &ret, idx);
    if (e != AMX_ERR_NONE) { printf("exec %s err %d\n", name, e); exit(2); }
    if (out) for (int i = 0; i < out_size; i++) out[i] = op[i];
    amx.hea = hea;
    return ret;
}

#define IO0(name, osz, out) ioctl_call(name, NULL, 0, osz, out)
static cell status_call(cell *o) { return IO0("ioctl_bidir_prochot_status", 10, o); }
static cell set_call(int v, cell *o) { cell in[1] = {v}; return ioctl_call("ioctl_set_bidir_prochot", in, 1, 2, o); }
static cell clear_call(int flags, cell *o) { cell in[1] = {flags}; return ioctl_call("ioctl_clear_prochot_log", in, 1, 4, o); }

static void no_pin_leak(const char *where) {
    if (S.pinned || S.cur_cpu != 0 || S.pin_errors) { fails++; printf("  FAIL: affinity leak/misuse after %s (pinned=%d cur=%d err=%d)\n", where, S.pinned, S.cur_cpu, S.pin_errors); S.pinned = 0; S.cur_cpu = 0; S.pin_errors = 0; }
    else passes++;
}
static int all_bit0(int v) { for (int i = 0; i < S.ncpu; i++) if (((S.power_ctl[i] & 1) != 0) != (v != 0)) return 0; return 1; }
static int all_other_bits_kept(uint64_t base) { for (int i = 0; i < S.ncpu; i++) if ((S.power_ctl[i] & ~1ULL) != (base & ~1ULL)) return 0; return 1; }

#define TEST(name) printf("\n[%s]\n", name)

int main(int argc, char **argv) {
    AMXFILE = argc > 1 ? argv[1] : "IntelBidirProchot.amx";
    cell o[10]; cell r;

    TEST("load gates");
    sim_reset(); S.intel = 0; r = load_and_main(); CHECK(r == S_NOT_SUPPORTED, "non-Intel rejected"); unload_prog();
    sim_reset(); S.family = 0x18; S.model = 0x01; r = load_and_main(); CHECK(r == S_NOT_SUPPORTED, "family 0x18 rejected"); unload_prog();
    sim_reset(); S.family = 5; r = load_and_main(); CHECK(r == S_NOT_SUPPORTED, "family 5 rejected"); unload_prog();
    sim_reset(); S.ncpu = 257; r = load_and_main(); CHECK(r == S_NOT_SUPPORTED, ">256 CPUs rejected"); unload_prog();
    sim_reset(); S.max_leaf = 4; r = load_and_main(); CHECK(r == S_NOT_SUPPORTED, "max cpuid leaf < 6 rejected"); unload_prog();
    sim_reset(); S.fail_pin_cpu = 2; r = load_and_main(); CHECK(r == S_UNSUCCESSFUL, "pin failure at load propagates"); unload_prog(); S.pinned = 0;
    sim_reset(); r = load_and_main(); CHECK(r == S_OK, "family 6 Ice Lake loads"); no_pin_leak("main"); unload_prog();

    TEST("status ioctl");
    sim_reset(); load_and_main();
    r = status_call(o);
    CHECK(r == S_OK, "status ok");
    CHECK(o[0] == 1 && o[1] == 1, "all respond now and at load");
    CHECK(o[2] == 0x24005F, "raw power_ctl cpu0");
    CHECK(o[5] == 2, "lock UNKNOWN on non-06_AAH model");
    CHECK(o[8] == 3 && o[9] == 4, "flags pkg+perf, 4 cpus");
    no_pin_leak("status");
    S.core_logs[2] = B(3);
    status_call(o); CHECK(o[6] == 1, "counts CPUs with PROCHOT log set");
    unload_prog();

    TEST("set / keep / restore, unload semantics");
    sim_reset(); load_and_main();
    r = set_call(0, o);
    CHECK(r == S_OK && o[0] == 0, "set 0 ok");
    CHECK(all_bit0(0) && all_other_bits_kept(0x24005F), "bit0 cleared on all CPUs, all other bits preserved");
    status_call(o); CHECK(o[0] == 0 && o[1] == 1, "status: now ignore, load-time respond");
    r = set_call(1, o); CHECK(r == S_OK && all_bit0(1), "set 1 restores");
    int w = S.n_power_writes; r = set_call(1, o); CHECK(r == S_OK && S.n_power_writes == w, "no write when already in requested state");
    r = set_call(2, o); CHECK(r == S_INVALID_PARAM, "in[0]=2 rejected");
    { cell in[1] = {0}; r = ioctl_call("ioctl_set_bidir_prochot", in, 2, 2, o); CHECK(r == S_INVALID_PARAM, "wrong in_size rejected"); }
    r = ioctl_call("ioctl_keep_bidir_off", NULL, 0, 3, o); CHECK(r == S_INVALID_PARAM, "wrong out_size rejected");
    no_pin_leak("set");
    r = call_unload(); CHECK(r == S_OK, "unload ok"); unload_prog();

    sim_reset(); load_and_main(); set_call(0, o); r = call_unload();
    CHECK(r == S_OK && all_bit0(1), "plain set then unload restores load-time state"); unload_prog();

    sim_reset(); load_and_main();
    r = IO0("ioctl_keep_bidir_off", 2, o); CHECK(r == S_OK && o[0] == 0 && all_bit0(0), "keep_off disables");
    r = call_unload(); CHECK(r == S_OK && all_bit0(0), "keep_off survives unload"); unload_prog();

    sim_reset(); load_and_main();
    IO0("ioctl_keep_bidir_off", 2, o);
    r = IO0("ioctl_restore_bidir_prochot", 2, o); CHECK(r == S_OK && o[0] == 1 && all_bit0(1), "restore re-enables");
    set_call(0, o); r = call_unload(); CHECK(all_bit0(1), "after restore, unload restores normal behavior"); unload_prog();

    TEST("per-CPU original state (mixed)");
    sim_reset(); S.power_ctl[1] = 0x24005E; S.power_ctl[3] = 0x24005E; load_and_main();
    status_call(o); CHECK(o[0] == 2 && o[1] == 2, "mixed reported as 2");
    set_call(0, o); CHECK(all_bit0(0), "set off all");
    r = IO0("ioctl_restore_bidir_prochot", 2, o);
    CHECK(r == S_OK && o[0] == 2 && (S.power_ctl[0] & 1) && !(S.power_ctl[1] & 1) && (S.power_ctl[2] & 1) && !(S.power_ctl[3] & 1), "restore returns each CPU to its own load-time value");
    unload_prog();

    TEST("lock: Meteor Lake (06_AAH) bit 23");
    sim_reset(); S.model = 0xAA; for (int i = 0; i < 4; i++) S.power_ctl[i] = 0x24005F | B(23); load_and_main();
    status_call(o); CHECK(o[5] == 1, "lock reported LOCKED");
    w = S.n_power_writes; r = set_call(0, o);
    CHECK(r == S_ACCESS_DENIED, "set 0 -> STATUS_ACCESS_DENIED when locked");
    CHECK(S.n_power_writes == w, "no MSR write attempted when locked");
    r = set_call(1, o); CHECK(r == S_OK, "already-enabled request succeeds even when locked");
    r = IO0("ioctl_keep_bidir_off", 2, o); CHECK(r == S_ACCESS_DENIED, "keep_off denied when locked");
    r = call_unload(); CHECK(r == S_OK, "unload ok when locked"); unload_prog();
    sim_reset(); S.model = 0xAA; load_and_main(); status_call(o); CHECK(o[5] == 0, "unlocked 06_AAH reports UNLOCKED");
    r = set_call(0, o); CHECK(r == S_OK && all_bit0(0), "06_AAH unlocked can change"); unload_prog();

    TEST("lock bit NOT interpreted on other models");
    sim_reset(); S.model = 0xC6; for (int i = 0; i < 4; i++) S.power_ctl[i] = 0x24005F | B(23); load_and_main();
    status_call(o); CHECK(o[5] == 2, "Arrow Lake model: lock UNKNOWN even if bit 23 set");
    r = set_call(0, o); CHECK(r == S_OK && all_bit0(0), "bit 23 does not block on undocumented model"); unload_prog();

    TEST("silently ignored write / faulting write");
    sim_reset(); S.pc_ignore_write = 1; load_and_main();
    r = set_call(0, o); CHECK(r == S_UNSUCCESSFUL, "ignored write -> readback mismatch -> STATUS_UNSUCCESSFUL");
    CHECK(all_bit0(1), "state unchanged"); no_pin_leak("ignored"); unload_prog();
    sim_reset(); S.pc_fault_cpu = 2; load_and_main();
    r = set_call(0, o); CHECK(r == S_PRIV_INSTR, "faulting write status propagated");
    CHECK(!(S.power_ctl[0] & 1) && !(S.power_ctl[1] & 1) && (S.power_ctl[2] & 1) && (S.power_ctl[3] & 1), "stops at first failure (cpu 0,1 changed)");
    status_call(o); CHECK(o[0] == 2, "status reports MIXED after partial failure");
    no_pin_leak("fault");
    S.pc_fault_cpu = -1; r = call_unload(); CHECK(r == S_OK && all_bit0(1), "unload restores everything after partial failure"); unload_prog();
    sim_reset(); load_and_main(); S.fail_pin_cpu = 1; r = set_call(0, o); CHECK(r == S_UNSUCCESSFUL, "pin failure aborts set"); S.fail_pin_cpu = -1; no_pin_leak("pinfail"); unload_prog();

    TEST("clear PROCHOT log: unlocked and locked, other logs preserved");
    sim_reset(); S.core_logs[0] = B(1)|B(3)|B(5); S.core_logs[2] = B(3); S.pkg_logs = B(3)|B(26)|B(7); load_and_main();
    int pw = S.n_power_writes;
    r = clear_call(1, o);
    CHECK(r == S_OK, "clear ok");
    CHECK(o[0] == 4 && o[1] == 0, "4 CPUs processed, nothing still asserted");
    CHECK(o[2] == 2 && o[3] >= 1, "reports what was set before");
    CHECK(S.core_logs[0] == (B(1)|B(5)) && S.core_logs[2] == 0, "only bit 3 cleared on core, bits 1 and 5 preserved");
    CHECK(S.pkg_logs == (B(26)|B(7)), "package: bit 3 cleared, HFI bit 26 and bit 7 preserved");
    CHECK(S.n_power_writes == pw, "MSR_POWER_CTL never written by clear");
    no_pin_leak("clear");
    unload_prog();

    sim_reset(); S.model = 0xAA; for (int i = 0; i < 4; i++) S.power_ctl[i] = 0x24005F | B(23); S.core_logs[1] = B(3); S.pkg_logs = B(3); load_and_main();
    r = clear_call(1, o); CHECK(r == S_OK && S.core_logs[1] == 0 && S.pkg_logs == 0, "clear works while BD_PROCHOT is LOCKED"); unload_prog();

    sim_reset(); S.core_logs[0] = B(1)|B(3); load_and_main();
    r = clear_call(2, o); CHECK(r == S_OK && S.core_logs[0] == B(3), "flag 2 clears only thermal status log (bit 1), keeps bit 3"); unload_prog();

    TEST("clear when signal still asserted");
    sim_reset(); S.core_logs[0] = B(3); S.core_event_asserted = 1; load_and_main();
    r = clear_call(1, o); CHECK(r == S_OK, "re-latching while asserted is not an error"); CHECK((o[1] & 1) == 1, "flag: core PROCHOT still asserted");
    unload_prog();
    sim_reset(); S.pkg_logs = B(3); S.pkg_event_asserted = 1; load_and_main();
    r = clear_call(1, o); CHECK(r == S_OK && (o[1] & 2), "package still asserted flagged"); unload_prog();

    TEST("clear failure paths");
    sim_reset(); S.core_logs[0] = B(3); S.stuck_core_log3 = 1; load_and_main();
    r = clear_call(1, o); CHECK(r == S_UNSUCCESSFUL, "log stuck while signal not asserted -> STATUS_UNSUCCESSFUL"); no_pin_leak("stuck"); unload_prog();
    sim_reset(); load_and_main();
    r = clear_call(0, o); CHECK(r == S_INVALID_PARAM, "flags 0 rejected");
    r = clear_call(8, o); CHECK(r == S_INVALID_PARAM, "unknown flag rejected");
    r = clear_call(1 | 16, o); CHECK(r == S_INVALID_PARAM, "mixed unknown flag rejected"); unload_prog();

    TEST("never write 1 to unimplemented log bits");
    sim_reset(); S.impl_core = B(1)|B(3); S.impl_pkg = B(1)|B(3); S.core_logs[0] = B(1)|B(3); S.pkg_logs = B(1)|B(3); load_and_main();
    r = clear_call(1, o); CHECK(r == S_OK && S.illegal_one_write == 0, "CPU implementing only bits 1,3: no illegal 1-writes");
    CHECK(S.core_logs[0] == B(1) && S.pkg_logs == B(1), "bit 1 preserved, bit 3 cleared"); unload_prog();

    TEST("Cascade Lake SKZ57 erratum fallback");
    sim_reset(); S.skz57 = 1; S.impl_core |= B(13)|B(15); S.core_logs[0] = B(3)|B(13); load_and_main();
    r = clear_call(1, o); CHECK(r == S_OK && !(S.core_logs[0] & B(3)), "bit 3 cleared via fallback when writing 1 to bit 13 faults"); unload_prog();

    TEST("optional registers");
    sim_reset(); S.perf[0] = B(16)|B(17); S.perf[1] = B(16); load_and_main();
    r = clear_call(4, o); CHECK(r == S_OK && (o[1] & 4), "perf limit register cleared and reported");
    CHECK(S.perf[0] == B(17) && S.perf[1] == 0, "perf: bit 16 cleared, bit 17 preserved"); unload_prog();
    sim_reset(); S.perf_present = 0; load_and_main();
    r = clear_call(4, o); CHECK(r == S_OK && !(o[1] & 4), "perf register absent: skipped, not an error");
    status_call(o); CHECK(o[8] == 1 && o[7] == 0, "status: perf unsupported flag"); unload_prog();
    sim_reset(); S.has_pkg = 0; S.pkg_access_forbidden = 1; load_and_main();
    r = status_call(o); CHECK(r == S_OK && o[8] == 2 && o[4] == 0, "no package thermal: status ok, pkg raw 0");
    S.core_logs[0] = B(3); r = clear_call(1, o); CHECK(r == S_OK, "clear ok without package thermal");
    CHECK(S.forbidden_access == 0, "0x1B1 never touched when CPUID says unsupported"); unload_prog();

    TEST("clear with pin failure");
    sim_reset(); S.core_logs[3] = B(3); load_and_main(); S.fail_pin_cpu = 3;
    r = clear_call(1, o); CHECK(r == S_UNSUCCESSFUL, "pin failure surfaces"); S.fail_pin_cpu = -1; no_pin_leak("clear-pinfail"); unload_prog();

    printf("\n==== %d checks passed, %d failed ====\n", passes, fails);
    return fails ? 1 : 0;
}
