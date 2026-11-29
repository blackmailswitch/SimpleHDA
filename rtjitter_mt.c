/*
 * rtjitter_mt.c - ca rtjitter, dar cu mai multe thread-uri real-time care se trezesc IN ACELASI MOMENT
 * (aceeasi grila de deadline-uri). Spune daca o pauza afecteaza TOATE nucleele odata
 * (inghet global: SMI/firmware, operatie cross-CPU a kernelului, bus) sau doar UN nucleu / cateva
 * (intrerupere, thread de kernel sau driver pe acel nucleu).
 *
 *   clang -O2 -o rtjitter-mt rtjitter_mt.c -lpthread
 *   ./rtjitter-mt [secunde=120] [prag_ms=1.0] [fire=nr_CPU_logice] [perioada_us=1333]
 *
 * La fiecare pauza (grup de intarzieri apropiate in timp) afiseaza: cate fire din N au fost afectate,
 * ce nuclee (APIC id pe x86) si intarzierea maxima.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <pthread.h>
#if defined(__x86_64__) || defined(__i386__)
#include <cpuid.h>
static int cur_cpu(void) { unsigned a, b, c, d; if (!__get_cpuid(1, &a, &b, &c, &d)) return -1; return (int)(b >> 24); }
#else
static int cur_cpu(void) { return -1; }
#endif
#ifdef __APPLE__
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
static mach_timebase_info_data_t TB;
static uint64_t ns2t(double ns) { return (uint64_t)(ns * TB.denom / TB.numer); }
static double   t2ns(uint64_t t) { return (double)t * TB.numer / TB.denom; }
static uint64_t now_t(void) { return mach_absolute_time(); }
static void sleep_until(uint64_t t) { mach_wait_until(t); }
static void set_rt(double period_ns) {
    thread_time_constraint_policy_data_t p;
    p.period = (uint32_t)ns2t(period_ns);
    p.computation = (uint32_t)ns2t(100000.0);
    p.constraint = (uint32_t)ns2t(period_ns * 0.75);
    p.preemptible = 1;
    kern_return_t kr = thread_policy_set(mach_thread_self(), THREAD_TIME_CONSTRAINT_POLICY,
                                         (thread_policy_t)&p, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
    if (kr != KERN_SUCCESS) fprintf(stderr, "ATENTIE: nu am putut seta politica real-time (%d)\n", kr);
}
#else
static uint64_t ns2t(double ns) { return (uint64_t)ns; }
static double   t2ns(uint64_t t) { return (double)t; }
static uint64_t now_t(void) { struct timespec s; clock_gettime(CLOCK_MONOTONIC, &s); return (uint64_t)s.tv_sec * 1000000000ull + s.tv_nsec; }
static void sleep_until(uint64_t t) { struct timespec s = { (time_t)(t / 1000000000ull), (long)(t % 1000000000ull) }; clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &s, NULL); }
static void set_rt(double period_ns) { (void)period_ns; }
#endif

#define MAXTH 64
#define MAXEV_TH 20000
typedef struct { uint32_t k; float late_ms; int16_t cpu; uint8_t tid; } Ev;
static Ev   *EV[MAXTH];
static long  NEV[MAXTH];
static uint64_t T0, PERIOD;
static double DUR, THR, PER_NS;
static int NTH;
static uint64_t cycles_done[MAXTH];

static void *worker(void *arg) {
    int id = (int)(long)arg;
    set_rt(PER_NS);
    uint64_t k = 1, deadline = T0 + PERIOD;
    for (;;) {
        sleep_until(deadline);
        uint64_t t = now_t();
        double late = t > deadline ? t2ns(t - deadline) / 1e6 : 0.0;
        cycles_done[id]++;
        if (late >= THR && NEV[id] < MAXEV_TH) {
            Ev *e = &EV[id][NEV[id]++];
            e->k = (uint32_t)k; e->late_ms = (float)late; e->cpu = (int16_t)cur_cpu(); e->tid = (uint8_t)id;
        }
        if (t2ns(t - T0) / 1e9 >= DUR) break;
        /* urmatorul punct al grilei comune, strict dupa acum (sare ciclurile pierdute) */
        k++; deadline = T0 + k * PERIOD;
        while (deadline <= t) { k++; deadline = T0 + k * PERIOD; }
    }
    return NULL;
}

static int cmpev(const void *a, const void *b) {
    const Ev *x = a, *y = b;
    if (x->k != y->k) return x->k < y->k ? -1 : 1;
    return (int)x->tid - (int)y->tid;
}
static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }

int main(int argc, char **argv) {
    DUR = argc > 1 ? atof(argv[1]) : 120.0;
    THR = argc > 2 ? atof(argv[2]) : 1.0;
    long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
    NTH = argc > 3 ? atoi(argv[3]) : (int)ncpu;
    double per_us = argc > 4 ? atof(argv[4]) : 1333.0;
    if (NTH < 1) NTH = 1;
    if (NTH > MAXTH) NTH = MAXTH;
#ifdef __APPLE__
    mach_timebase_info(&TB);
#endif
    PER_NS = per_us * 1000.0;
    PERIOD = ns2t(PER_NS);
    pthread_t th[MAXTH];
    for (int i = 0; i < NTH; i++) EV[i] = malloc(sizeof(Ev) * MAXEV_TH);
    T0 = now_t() + ns2t(300e6);
    struct timespec rt0; clock_gettime(CLOCK_REALTIME, &rt0);
    double wall0 = rt0.tv_sec + rt0.tv_nsec / 1e9 + 0.3;
    printf("rtjitter-mt: %.0f s, prag %.2f ms, %d fire (CPU logice: %ld), perioada %.0f us. Pornit la %s", DUR, THR, NTH, ncpu, per_us, ctime(&rt0.tv_sec));
    fflush(stdout);
    for (int i = 0; i < NTH; i++) pthread_create(&th[i], NULL, worker, (void *)(long)i);
    for (int i = 0; i < NTH; i++) pthread_join(th[i], NULL);

    /* aduna toate evenimentele, grupeaza dupa k (pauze apropiate <= 8 cicluri ~ 10 ms) */
    long total = 0; for (int i = 0; i < NTH; i++) total += NEV[i];
    Ev *all = malloc(sizeof(Ev) * (total + 1)); long m = 0;
    for (int i = 0; i < NTH; i++) for (long j = 0; j < NEV[i]; j++) all[m++] = EV[i][j];
    qsort(all, m, sizeof(Ev), cmpev);
    printf("%-14s %9s %9s %-28s %s\n", "ora", "t(s)", "afectate", "nuclee (APIC id)", "max");
    long hist[MAXTH + 1]; memset(hist, 0, sizeof hist);
    double starts[8192]; int ns = 0; long nclusters = 0, big = 0;
    long i = 0;
    while (i < m) {
        long j = i; uint32_t lastk = all[i].k;
        while (j + 1 < m && all[j + 1].k - lastk <= 8) { j++; lastk = all[j].k; }
        uint64_t seen = 0; int cpus[MAXTH * 4]; int nc = 0; float mx = 0;
        for (long q = i; q <= j; q++) {
            seen |= 1ull << all[q].tid;
            if (all[q].late_ms > mx) mx = all[q].late_ms;
            int dup = 0; for (int z = 0; z < nc; z++) if (cpus[z] == all[q].cpu) dup = 1;
            if (!dup && nc < MAXTH * 4) cpus[nc++] = all[q].cpu;
        }
        int aff = 0; for (int z = 0; z < MAXTH; z++) if (seen >> z & 1) aff++;
        double el = (double)all[i].k * per_us / 1e6;
        double wt = wall0 + el; time_t ts = (time_t)wt; struct tm tmv; localtime_r(&ts, &tmv);
        char cs[200] = ""; int len = 0;
        for (int z = 0; z < nc && len < 150; z++) len += snprintf(cs + len, sizeof cs - len, "%d ", cpus[z]);
        if (mx >= 2.0) { printf("%02d:%02d:%02d.%03d %9.3f %6d/%-2d %-28s %.3f ms\n", tmv.tm_hour, tmv.tm_min, tmv.tm_sec, (int)((wt - ts) * 1000), el, aff, NTH, cs, mx);
                         big++; if (ns < 8192) starts[ns++] = el; }
        hist[aff]++; nclusters++;
        i = j + 1;
    }
    uint64_t cyc = 0; for (int z = 0; z < NTH; z++) cyc += cycles_done[z];
    printf("\n== rezumat ==\nfire: %d | cicluri totale: %llu | grupuri de pauze >=%.1f ms: %ld\n",
           NTH, (unsigned long long)cyc, THR, nclusters);
    printf("grupuri cu pauza >=2 ms: %ld\n", big);
    printf("cate fire au fost afectate la fiecare grup (toate pragurile):\n");
    for (int z = 1; z <= NTH; z++) if (hist[z]) printf("  %2d din %d fire: %ld grupuri\n", z, NTH, hist[z]);
    if (ns >= 2) {
        double iv[8192]; for (int z = 1; z < ns; z++) iv[z - 1] = starts[z] - starts[z - 1];
        qsort(iv, ns - 1, sizeof(double), cmpd);
        printf("interval median intre pauzele >=2 ms: %.2f s\n", iv[(ns - 1) / 2]);
    }
    return 0;
}
