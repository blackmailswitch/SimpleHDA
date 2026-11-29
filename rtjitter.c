/*
 * rtjitter.c - masoara intarzierea de trezire a unui thread real-time, ca IO thread-ul audio.
 * Nu foloseste audio. Pornesti video in Safari si vezi daca apar intarzieri de ~3-4 ms.
 *
 *   clang -O2 -o rtjitter rtjitter.c
 *   ./rtjitter [secunde=120] [prag_ms=1.0] [perioada_us=1333]
 *
 * perioada 1333 us = 128 cadre la 96 kHz (cum cere Safari pe Sequoia).
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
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

#define MAXEV 200000
static double ev_t[MAXEV], ev_late[MAXEV];

static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }

int main(int argc, char **argv) {
    double dur = argc > 1 ? atof(argv[1]) : 120.0;
    double thr = argc > 2 ? atof(argv[2]) : 1.0;
    double per_us = argc > 3 ? atof(argv[3]) : 1333.0;
#ifdef __APPLE__
    mach_timebase_info(&TB);
#endif
    set_rt(per_us * 1000.0);
    uint64_t period = ns2t(per_us * 1000.0), start = now_t(), deadline = start + period;
    uint64_t cycles = 0, n = 0, c05 = 0, c1 = 0, c2 = 0, c3 = 0;
    double maxlate = 0;
    struct timespec rt0; clock_gettime(CLOCK_REALTIME, &rt0);
    printf("rtjitter: %.0f s, prag %.2f ms, perioada %.0f us. Pornit la %s", dur, thr, per_us, ctime(&rt0.tv_sec));
    printf("%-14s %10s %10s\n", "ora", "t(s)", "intarziere");
    for (;;) {
        sleep_until(deadline);
        uint64_t t = now_t();
        double late = t > deadline ? t2ns(t - deadline) / 1e6 : 0.0;
        double el = t2ns(t - start) / 1e9;
        cycles++;
        if (late >= 0.5) c05++;
        if (late >= 1) c1++;
        if (late >= 2) c2++;
        if (late >= 3) c3++;
        if (late > maxlate) maxlate = late;
        if (late >= thr) {
            if (n < MAXEV) { ev_t[n] = el; ev_late[n] = late; }
            n++;
            struct timespec w; clock_gettime(CLOCK_REALTIME, &w);
            struct tm tmv; localtime_r(&w.tv_sec, &tmv);
            printf("%02d:%02d:%02d.%03ld  %9.3f  %8.3f ms\n", tmv.tm_hour, tmv.tm_min, tmv.tm_sec, w.tv_nsec / 1000000, el, late);
            fflush(stdout);
        }
        deadline += period;
        if (t > deadline) deadline = t + period;   /* sare ciclurile pierdute, ca IO thread-ul audio */
        if (el >= dur) break;
    }
    printf("\n== rezumat ==\ncicluri: %llu | >=0.5ms: %llu | >=1ms: %llu | >=2ms: %llu | >=3ms: %llu | maxim: %.3f ms\n",
           (unsigned long long)cycles, (unsigned long long)c05, (unsigned long long)c1, (unsigned long long)c2, (unsigned long long)c3, maxlate);
    /* intervale intre evenimentele >= 2 ms (cadenta) */
    double big[4096]; int m = 0;
    for (uint64_t i = 0; i < n && i < MAXEV && m < 4096; i++) if (ev_late[i] >= 2.0) big[m++] = ev_t[i];
    if (m >= 2) {
        double iv[4096];
        for (int i = 1; i < m; i++) iv[i - 1] = big[i] - big[i - 1];
        qsort(iv, m - 1, sizeof(double), cmpd);
        printf("evenimente >=2ms: %d | interval median: %.2f s | min %.2f | max %.2f\n", m, iv[(m - 1) / 2], iv[0], iv[m - 2]);
        printf("intervale (s):");
        for (int i = 1; i < m && i < 41; i++) printf(" %.2f", big[i] - big[i - 1]);
        printf("\n");
    } else printf("evenimente >=2ms: %d\n", m);
    return 0;
}
