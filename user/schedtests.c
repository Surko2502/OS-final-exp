// Comprehensive tests for the hierarchical scheduler (scheme B).
//
// Run with a single CPU so all workers compete for one core:
//     make qemu CPUS=1
//     schedtests
//
// Each scenario forks a few CPU-bound workers that report how many rounds
// of a fixed loop they completed in a fixed wall-clock window, then judges
// the scheduler against the expected shares.  Because every worker runs
// the same loop body, a worker's share of the total rounds is its share of
// CPU.  All workers share one start epoch, so phase boundaries align.
//
// schedtest.c complements this with the fair->rt up-switch; here the
// missing points are covered: rt priority ordering, rt round-robin, rt
// wake-time preemption, class coexistence, fair equal weights, idle
// starvation/alone, the rt->idle down-switch, and syscall error handling.

#include "kernel/types.h"
#include "kernel/stat.h"
#include "user/user.h"

#define MAXW 4
#define DUR  30

// A volatile sink stops the compiler folding the inner loop away, so
// workers really stay in user mode and the tick accounting sees them.
static volatile uint64 sink;

// Shared state for the generic single-phase runner (fork copies it).
static uint g_t0;
static uint g_dur;
static int g_fd;
static int g_idx;
struct wcfg { int policy; int prio; };
static struct wcfg g_cfg[MAXW];

// CPU-bound work for `dur` ticks measured from `start`.
static uint64
burn(uint start, uint dur)
{
  uint64 rounds = 0;

  while (uptime() - start < dur) {
    for (int i = 0; i < 100000; i++)
      sink += i * 3 + 1;
    rounds++;
  }
  return rounds;
}

struct res { int id; uint64 rounds; };

// The parent sets each child's policy right after fork, before the child
// can run.  A child that instead set its own policy on first run would
// race: the first child to become rt would starve the still-fair
// siblings, so they would never reach their sched_setscheduler() call.
static void
child(void)
{
  struct res r;

  r.id = g_idx;
  r.rounds = burn(g_t0, g_dur);
  write(g_fd, &r, sizeof(r));
  exit(0);
}

// Fork nw workers, let them run DUR ticks, collect rounds[i].
// Returns 0 on success.
static int
run(int nw, struct wcfg *cfg, uint64 *rounds)
{
  int fd[2], i;

  if (pipe(fd) < 0)
    return -1;
  for (i = 0; i < nw; i++)
    g_cfg[i] = cfg[i];
  g_fd = fd[1];
  g_t0 = uptime();
  g_dur = DUR;
  for (i = 0; i < nw; i++) {
    int pid;

    g_idx = i;
    if ((pid = fork()) == 0)
      child();
    // Configure the child from the parent: it must not run before its
    // policy is set, or an rt child would starve its fair siblings.
    sched_setscheduler(pid, cfg[i].policy, cfg[i].prio);
  }
  close(fd[1]);
  for (i = 0; i < nw; i++)
    wait(0);

  struct res rs[MAXW];
  int got = 0, want = nw * (int)sizeof(struct res);
  while (got < want) {
    int r = read(fd[0], (char *)rs + got, want - got);
    if (r <= 0)
      break;
    got += r;
  }
  close(fd[0]);
  if (got != want)
    return -1;
  for (i = 0; i < nw; i++) {
    if (rs[i].id < 0 || rs[i].id >= nw)
      return -1;
    rounds[rs[i].id] = rs[i].rounds;
  }
  return 0;
}

static int
pct(uint64 part, uint64 total)
{
  if (total == 0)
    return 0;
  return (int)(part * 100 / total);
}

static int npass, ntotal;

static void
report(const char *name, int ok)
{
  ntotal++;
  if (ok)
    npass++;
  printf("  [%s] %s\n", ok ? "PASS" : "FAIL", name);
}

// Two-phase result, for scenarios with a mid-window transition.
struct res2 { int id; uint64 c1; uint64 c2; };

static int
read2(int fd, struct res2 *rs, int n)
{
  int got = 0, want = n * (int)sizeof(struct res2);

  while (got < want) {
    int r = read(fd, (char *)rs + got, want - got);
    if (r <= 0)
      break;
    got += r;
  }
  return got == want ? 0 : -1;
}

// 1. rt: higher priority preempts lower priority (both rt, both runnable).
static void
t_rt_priority(void)
{
  struct wcfg c[2] = {{SCHED_RT, 90}, {SCHED_RT, 10}};
  uint64 r[2];

  if (run(2, c, r) < 0) { report("rt: prio 90 preempts prio 10", 0); return; }
  int hi = pct(r[0], r[0] + r[1]);
  int lo = pct(r[1], r[0] + r[1]);
  printf("      rt90=%d%% rt10=%d%%\n", hi, lo);
  report("rt: prio 90 preempts prio 10", hi >= 90 && lo <= 10);
}

// 2. rt: equal priorities share the CPU round-robin.
static void
t_rt_roundrobin(void)
{
  struct wcfg c[3] = {{SCHED_RT, 50}, {SCHED_RT, 50}, {SCHED_RT, 50}};
  uint64 r[3];
  int s[3], ok = 1, i;

  if (run(3, c, r) < 0) { report("rt: equal prio round-robin", 0); return; }
  for (i = 0; i < 3; i++) {
    s[i] = pct(r[i], r[0] + r[1] + r[2]);
    if (s[i] < 20 || s[i] > 47)
      ok = 0;
  }
  printf("      shares=%d%% %d%% %d%%\n", s[0], s[1], s[2]);
  report("rt: equal prio round-robin", ok);
}

// 3. rt: a sleeping higher-prio rt preempts a running lower-prio rt.
//    worker0 (rt10) burns both phases; worker1 (rt90) sleeps phase 1.
static void
t_rt_wake_preempt(void)
{
  int fd[2], pids[2];
  uint64 c[2][2];

  if (pipe(fd) < 0) { report("rt: wake-time preemption", 0); return; }
  uint t0 = uptime();

  if ((pids[0] = fork()) == 0) {
    struct res2 r;
    r.id = 0;
    r.c1 = burn(t0, DUR);
    r.c2 = burn(t0, 2 * DUR);
    write(fd[1], &r, sizeof(r));
    exit(0);
  }
  sched_setscheduler(pids[0], SCHED_RT, 10); // before the child runs
  if ((pids[1] = fork()) == 0) {
    struct res2 r;
    r.id = 1;
    r.c1 = 0;
    pause(DUR); // sleep the whole first phase
    r.c2 = burn(t0, 2 * DUR);
    write(fd[1], &r, sizeof(r));
    exit(0);
  }
  sched_setscheduler(pids[1], SCHED_RT, 90); // before the child runs
  close(fd[1]);
  wait(0);
  wait(0);

  struct res2 rs[2];
  if (read2(fd[0], rs, 2) < 0) { close(fd[0]); report("rt: wake-time preemption", 0); return; }
  close(fd[0]);
  c[rs[0].id][0] = rs[0].c1; c[rs[0].id][1] = rs[0].c2;
  c[rs[1].id][0] = rs[1].c1; c[rs[1].id][1] = rs[1].c2;

  int a1 = pct(c[0][0], c[0][0] + c[1][0]); // worker0's phase1 share
  int b2 = pct(c[1][1], c[0][1] + c[1][1]); // worker1's phase2 share
  printf("      phase1 rt10=%d%%  phase2 rt90=%d%%\n", a1, b2);
  report("rt: waking higher prio preempts running lower",
         a1 >= 85 && b2 >= 85);
}

// 4. Coexistence: rt > fair > idle in a single window.
static void
t_class_order(void)
{
  struct wcfg c[3] = {{SCHED_RT, 50}, {SCHED_FAIR, 100}, {SCHED_IDLE, 0}};
  uint64 r[3];

  if (run(3, c, r) < 0) { report("class order: rt>fair>idle", 0); return; }
  int rt = pct(r[0], r[0] + r[1] + r[2]);
  int fair = pct(r[1], r[0] + r[1] + r[2]);
  int idle = pct(r[2], r[0] + r[1] + r[2]);
  printf("      rt=%d%% fair=%d%% idle=%d%%\n", rt, fair, idle);
  report("class order: rt>fair>idle", rt >= 85 && fair <= 10 && idle <= 10);
}

// 5. fair: equal weights split the CPU equally (CFS fairness).
static void
t_fair_equal(void)
{
  struct wcfg c[3] = {{SCHED_FAIR, 50}, {SCHED_FAIR, 50}, {SCHED_FAIR, 50}};
  uint64 r[3];
  int s[3], ok = 1, i;

  if (run(3, c, r) < 0) { report("fair: equal weight -> equal share", 0); return; }
  for (i = 0; i < 3; i++) {
    s[i] = pct(r[i], r[0] + r[1] + r[2]);
    if (s[i] < 20 || s[i] > 47)
      ok = 0;
  }
  printf("      shares=%d%% %d%% %d%%\n", s[0], s[1], s[2]);
  report("fair: equal weight -> equal share", ok);
}

// 6. fair: weights 100:25 give about 4:1 CPU.
static void
t_fair_weighted(void)
{
  struct wcfg c[2] = {{SCHED_FAIR, 100}, {SCHED_FAIR, 25}};
  uint64 r[2];

  if (run(2, c, r) < 0) { report("fair: weight 100:25 ~= 4:1", 0); return; }
  int hi = pct(r[0], r[0] + r[1]);
  int lo = pct(r[1], r[0] + r[1]);
  printf("      w100=%d%% w25=%d%%\n", hi, lo);
  report("fair: weight 100:25 ~= 4:1", hi >= 65 && hi <= 92 && lo >= 8 && lo <= 35);
}

// 7. idle: gets nothing while a fair process is runnable.
static void
t_idle_starved(void)
{
  struct wcfg c[2] = {{SCHED_FAIR, 100}, {SCHED_IDLE, 0}};
  uint64 r[2];

  if (run(2, c, r) < 0) { report("idle: starved when fair runnable", 0); return; }
  int fair = pct(r[0], r[0] + r[1]);
  int idle = pct(r[1], r[0] + r[1]);
  printf("      fair=%d%% idle=%d%%\n", fair, idle);
  report("idle: starved when fair runnable", fair >= 90 && idle <= 10);
}

// 8. idle: runs when it is the only runnable task.
static void
t_idle_alone(void)
{
  struct wcfg c[1] = {{SCHED_IDLE, 0}};
  uint64 r[1];

  if (run(1, c, r) < 0) { report("idle: runs when nothing else", 0); return; }
  printf("      idle rounds=%d\n", (int)r[0]);
  report("idle: runs when nothing else", r[0] > 0);
}

// 9. Dynamic switch: rt -> idle mid-run releases the CPU.
static void
t_switch_rt_to_idle(void)
{
  int fd[2], pids[2];
  uint64 c[2][2];

  if (pipe(fd) < 0) { report("switch: rt->idle releases CPU", 0); return; }
  uint t0 = uptime();

  if ((pids[0] = fork()) == 0) {
    struct res2 r;
    r.id = 0;
    r.c1 = burn(t0, DUR);
    r.c2 = burn(t0, 2 * DUR);
    write(fd[1], &r, sizeof(r));
    exit(0);
  }
  sched_setscheduler(pids[0], SCHED_FAIR, 100); // before the child runs
  if ((pids[1] = fork()) == 0) {
    struct res2 r;
    r.id = 1;
    r.c1 = burn(t0, DUR);
    r.c2 = burn(t0, 2 * DUR);
    write(fd[1], &r, sizeof(r));
    exit(0);
  }
  sched_setscheduler(pids[1], SCHED_RT, 60); // before the child runs
  close(fd[1]);

  pause(DUR);
  sched_setscheduler(pids[1], SCHED_IDLE, 0); // demote worker1 at the boundary

  wait(0);
  wait(0);

  struct res2 rs[2];
  if (read2(fd[0], rs, 2) < 0) { close(fd[0]); report("switch: rt->idle releases CPU", 0); return; }
  close(fd[0]);
  c[rs[0].id][0] = rs[0].c1; c[rs[0].id][1] = rs[0].c2;
  c[rs[1].id][0] = rs[1].c1; c[rs[1].id][1] = rs[1].c2;

  uint64 t1 = c[0][0] + c[1][0];
  uint64 t2 = c[0][1] + c[1][1];
  int rt1 = pct(c[1][0], t1);    // worker1 (rt) share in phase1
  int fair2 = pct(c[0][1], t2);  // worker0 (fair) share in phase2
  int idle2 = pct(c[1][1], t2);  // worker1 (now idle) share in phase2
  printf("      phase1 rt=%d%% fair=%d%%  phase2 fair=%d%% idle=%d%%\n",
         rt1, 100 - rt1, fair2, idle2);
  report("switch: rt->idle releases CPU",
         rt1 >= 85 && fair2 >= 85 && idle2 <= 15);
}

// 10. Syscall argument checking.
static void
t_errors(void)
{
  int a = sched_setscheduler(999999, SCHED_RT, 50);   // no such pid
  int b = sched_setscheduler(getpid(), 99, 0);        // bad policy
  int c = sched_setscheduler(getpid(), SCHED_FAIR, 100); // valid
  int d = sched_setscheduler(getpid(), SCHED_RT, 0);  // valid edge

  printf("      badpid=%d badpolicy=%d valid=%d edge=%d\n", a, b, c, d);
  report("syscall: bad pid/policy -> -1, valid -> 0",
         a == -1 && b == -1 && c == 0 && d == 0);
}

int
main(void)
{
  // Run as the highest-priority rt task so that forking children and
  // switching their policies is never preempted by them.  A child worker
  // that is rt would otherwise preempt this fair parent and starve it,
  // preventing the remaining siblings from being forked and mid-run
  // switches from happening on time.  The scenarios only make progress
  // once this parent blocks in wait()/pause().
  sched_setscheduler(getpid(), SCHED_RT, 99);

  printf("sched tests (scheme B), %d ticks per phase\n", DUR);

  t_rt_priority();
  t_rt_roundrobin();
  t_rt_wake_preempt();
  t_class_order();
  t_fair_equal();
  t_fair_weighted();
  t_idle_starved();
  t_idle_alone();
  t_switch_rt_to_idle();
  t_errors();

  printf("Summary: %d/%d passed\n", npass, ntotal);
  exit(0);
}
