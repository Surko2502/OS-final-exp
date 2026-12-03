// Demonstrate the hierarchical scheduler (scheme B).
//
// Run with one CPU so that all workers compete for the same core:
//     make qemu CPUS=1
// Then type: schedtest
//
// Three workers run CPU-bound loops for two phases of 30 ticks each.
//   fair100 : SCHED_FAIR, weight 100
//   fair25  : SCHED_FAIR, weight 25, promoted to SCHED_RT at phase 2
//   idle    : SCHED_IDLE
//
// Phase 1: the fair workers should split the CPU about 4:1 and the idle
// worker should get almost nothing.
// Phase 2: fair25 is promoted to rt priority 60 and should take nearly
// all of the CPU, showing both dynamic class switching and preemption.

#include "kernel/types.h"
#include "kernel/stat.h"
#include "user/user.h"

#define PHASE_TICKS 30

// A volatile sink keeps the compiler from folding the inner loop away,
// so workers really spend their time in user mode, not in uptime().
static volatile uint64 burn_sink;

// CPU-bound work until uptime() - start reaches deadline.  Deadlines are
// absolute so that a worker which was not scheduled for a while does not
// restart its window when it finally runs.
static uint64
burn(uint start, uint deadline)
{
  uint64 rounds = 0;

  while (uptime() - start < deadline) {
    for (int i = 0; i < 100000; i++)
      burn_sink += i * 3 + 1;
    rounds++;
  }
  return rounds;
}

// One record per worker, written in a single write() so records from
// different workers cannot interleave in the pipe.
struct result {
  int id;
  uint64 c1;
  uint64 c2;
};

static void
worker(int fd, int id, int policy, int prio)
{
  uint start = uptime();
  struct result r;

  if (sched_setscheduler(getpid(), policy, prio) < 0) {
    printf("sched_setscheduler(%d, %d) failed\n", policy, prio);
    exit(1);
  }

  r.id = id;
  r.c1 = burn(start, PHASE_TICKS);
  r.c2 = burn(start, 2 * PHASE_TICKS);

  write(fd, &r, sizeof(r));
  exit(0);
}

static int
readfull(int fd, void *buf, int n)
{
  char *p = buf;
  int tot = 0, r;

  while (tot < n) {
    r = read(fd, p + tot, n - tot);
    if (r <= 0)
      break;
    tot += r;
  }
  return tot;
}

static int
share(uint64 part, uint64 total)
{
  if (total == 0)
    return 0;
  return (int)(part * 100 / total);
}

int
main(void)
{
  int fd[2], pids[3];
  struct result rs[3];
  uint64 c[3][2];
  uint64 t1, t2;
  int i;

  if (pipe(fd) < 0) {
    printf("pipe failed\n");
    exit(1);
  }

  // fair100, fair25 and an idle worker.
  if ((pids[0] = fork()) == 0) {
    close(fd[0]);
    worker(fd[1], 0, SCHED_FAIR, 100);
  }
  if ((pids[1] = fork()) == 0) {
    close(fd[0]);
    worker(fd[1], 1, SCHED_FAIR, 25);
  }
  if ((pids[2] = fork()) == 0) {
    close(fd[0]);
    worker(fd[1], 2, SCHED_IDLE, 0);
  }
  close(fd[1]);

  // Let phase 1 run, then promote the light fair worker to rt.
  pause(PHASE_TICKS);
  if (sched_setscheduler(pids[1], SCHED_RT, 60) < 0)
    printf("promote failed\n");

  for (i = 0; i < 3; i++)
    wait(0);

  if (readfull(fd[0], rs, (int)sizeof(rs)) != (int)sizeof(rs)) {
    printf("short read\n");
    exit(1);
  }
  close(fd[0]);

  for (i = 0; i < 3; i++) {
    if (rs[i].id < 0 || rs[i].id > 2) {
      printf("bad record\n");
      exit(1);
    }
    c[rs[i].id][0] = rs[i].c1;
    c[rs[i].id][1] = rs[i].c2;
  }

  t1 = c[0][0] + c[1][0] + c[2][0];
  t2 = c[0][1] + c[1][1] + c[2][1];

  printf("hierarchical scheduler demo, %d ticks per phase\n", PHASE_TICKS);
  printf("worker    phase1  phase2\n");
  printf("fair100   %d%%  %d%%\n", share(c[0][0], t1), share(c[0][1], t2));
  printf("fair25    %d%%  %d%%\n", share(c[1][0], t1), share(c[1][1], t2));
  printf("idle      %d%%  %d%%\n", share(c[2][0], t1), share(c[2][1], t2));
  printf("(phase2: fair25 is rt prio 60)\n");

  exit(0);
}
