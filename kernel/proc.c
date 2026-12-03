#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "riscv.h"
#include "spinlock.h"
#include "proc.h"
#include "defs.h"

struct cpu cpus[NCPU];

struct proc proc[NPROC];

// The runqueue for the hierarchical scheduler (see the commentary below
// allocpid()).  Declared here so procinit() can initialize its lock.
struct rq {
  struct spinlock lock;
  struct proc *head[NCLASS];
  struct proc *tail[NCLASS];
  int nr[NCLASS];
  uint64 fair_floor; // monotonic lower bound on fair vruntime
};

static struct rq rq;

// Serializes sched_setscheduler() calls, so that two processes changing
// each other's policy cannot deadlock on each other's p->lock.
static struct spinlock sched_op_lock;

struct proc *initproc;

int nextpid = 1;
struct spinlock pid_lock;

extern void forkret(void);
static void freeproc(struct proc *p);

extern char trampoline[]; // trampoline.S

// helps ensure that wakeups of wait()ing
// parents are not lost. helps obey the
// memory model when using p->parent.
// must be acquired before any p->lock.
struct spinlock wait_lock;

// Allocate a page for each process's kernel stack.
// Map it high in memory, followed by an invalid
// guard page.
void
proc_mapstacks(pagetable_t kpgtbl)
{
  struct proc *p;

  for (p = proc; p < &proc[NPROC]; p++) {
    char *pa = kalloc();
    if (pa == 0)
      panic("kalloc");
    uint64 va = KSTACK((int)(p - proc));
    kvmmap(kpgtbl, va, (uint64)pa, PGSIZE, PTE_R | PTE_W);
  }
}

// initialize the proc table.
void
procinit(void)
{
  struct proc *p;

  initlock(&pid_lock, "nextpid");
  initlock(&wait_lock, "wait_lock");
  initlock(&rq.lock, "rq");
  initlock(&sched_op_lock, "sched_op");
  for (p = proc; p < &proc[NPROC]; p++) {
    initlock(&p->lock, "proc");
    p->state = UNUSED;
    p->kstack = KSTACK((int)(p - proc));
  }
}

// Must be called with interrupts disabled,
// to prevent race with process being moved
// to a different CPU.
int
cpuid()
{
  int id = r_tp();
  return id;
}

// Return this CPU's cpu struct.
// Interrupts must be disabled.
struct cpu *
mycpu(void)
{
  int id = cpuid();
  struct cpu *c = &cpus[id];
  return c;
}

// Return the current struct proc *, or zero if none.
struct proc *
myproc(void)
{
  push_off();
  struct cpu *c = mycpu();
  struct proc *p = c->proc;
  pop_off();
  return p;
}

int
allocpid()
{
  int pid;

  acquire(&pid_lock);
  pid = nextpid;
  nextpid = nextpid + 1;
  release(&pid_lock);

  return pid;
}

// ---------------------------------------------------------------------------
// Scheduler (scheme B: hierarchical scheduling classes).
//
// Three classes are tried in order: rt > fair > idle.  xv6 has no idle
// process, so when all three queues are empty the scheduler waits for an
// interrupt (wfi), which is the idle class's behaviour.
//
// This is the single-core version: one global runqueue shared by all CPUs,
// so there is no per-CPU queue, no work stealing and no migration.  The
// class interface below is the same one a per-CPU version would use.
//
// Locking: rq.lock protects queue membership and the scheduling fields.
// A caller that changes p->state holds p->lock and then takes rq.lock.
// The scheduler peeks under rq.lock, drops it, then takes p->lock and
// re-checks.  Lock order is p->lock -> rq.lock, never the reverse.
// ---------------------------------------------------------------------------

// Insert p after prev (prev == 0 means at the head of its class queue).
// rq.lock must be held.
static void
rq_insert(struct proc *prev, struct proc *p)
{
  int q = p->policy;

  p->rq_prev = prev;
  if (prev) {
    p->rq_next = prev->rq_next;
    prev->rq_next = p;
  } else {
    p->rq_next = rq.head[q];
    rq.head[q] = p;
  }
  if (p->rq_next)
    p->rq_next->rq_prev = p;
  else
    rq.tail[q] = p;
  p->on_rq = 1;
  rq.nr[q]++;
}

// Remove p from its class queue, if it is on one.  rq.lock must be held.
static void
rq_detach(struct proc *p)
{
  int q = p->policy;

  if (!p->on_rq)
    return;
  if (p->rq_prev)
    p->rq_prev->rq_next = p->rq_next;
  else
    rq.head[q] = p->rq_next;
  if (p->rq_next)
    p->rq_next->rq_prev = p->rq_prev;
  else
    rq.tail[q] = p->rq_prev;
  p->rq_prev = p->rq_next = 0;
  p->on_rq = 0;
  rq.nr[q]--;
}

// Lower bound for a fair process entering the runqueue.  It is the
// smallest vruntime in the fair queue, but never moves backwards: while a
// single fair process is running the queue is empty, and returning 0
// would hand a new process a huge unfair credit.  rq.lock must be held.
static uint64
fair_min_vruntime(void)
{
  struct proc *p;
  uint64 min = 0;
  int found = 0;

  for (p = rq.head[SCHED_FAIR]; p; p = p->rq_next) {
    if (!found || p->vruntime < min) {
      min = p->vruntime;
      found = 1;
    }
  }
  if (found && min > rq.fair_floor)
    rq.fair_floor = min;
  return rq.fair_floor;
}

// Class operations.  The runqueue lock is held by the caller.
// pick_next only peeks; the scheduler detaches the chosen process after
// taking p->lock and re-checking its state.

// Give a fair process that enters the runqueue from outside (new process,
// wakeup, class switch) the current minimum vruntime, so a stale small
// value cannot let it monopolise the CPU.  rq.lock must be held.
//
// This must NOT be called when a process yields: its accumulated
// vruntime is exactly what enforces the weighted CPU share, and boosting
// it on every yield would flatten the weights into plain round-robin.
static void
fair_boost(struct proc *p)
{
  uint64 min = fair_min_vruntime();

  if (p->vruntime < min)
    p->vruntime = min;
}

static void
enqueue_fair(struct proc *p)
{
  rq_insert(rq.tail[SCHED_FAIR], p);
}

static void
enqueue_rt(struct proc *p)
{
  struct proc *cur = rq.head[SCHED_RT], *prev = 0;

  // Queue is sorted by descending priority; FIFO among equal priorities.
  while (cur && cur->rt_prio >= p->rt_prio) {
    prev = cur;
    cur = cur->rq_next;
  }
  rq_insert(prev, p);
}

static void
enqueue_idle(struct proc *p)
{
  rq_insert(rq.tail[SCHED_IDLE], p);
}

static void
dequeue_proc(struct proc *p)
{
  rq_detach(p);
}

static struct proc *
pick_rt(void)
{
  return rq.head[SCHED_RT];
}

static struct proc *
pick_fair(void)
{
  struct proc *p, *best = 0;

  for (p = rq.head[SCHED_FAIR]; p; p = p->rq_next)
    if (best == 0 || p->vruntime < best->vruntime)
      best = p;
  return best;
}

static struct proc *
pick_idle(void)
{
  return rq.head[SCHED_IDLE];
}

// Return nonzero if the current process should give up the CPU.
static int
tick_rt(struct proc *p)
{
  int resched = 0;

  if (--p->slice <= 0) {
    p->slice = RT_SLICE_TICKS;
    resched = 1; // rotate among equal-priority rt processes
  }
  if (rq.head[SCHED_RT] && rq.head[SCHED_RT]->rt_prio > p->rt_prio)
    resched = 1; // a more urgent rt process became runnable
  return resched;
}

static int
tick_fair(struct proc *p)
{
  int w = p->weight > 0 ? p->weight : FAIR_DEFAULT_WEIGHT;

  // vruntime += 1 * (100 / weight); heavier processes accumulate slower.
  p->vruntime += 100 / w;
  return 1; // let pick_fair() choose the minimum every tick
}

static int
tick_idle(struct proc *p)
{
  return rq.head[SCHED_RT] != 0 || rq.head[SCHED_FAIR] != 0;
}

struct sched_class {
  const char *name;
  void (*enqueue)(struct proc *);
  void (*dequeue)(struct proc *);
  struct proc *(*pick_next)(void);
  int (*task_tick)(struct proc *);
};

static struct sched_class rt_sched_class = {
    "rt", enqueue_rt, dequeue_proc, pick_rt, tick_rt};
static struct sched_class fair_sched_class = {
    "fair", enqueue_fair, dequeue_proc, pick_fair, tick_fair};
static struct sched_class idle_sched_class = {
    "idle", enqueue_idle, dequeue_proc, pick_idle, tick_idle};

// Called from usertrap() on every timer interrupt.
void
sched_tick(void)
{
  struct proc *p = myproc();
  int resched;

  if (p == 0)
    return;

  acquire(&rq.lock);
  resched = p->sclass->task_tick(p);
  // Any runnable rt process preempts fair and idle.
  if (p->policy != SCHED_RT && rq.head[SCHED_RT])
    resched = 1;
  release(&rq.lock);

  if (resched)
    yield();
}

// Change pid's scheduling policy.  prio is the weight (1..100) for
// SCHED_FAIR and the rt priority (0..99) for SCHED_RT; it is ignored for
// SCHED_IDLE.  Returns 0 on success, -1 on failure.
int
sched_setscheduler(int pid, int policy, int prio)
{
  struct proc *p;

  if (policy < SCHED_IDLE || policy > SCHED_RT)
    return -1;

  acquire(&sched_op_lock);
  for (p = proc; p < &proc[NPROC]; p++) {
    acquire(&p->lock);
    if (p->state == UNUSED || p->pid != pid) {
      release(&p->lock);
      continue;
    }

    acquire(&rq.lock);
    rq_detach(p); // a running process is not queued; harmless
    p->policy = policy;
    switch (policy) {
    case SCHED_RT:
      if (prio < 0)
        prio = 0;
      if (prio > 99)
        prio = 99;
      p->rt_prio = prio;
      p->slice = RT_SLICE_TICKS;
      p->sclass = &rt_sched_class;
      break;
    case SCHED_FAIR:
      if (prio < 1)
        prio = 1;
      if (prio > 100)
        prio = 100;
      p->weight = prio;
      p->sclass = &fair_sched_class;
      break;
    default:
      p->sclass = &idle_sched_class;
      break;
    }
    if (p->policy == SCHED_FAIR)
      fair_boost(p);
    if (p->state == RUNNABLE)
      p->sclass->enqueue(p);
    release(&rq.lock);
    release(&p->lock);
    release(&sched_op_lock);
    return 0;
  }
  release(&sched_op_lock);
  return -1;
}

// Look in the process table for an UNUSED proc.
// If found, initialize state required to run in the kernel,
// and return with p->lock held.
// If there are no free procs, or a memory allocation fails, return 0.
static struct proc *
allocproc(void)
{
  struct proc *p;

  for (p = proc; p < &proc[NPROC]; p++) {
    acquire(&p->lock);
    if (p->state == UNUSED) {
      goto found;
    } else {
      release(&p->lock);
    }
  }
  return 0;

found:
  p->pid = allocpid();
  p->state = USED;

  // Default scheduling policy: fair class, medium weight.
  p->policy = SCHED_FAIR;
  p->sclass = &fair_sched_class;
  p->weight = FAIR_DEFAULT_WEIGHT;
  p->rt_prio = RT_DEFAULT_PRIO;
  p->slice = RT_SLICE_TICKS;
  p->vruntime = 0;
  p->on_rq = 0;
  p->rq_prev = p->rq_next = 0;
  p->last_cpu = cpuid();

  // Start at the queue's current minimum vruntime, not at zero, so a
  // new process cannot monopolise the CPU with a huge unfair credit.
  acquire(&rq.lock);
  fair_boost(p);
  release(&rq.lock);

  // Allocate a trapframe page.
  if ((p->trapframe = (struct trapframe *)kalloc()) == 0) {
    freeproc(p);
    release(&p->lock);
    return 0;
  }

  // An empty user page table.
  p->pagetable = proc_pagetable(p);
  if (p->pagetable == 0) {
    freeproc(p);
    release(&p->lock);
    return 0;
  }

  // Set up new context to start executing at forkret,
  // which returns to user space.
  memset(&p->context, 0, sizeof(p->context));
  p->context.ra = (uint64)forkret;
  p->context.sp = p->kstack + PGSIZE;

  return p;
}

// free a proc structure and the data hanging from it,
// including user pages.
// p->lock must be held.
static void
freeproc(struct proc *p)
{
  if (p->on_rq) {
    acquire(&rq.lock);
    rq_detach(p);
    release(&rq.lock);
  }
  if (p->trapframe)
    kfree((void *)p->trapframe);
  p->trapframe = 0;
  if (p->pagetable)
    proc_freepagetable(p->pagetable, p->sz);
  p->pagetable = 0;
  p->sz = 0;
  p->pid = 0;
  p->name[0] = 0;
  p->chan = 0;
  p->killed = 0;
  p->xstate = 0;
  p->state = UNUSED;
}

// Create a user page table for a given process, with no user memory,
// but with trampoline and trapframe pages.
pagetable_t
proc_pagetable(struct proc *p)
{
  pagetable_t pagetable;

  // An empty page table.
  pagetable = uvmcreate();
  if (pagetable == 0)
    return 0;

  // map the trampoline code (for system call return)
  // at the highest user virtual address.
  // only the supervisor uses it, on the way
  // to/from user space, so not PTE_U.
  if (mappages(pagetable, TRAMPOLINE, PGSIZE, (uint64)trampoline,
               PTE_R | PTE_X) < 0) {
    uvmfree(pagetable, 0);
    return 0;
  }

  // map the trapframe page just below the trampoline page, for
  // trampoline.S.
  if (mappages(pagetable, TRAPFRAME, PGSIZE, (uint64)(p->trapframe),
               PTE_R | PTE_W) < 0) {
    uvmunmap(pagetable, TRAMPOLINE, 1, 0);
    uvmfree(pagetable, 0);
    return 0;
  }

  return pagetable;
}

// Free a process's page table, and free the
// physical memory it refers to.
void
proc_freepagetable(pagetable_t pagetable, uint64 sz)
{
  uvmunmap(pagetable, TRAMPOLINE, 1, 0);
  uvmunmap(pagetable, TRAPFRAME, 1, 0);
  uvmfree(pagetable, sz);
}

// Set up first user process.
void
userinit(void)
{
  struct proc *p;

  p = allocproc();
  initproc = p;

  p->cwd = namei("/");

  p->state = RUNNABLE;
  acquire(&rq.lock);
  p->sclass->enqueue(p);
  release(&rq.lock);

  release(&p->lock);
}

// Grow or shrink user memory by n bytes.
// Return 0 on success, -1 on failure.
int
growproc(int n)
{
  uint64 sz;
  struct proc *p = myproc();

  sz = p->sz;
  if (n > 0) {
    if (sz + n > TRAPFRAME) {
      return -1;
    }
    if ((sz = uvmalloc(p->pagetable, sz, sz + n, PTE_W)) == 0) {
      return -1;
    }
  } else if (n < 0) {
    sz = uvmdealloc(p->pagetable, sz, sz + n);
  }
  p->sz = sz;
  return 0;
}

// Create a new process, copying the parent.
// Sets up child kernel stack to return as if from fork() system call.
int
kfork(void)
{
  int i, pid;
  struct proc *np;
  struct proc *p = myproc();

  // Allocate process.
  if ((np = allocproc()) == 0) {
    return -1;
  }

  // Copy user memory from parent to child.
  if (uvmcopy(p->pagetable, np->pagetable, p->sz) < 0) {
    freeproc(np);
    release(&np->lock);
    return -1;
  }
  np->sz = p->sz;

  // copy saved user registers.
  *(np->trapframe) = *(p->trapframe);

  // Cause fork to return 0 in the child.
  np->trapframe->a0 = 0;

  // increment reference counts on open file descriptors.
  for (i = 0; i < NOFILE; i++)
    if (p->ofile[i])
      np->ofile[i] = filedup(p->ofile[i]);
  np->cwd = idup(p->cwd);

  safestrcpy(np->name, p->name, sizeof(p->name));

  pid = np->pid;

  release(&np->lock);

  acquire(&wait_lock);
  np->parent = p;
  release(&wait_lock);

  acquire(&np->lock);
  np->state = RUNNABLE;
  acquire(&rq.lock);
  np->sclass->enqueue(np);
  release(&rq.lock);
  release(&np->lock);

  return pid;
}

// Pass p's abandoned children to init.
// Caller must hold wait_lock.
void
reparent(struct proc *p)
{
  struct proc *pp;

  for (pp = proc; pp < &proc[NPROC]; pp++) {
    if (pp->parent == p) {
      pp->parent = initproc;
      wakeup(initproc);
    }
  }
}

// Exit the current process.  Does not return.
// An exited process remains in the zombie state
// until its parent calls wait().
void
kexit(int status)
{
  struct proc *p = myproc();

  if (p == initproc)
    panic("init exiting");

  // Close all open files.
  for (int fd = 0; fd < NOFILE; fd++) {
    if (p->ofile[fd]) {
      struct file *f = p->ofile[fd];
      fileclose(f);
      p->ofile[fd] = 0;
    }
  }

  begin_op();
  iput(p->cwd);
  end_op();
  p->cwd = 0;

  acquire(&wait_lock);

  // Give any children to init.
  reparent(p);

  // Parent might be sleeping in wait().
  wakeup(p->parent);

  acquire(&p->lock);

  p->xstate = status;
  p->state = ZOMBIE;

  release(&wait_lock);

  // Jump into the scheduler, never to return.
  sched();
  panic("zombie exit");
}

// Wait for a child process to exit and return its pid.
// Return -1 if this process has no children.
int
kwait(uint64 addr)
{
  struct proc *pp;
  int havekids, pid;
  struct proc *p = myproc();

  acquire(&wait_lock);

  for (;;) {
    // Scan through table looking for exited children.
    havekids = 0;
    for (pp = proc; pp < &proc[NPROC]; pp++) {
      if (pp->parent == p) {
        // make sure the child isn't still in exit() or swtch().
        acquire(&pp->lock);

        havekids = 1;
        if (pp->state == ZOMBIE) {
          // Found one.
          pid = pp->pid;
          if (addr != 0 &&
              copyout(p->pagetable, p->sz, addr, (char *)&pp->xstate,
                      sizeof(pp->xstate)) < 0) {
            release(&pp->lock);
            release(&wait_lock);
            return -1;
          }
          pp->parent = 0;
          freeproc(pp);
          release(&pp->lock);
          release(&wait_lock);
          return pid;
        }
        release(&pp->lock);
      }
    }

    // No point waiting if we don't have any children.
    if (!havekids || killed(p)) {
      release(&wait_lock);
      return -1;
    }

    // Wait for a child to exit.
    sleep_prepare(p); //DOC: wait-sleep
    release(&wait_lock);
    sleep();
    acquire(&wait_lock);
  }
}

// Per-CPU process scheduler.
// Each CPU calls scheduler() after setting itself up.
// Scheduler never returns.  It loops, doing:
//  - choose a process to run.
//  - swtch to start running that process.
//  - eventually that process transfers control
//    via swtch back to the scheduler.
void
scheduler(void)
{
  struct proc *p;
  struct cpu *c = mycpu();

  c->proc = 0;
  for (;;) {
    // The most recent process to run may have had interrupts
    // turned off; enable them to avoid a deadlock if all
    // processes are waiting. Then turn them back off
    // to avoid a possible race between an interrupt
    // and wfi.
    intr_on();
    intr_off();

    // Peek at the highest-priority runnable process: rt, then fair,
    // then idle.
    acquire(&rq.lock);
    p = rt_sched_class.pick_next();
    if (p == 0)
      p = fair_sched_class.pick_next();
    if (p == 0)
      p = idle_sched_class.pick_next();
    release(&rq.lock);

    if (p == 0) {
      // nothing to run; stop running on this core until an interrupt.
      asm volatile("wfi");
      continue;
    }

    // Claim it.  Between the peek and here another CPU may have taken
    // it, or its state may have changed (e.g. it became a zombie).
    acquire(&p->lock);
    acquire(&rq.lock);
    if (p->state != RUNNABLE || !p->on_rq) {
      release(&rq.lock);
      release(&p->lock);
      continue;
    }
    rq_detach(p);
    // p leaves the queue to run; keep the fair floor from falling back to
    // zero while it (and only it) is off the queue.
    if (p->policy == SCHED_FAIR && p->vruntime > rq.fair_floor)
      rq.fair_floor = p->vruntime;
    p->state = RUNNING;
    p->last_cpu = cpuid();
    release(&rq.lock);

    // Switch to chosen process.  It is the process's job
    // to release its lock and then reacquire it
    // before jumping back to us.
    c->proc = p;
    swtch(&c->context, &p->context);

    // Don't re-enable interrupts on release.
    mycpu()->intena = 0;

    // Process is done running for now.
    // It should have changed its p->state before coming back.
    c->proc = 0;
    release(&p->lock);
  }
}

// Switch to scheduler.  Must hold only p->lock
// and have changed proc->state. Saves and restores
// intena because intena is a property of this
// kernel thread, not this CPU. It should
// be proc->intena and proc->noff, but that would
// break in the few places where a lock is held but
// there's no process.
void
sched(void)
{
  int intena;
  struct proc *p = myproc();

  if (!holding(&p->lock))
    panic("sched p->lock");
  if (mycpu()->noff != 1)
    panic("sched locks");
  if (p->state == RUNNING)
    panic("sched RUNNING");
  if (intr_get())
    panic("sched interruptible");

  intena = mycpu()->intena;
  swtch(&p->context, &mycpu()->context);
  mycpu()->intena = intena;
}

// Give up the CPU for one scheduling round.
void
yield(void)
{
  struct proc *p = myproc();
  acquire(&p->lock);
  p->state = RUNNABLE;
  acquire(&rq.lock);
  rq_detach(p); // a running process is not queued; harmless
  p->sclass->enqueue(p);
  release(&rq.lock);
  sched();
  release(&p->lock);
}

// A fork child's very first scheduling by scheduler()
// will swtch to forkret.
void
forkret(void)
{
  extern char userret[];
  static int first = 1;
  struct proc *p = myproc();

  // Still holding p->lock from scheduler.
  release(&p->lock);

  if (__atomic_load_n(&first, __ATOMIC_ACQUIRE)) {
    // File system initialization must be run in the context of a
    // regular process (e.g., because it calls sleep), and thus cannot
    // be run from main().
    fsinit(ROOTDEV);

    // ensure other cores see first=0.
    __atomic_store_n(&first, 0, __ATOMIC_RELEASE);

    // We can invoke kexec() now that file system is initialized.
    // Put the return value (argc) of kexec into a0.
    p->trapframe->a0 = kexec("/init", (char *[]){"/init", 0});
    if (p->trapframe->a0 == -1) {
      panic("exec");
    }
  }

  // return to user space, mimicing usertrap()'s return.
  prepare_return();
  uint64 satp = MAKE_SATP(p->pagetable);
  uint64 trampoline_userret = TRAMPOLINE + (userret - trampoline);
  ((void (*)(uint64))trampoline_userret)(satp);
}

// Register current process as waiting for wakeups on chan.
void
sleep_prepare(void *chan)
{
  struct proc *p = myproc();

  acquire(&p->lock);
  if (chan == 0)
    panic("sleep_prepare: zero chan");
  p->chan = chan;
  release(&p->lock);
}

// Put the thread to sleep.  Assumes sleep_prepare() was called before.
// If the channel registered by sleep_prepare() has been woken up in
// the meantime, do not go to sleep, and instead return immediately.
void
sleep(void)
{
  struct proc *p = myproc();

  acquire(&p->lock);
  if (p->chan != 0) {
    p->state = SLEEPING;
    acquire(&rq.lock);
    rq_detach(p); // a running process is not queued; harmless
    release(&rq.lock);
    sched();
  }
  release(&p->lock);
}

// Wake up all processes sleeping on channel chan.
void
wakeup(void *chan)
{
  struct proc *p;

  for (p = proc; p < &proc[NPROC]; p++) {
    acquire(&p->lock);
    if (p->chan == chan) {
      // If the process is waiting for wakeups on this channel,
      // signal that the wakeup happened by clearing p->chan.
      p->chan = 0;

      // If this waiting process has gotten so far as to actually
      // go to sleep, also set it back to RUNNING.
      if (p->state == SLEEPING) {
        p->state = RUNNABLE;
        acquire(&rq.lock);
        if (p->policy == SCHED_FAIR)
          fair_boost(p);
        p->sclass->enqueue(p);
        release(&rq.lock);
      }
    }
    release(&p->lock);
  }
}

// Kill the process with the given pid.
// The victim won't exit until it tries to return
// to user space (see usertrap() in trap.c).
int
kkill(int pid)
{
  struct proc *p;

  for (p = proc; p < &proc[NPROC]; p++) {
    acquire(&p->lock);
    if (p->pid == pid) {
      p->killed = 1;
      if (p->state == SLEEPING) {
        // Wake process from sleep().
        p->state = RUNNABLE;
        acquire(&rq.lock);
        if (p->policy == SCHED_FAIR)
          fair_boost(p);
        p->sclass->enqueue(p);
        release(&rq.lock);
      }
      release(&p->lock);
      return 0;
    }
    release(&p->lock);
  }
  return -1;
}

void
setkilled(struct proc *p)
{
  acquire(&p->lock);
  p->killed = 1;
  release(&p->lock);
}

int
killed(struct proc *p)
{
  int k;

  acquire(&p->lock);
  k = p->killed;
  release(&p->lock);
  return k;
}

// Copy to either a user address, or kernel address,
// depending on usr_dst.
// Returns 0 on success, -1 on error.
int
either_copyout(int user_dst, uint64 dst, void *src, uint64 len)
{
  struct proc *p = myproc();
  if (user_dst) {
    return copyout(p->pagetable, p->sz, dst, src, len);
  } else {
    memmove((char *)dst, src, len);
    return 0;
  }
}

// Copy from either a user address, or kernel address,
// depending on usr_src.
// Returns 0 on success, -1 on error.
int
either_copyin(void *dst, int user_src, uint64 src, uint64 len)
{
  struct proc *p = myproc();
  if (user_src) {
    return copyin(p->pagetable, p->sz, dst, src, len);
  } else {
    memmove(dst, (char *)src, len);
    return 0;
  }
}

// Print a process listing to console.  For debugging.
// Runs when user types ^P on console.
// No lock to avoid wedging a stuck machine further.
void
procdump(void)
{
  static char *states[] = {
    // clang-format off
    [UNUSED]    = "unused",
    [USED]      = "used",
    [SLEEPING]  = "sleep ",
    [RUNNABLE]  = "runble",
    [RUNNING]   = "run   ",
    [ZOMBIE]    = "zombie"
    // clang-format on
  };
  struct proc *p;
  char *state;

  printk("\n");
  for (p = proc; p < &proc[NPROC]; p++) {
    if (p->state == UNUSED)
      continue;
    if (p->state >= 0 && p->state < NELEM(states) && states[p->state])
      state = states[p->state];
    else
      state = "???";
    printk("%d %s %s", p->pid, state, p->name);
    if (p->policy == SCHED_RT)
      printk(" rt prio=%d", p->rt_prio);
    else if (p->policy == SCHED_FAIR)
      printk(" fair weight=%d", p->weight);
    else
      printk(" idle");
    printk("\n");
  }
}
