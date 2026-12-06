# XV6 进程调度重构：方案 B（层次化调度类，单核版本）

本文档列出本次改造新增或修改的全部代码，并解释每一处的设计意图。

方案 B 的核心是把调度器拆成三个**调度类**（rt / fair / idle），每个类实现自己的入队、出队、选择和时钟处理；调度器按 `rt > fair > idle` 的顺序挑选。单核版本使用**一个全局就绪队列**，所有 CPU 共享，不做 per-CPU 队列、窃取和迁移。

---

## 1. 整体结构

```
                        scheduler() 主循环
                              │
        ┌─────────────────────┼─────────────────────┐
        ▼                     ▼                     ▼
  rt_sched_class        fair_sched_class       idle_sched_class
  优先级降序链表         vruntime 最小者          FIFO 链表
  高优先级抢占           每 tick 比较一次         仅当 rt/fair 为空
  同优先级 5 tick 轮转
        │                     │                     │
        └─────────────────────┴─────────────────────┘
                              │
                       全局 runqueue (rq)
                   rq.lock + 三条双向链表
                              │
                    三个类都为空 → wfi
```

三个类共享同一把队列锁 `rq.lock`，各自维护一条双向链表。进程通过 `policy` 字段知道自己属于哪个类，通过 `sclass` 指针调用该类的操作。

| 调度类 | 数据结构 | 选择规则 | 时间片 / 时钟处理 |
|---|---|---|---|
| `SCHED_RT` | 按 `rt_prio` 降序的双向链表 | 队头，优先级最高 | 5 tick，同优先级 FIFO 轮转；更高优先级到达时抢占 |
| `SCHED_FAIR` | 双向链表 | 遍历找 `vruntime` 最小者 | 每 tick `vruntime += 100 / weight`，每 tick 重新选择 |
| `SCHED_IDLE` | 双向链表 | 队头 | 仅当 rt/fair 队列都为空时被选中 |

---

## 2. 变更文件清单

| 文件 | 变更性质 | 内容 |
|---|---|---|
| `kernel/proc.h` | 修改 | 策略常量、`struct sched_class` 前向声明、`struct proc` 调度字段 |
| `kernel/proc.c` | 修改 | 就绪队列、三个调度类、`sched_tick`、`sched_setscheduler`、调度主循环及所有状态迁移点 |
| `kernel/trap.c` | 修改 | 时钟中断钩子由 `yield()` 改为 `sched_tick()` |
| `kernel/defs.h` | 修改 | 新增 `sched_tick`、`sched_setscheduler` 声明 |
| `kernel/syscall.h` | 修改 | 新增系统调用号 23 |
| `kernel/syscall.c` | 修改 | 系统调用分发表 |
| `kernel/sysproc.c` | 修改 | `sys_sched_setscheduler` 处理函数 |
| `user/user.h` | 修改 | 用户侧策略常量与函数声明 |
| `user/usys.pl` | 修改 | 生成 `sched_setscheduler` 系统调用桩 |
| `Makefile` | 修改 | UPROGS 增加 `_schedtest` 和 `_schedtests` |
| `user/schedtest.c` | 新增 | 两阶段演示：fair 加权 + 运行时升级为 rt |
| `user/schedtests.c` | 新增 | 10 个场景的覆盖测试，逐项 PASS/FAIL |

---

## 3. 数据结构

### 3.1 策略常量（`kernel/proc.h:81-91`）

```c
// Scheduling policies, picked in this order: rt > fair > idle.
#define SCHED_IDLE 0 // only runs when nothing else is runnable
#define SCHED_FAIR 1 // CFS-like: the smallest vruntime runs first
#define SCHED_RT   2 // highest priority, preempts fair and idle
#define NCLASS     3

#define RT_SLICE_TICKS      5  // round-robin slice for equal-priority rt
#define FAIR_DEFAULT_WEIGHT 50 // 1..100; vruntime += 100 / weight per tick
#define RT_DEFAULT_PRIO     50 // 0..99, larger is more urgent

struct sched_class;
```

- `SCHED_*` 同时作为队列数组下标和用户可见的 policy 值。
- `weight` 取 1..100，配合题面公式 `vruntime += 1 * (100 / weight)` 可直接做整数运算，不会出现 `100/weight == 0`。
- `weight` 越大，每次累加越少，获得的 CPU 份额越大。
- `RT_SLICE_TICKS` 只影响 rt 类；fair 类每 tick 都重新选择，不设显式时间片。

### 3.2 进程调度字段（`kernel/proc.h:117-128`）

```c
  // Scheduling state.  p->lock protects state changes; the runqueue
  // lock (see proc.c) protects queue membership and these fields.
  struct sched_class *sclass; // scheduling class this proc belongs to
  struct proc *rq_prev;       // runqueue links
  struct proc *rq_next;
  int on_rq;                  // linked into a runqueue?
  int policy;                 // SCHED_IDLE, SCHED_FAIR or SCHED_RT
  int weight;                 // fair: 1..100, larger gets more CPU
  int rt_prio;                // rt: 0..99, larger preempts smaller
  int slice;                  // rt: ticks left in current slice
  uint64 vruntime;            // fair: virtual runtime
  int last_cpu;               // CPU this proc last ran on
```

说明：

- `sclass` 是类操作表的指针，实现“策略动态切换”：换类时只改 `policy` 和 `sclass`，调度器主体不用判断具体类。
- `rq_prev/rq_next/on_rq` 构成侵入式双向链表节点。进程结构本身是静态分配的，因此链表操作不需要额外内存。
- `vruntime` 只对 fair 类有意义；`rt_prio/slice` 只对 rt 类有意义。
- `last_cpu` 单核版本只做记录，为后续 per-CPU 亲和性预留。

### 3.3 全局就绪队列（`kernel/proc.c:13-27`）

```c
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
```

- 三条链表用同一个数组下标（`policy`）索引，`head/tail` 支持 O(1) 尾插，`nr` 为后续负载均衡预留。
- `fair_floor` 是 fair 类的单调下界，解决“队列为空时最小值退化为 0”的问题，详见 4.2。
- `sched_op_lock` 专门串行化策略切换，避免两个进程互相改对方策略时各持一把 `p->lock` 形成环，详见第 6 节。

在 `procinit()` 中初始化（`kernel/proc.c:70-71`）：

```c
  initlock(&rq.lock, "rq");
  initlock(&sched_op_lock, "sched_op");
```

---

## 4. 调度类实现

整个调度类实现集中在 `kernel/proc.c:123-402`。

### 4.1 队列基本操作

```c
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
```

```c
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
```

- 用 `p->policy` 作为队列下标，前提是**换类前必须先摘链**，否则会从错误的链表里删除。所有换类路径都遵守这一点。
- `rq_detach` 对 `on_rq == 0` 直接返回，因此“摘一个正在运行的进程”是安全的空操作，状态迁移代码可以统一调用它，不必到处判断。

### 4.2 fair 的 vruntime 基准

```c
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
```

```c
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
```

这是 fair 类最重要的两个细节：

1. **boost 只用于“从外部进入队列”的三个时机**：新建进程（`allocproc`）、唤醒（`wakeup`/`kkill`）、切换调度类到 fair（`sched_setscheduler`）。
   - 不能放在普通 `yield` 路径里。如果每次让出都把 `vruntime` 抬到队列最小值，刚积累的差异会被清零，权重就退化成纯轮转。实测中这会导致 weight 100 与 weight 25 的进程各占约 50%。
2. **`fair_floor` 单调不回退**。当 fair 队列为空（例如只有一个 fair 进程正在运行）时，直接对空链表求最小值会得到 0，新进程就会从 0 开始，可能独占 CPU 很久。`fair_floor` 记录最近一次已知的最小值，队列为空时返回它。调度器把 fair 进程摘下去运行时也会更新这个下界（见 4.5）。

### 4.3 三个类的入队/选择/时钟操作

```c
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
```

- fair/idle 是普通 FIFO 尾插。
- rt 按 `rt_prio` 降序插入。`>=` 保证同优先级的进程排在已有同优先级进程之后，即 FIFO。这样 `pick_rt` 直接取队头就是“最高优先级 + 同优先级最先到达”。

```c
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
```

- `pick_fair` 就是题面允许的“降维实现”：不用红黑树，直接遍历双向链表找最小 `vruntime`。`NPROC = 64`，O(n) 完全可接受。
- `pick_*` **只 peek，不摘链**。真正摘链发生在调度器拿到 `p->lock` 并复核状态之后，原因是锁序，详见第 6 节。

```c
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
```

时钟处理的行为：

- **rt**：每次 tick 递减 `slice`，归零时请求重新调度（同优先级轮转）；同时检查是否有更高优先级的 rt 进程在队列里，有就请求抢占。
- **fair**：每次 tick 按公式累加 `vruntime`，并且**每次 tick 都重新选择**。因为 xv6 的时间片粒度是 1 tick，逐 tick 重新选择就能得到细粒度的公平性，不需要额外的显式时间片。
- **idle**：只要有 rt 或 fair 进程可运行，就让出 CPU，保证 idle 只在没有其他任务时运行。

### 4.4 调度类操作表

```c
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
```

- 这就是方案 B 要求的“层次化调度器”骨架：调度器只面向这张表编程，新增策略只需增加一个类实例。
- `dequeue` 统一指向 `rq_detach`，因为所有类的摘链逻辑相同。
- `task_tick` 返回非 0 表示“建议重新调度”。

### 4.5 时钟中断入口（`kernel/proc.c:326-345`）

```c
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
```

- 先调用当前进程所属类的 `task_tick`，再做一次跨类检查：只要 rt 队列非空，fair/idle 必须让位。这是“高优先级抢占低优先级”的兜底。
- 注意锁的范围：`yield()` 必须在释放 `rq.lock` 之后调用。否则 `yield` 内部会先拿 `p->lock` 再拿 `rq.lock`，与“先 `rq.lock` 后 `p->lock`”形成反序死锁。

`kernel/trap.c:84-88` 把原来的无条件 `yield()` 换成 `sched_tick()`：

```c
  // Account the tick and give up the CPU if the scheduling class asks
  // for it (fair always reschedules; rt only at slice end or when a more
  // urgent rt process is runnable).
  if (which_dev == 2)
    sched_tick();
```

---

## 5. 调度主循环与状态迁移

### 5.1 调度器（`kernel/proc.c:755-819`）

```c
void
scheduler(void)
{
  struct proc *p;
  struct cpu *c = mycpu();

  c->proc = 0;
  for (;;) {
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

    c->proc = p;
    swtch(&c->context, &p->context);
    mycpu()->intena = 0;
    c->proc = 0;
    release(&p->lock);
  }
}
```

关键点：

1. **按类顺序挑选**：rt → fair → idle，直接体现“类之间的优先级”。
2. **peek-claim-recheck**：
   - 先在 `rq.lock` 下 peek 出候选进程，然后释放锁；
   - 再拿候选进程的 `p->lock`，重新拿 `rq.lock`，复核 `state == RUNNABLE && on_rq`；
   - 复核失败就放弃并重试。
   - 这段协议是为了固定锁序 `p->lock → rq.lock`，同时避免两个 CPU 同时认领同一个进程。
3. **idle 的实现**：xv6 没有 idle 进程。三个队列都为空时执行 `wfi`，等待时钟中断，等价于 idle 类被选中。
4. **公平下界更新**：fair 进程被摘下去运行时更新 `fair_floor`，防止“只有一个 fair 进程在跑”时下界退回 0。
5. `swtch` 前后保持 xv6 原有的 `p->lock` 交接协议：调度器持锁切过去，进程恢复后自己释放；进程让出时持锁切回来，调度器在 `swtch` 返回后释放。

### 5.2 让出 CPU（`kernel/proc.c:848-861`）

```c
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
```

- 在 `sched()` 之前、持有 `p->lock` 的情况下完成“改状态 + 入队”。这样其他 CPU 不可能在“已 RUNNABLE 但还没入队”的窗口里看到它。
- 入队走 `p->sclass->enqueue`，rt 会按优先级重新插入，同优先级排到队尾，实现轮转。
- **不调用 `fair_boost`**，保留累积的 `vruntime`，这是权重生效的关键。

### 5.3 睡眠（`kernel/proc.c:915-929`）

```c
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
```

- 进程进入睡眠前必须离开就绪队列，否则调度器会挑到一个 SLEEPING 的进程（复核会拦下，但会让它就绪队列里残留）。
- 这里 `rq_detach` 对一个正在运行的进程通常是空操作，保留它是为了状态与队列成员关系始终一致。

### 5.4 唤醒与杀死（`kernel/proc.c:946-953`、`971-978`）

```c
      if (p->state == SLEEPING) {
        p->state = RUNNABLE;
        acquire(&rq.lock);
        if (p->policy == SCHED_FAIR)
          fair_boost(p);
        p->sclass->enqueue(p);
        release(&rq.lock);
      }
```

`kkill` 中对 SLEEPING 进程的处理完全相同：

```c
      if (p->state == SLEEPING) {
        // Wake process from sleep().
        p->state = RUNNABLE;
        acquire(&rq.lock);
        if (p->policy == SCHED_FAIR)
          fair_boost(p);
        p->sclass->enqueue(p);
        release(&rq.lock);
      }
```

- 这两处是“SLEEPING → RUNNABLE”仅有的两个入口，都必须入队，否则进程会永远不被调度。
- 唤醒时对 fair 进程做一次 `fair_boost`：睡眠期间它的 `vruntime` 会落后，如果不抬到当前下界，醒来后可能凭旧账独占 CPU 很久。
- 仍然在 `p->lock` 下完成“改状态 + 入队”，与 `sleep()` 的临界区互斥，避免丢唤醒。

### 5.5 进程创建与初始化

`allocproc()`（`kernel/proc.c:423-442`）为新进程设置默认调度属性：

```c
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
```

新进程默认进入 fair 类、weight 50；`fair_boost` 把初始 `vruntime` 抬到当前队列下界，避免“新进程从 0 开始”。

`userinit()`（`kernel/proc.c:549-552`）和 `kfork()`（`kernel/proc.c:625-628`）在把状态设为 RUNNABLE 后立即入队：

```c
  p->state = RUNNABLE;
  acquire(&rq.lock);
  p->sclass->enqueue(p);
  release(&rq.lock);
```

`freeproc()`（`kernel/proc.c:474-478`）做防御性摘链，保证被回收的进程不会在链表里留下野节点：

```c
  if (p->on_rq) {
    acquire(&rq.lock);
    rq_detach(p);
    release(&rq.lock);
  }
```

### 5.6 运行时策略切换（`kernel/proc.c:347-402`）

用户通过系统调用 `sched_setscheduler(pid, policy, prio)` 改变策略。内核实现：

```c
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
```

参数含义：

| policy | prio 含义 | 范围 | 默认 |
|---|---|---|---|
| `SCHED_RT` | rt 优先级，越大越紧急 | 0..99 | 50 |
| `SCHED_FAIR` | 权重，越大份额越多 | 1..100 | 50 |
| `SCHED_IDLE` | 忽略 | — | — |

处理逻辑：

- 先 `rq_detach`，再改 `policy` 和 `sclass`，最后按新类重新入队。顺序不能反，否则 `rq_detach` 会用新 policy 去错误的链表里摘。
- 目标进程如果正在运行（`RUNNING`），它本来就不在队列里，只改字段；它下次 `yield` 时会自动进入新类的队列。
- 目标进程如果可运行（`RUNNABLE`），摘链后立刻挂到新类队列。
- 切到 fair 时做一次 `fair_boost`，避免它带着 rt 期间未更新的旧 `vruntime` 进入 fair 队列。

系统调用链路：

```c
// kernel/defs.h:97-98
void            sched_tick(void);
int             sched_setscheduler(int, int, int);

// kernel/syscall.h:24
#define SYS_sched_setscheduler 23

// kernel/syscall.c:106,134
extern uint64 sys_sched_setscheduler(void);
...
[SYS_sched_setscheduler] = sys_sched_setscheduler,

// kernel/sysproc.c:101-111
uint64
sys_sched_setscheduler(void)
{
  int pid, policy, prio;

  argint(0, &pid);
  argint(1, &policy);
  argint(2, &prio);
  return sched_setscheduler(pid, policy, prio);
}
```

用户侧：

```c
// user/user.h:3-6
// scheduling policies, must match kernel/proc.h
#define SCHED_IDLE 0
#define SCHED_FAIR 1
#define SCHED_RT   2

// user/user.h:33
int sched_setscheduler(int pid, int policy, int prio);

// user/usys.pl:46
entry("sched_setscheduler");
```

### 5.7 调试输出（`kernel/proc.c:1064-1071`）

`procdump()`（Ctrl-P）在每行进程信息后追加策略信息：

```c
    printk("%d %s %s", p->pid, state, p->name);
    if (p->policy == SCHED_RT)
      printk(" rt prio=%d", p->rt_prio);
    else if (p->policy == SCHED_FAIR)
      printk(" fair weight=%d", p->weight);
    else
      printk(" idle");
    printk("\n");
```

方便在演示和报告中直接观察进程属于哪个类。`procdump` 本来就不加锁，这里只读几个 int，风险与原实现一致。

---

## 6. 锁协议与并发正确性

### 6.1 两条不变量

1. **进程状态**（`state`、`chan`、`killed`）由 `p->lock` 保护。
2. **队列成员关系**（`on_rq`、`rq_prev/rq_next`、链表头尾）以及调度字段（`vruntime`、`weight`、`rt_prio`、`slice`、`policy`、`sclass`）由 `rq.lock` 保护。

### 6.2 锁序：`p->lock → rq.lock`

所有“改状态 + 入队/出队”的路径都在持有 `p->lock` 时再拿 `rq.lock`：

```
yield:    p->lock → rq.lock → sched()
sleep:    p->lock → rq.lock → sched()
wakeup:   p->lock → rq.lock
kkill:    p->lock → rq.lock
fork:     p->lock → rq.lock
setsched: sched_op_lock → p->lock → rq.lock
sched_tick: rq.lock（释放后才 yield）
```

没有任何路径“先 `rq.lock` 再 `p->lock`”。调度器主循环看似要先拿 `rq.lock` 选择进程，实际做法是：

1. 持 `rq.lock` **peek**，释放；
2. 拿 `p->lock`；
3. 再拿 `rq.lock` 复核并摘链。

这样既遵守锁序，又能防止两个 CPU 认领同一个进程。

### 6.3 为什么需要 `sched_op_lock`

`A` 调 `setscheduler(B)`、`B` 同时调 `setscheduler(A)` 时，会各自持有对方的 `p->lock` 并互相等待，形成环。`sched_op_lock` 把整类操作串行化，打破这个环。它只在这一条路径上使用，不参与其他锁序，因此不会引入新的环。

### 6.4 与 xv6 锁交接协议的兼容

xv6 的 `sched()` 要求“只持有 `p->lock`、`noff == 1`”。本实现的所有改动都保持这一点：

- `yield/sleep` 在 `sched()` 前释放了 `rq.lock`；
- `sched_tick` 在调用 `yield()` 前释放了 `rq.lock`；
- 调度器在 `swtch` 前后持有/释放 `p->lock` 的方式与原实现一致，进程侧的 `forkret`/`yield` 仍按原协议配合释放。

---

## 7. 用户态测试程序

仓库里有两个测试程序，分工不同：

| 程序 | 用途 | 场景数 |
|---|---|---|
| `user/schedtest.c` | 演示与报告配图：fair 加权，运行时升级为 rt | 1 个两阶段场景 |
| `user/schedtests.c` | 覆盖测试：逐项打印 PASS/FAIL | 10 个场景 |

### 7.1 测量方法

两个程序共用同一种度量方式：

- 每个 worker 执行完全相同的 CPU 密集型内层循环（10 万次 volatile 累加），统计完成的“轮数”。
- 轮数是 CPU 时间的代理量：单核上轮数越多，说明拿到的 CPU 越多。
- 所有 worker 共享父进程在 fork 前记录的同一个 `t0`，窗口边界对齐，避免“启动时间不同导致某个 worker 多捡到一段尾巴”。
- 每个 worker 用一次 `write()` 写一条带 id 的记录，父进程按 id 归位，避免写序不确定导致标签串行。
- 百分比 = 该 worker 的轮数 / 同阶段所有 worker 轮数之和，**只表示参与测试的 worker 之间的相对 CPU 份额**，不是整机利用率。

### 7.2 演示程序 schedtest.c

三个 worker 运行两个 30 tick 的阶段：

| worker | 初始策略 | 阶段二变化 |
|---|---|---|
| `fair100` | fair，weight 100 | 不变 |
| `fair25` | fair，weight 25 | 提升为 rt，prio 60 |
| `idle` | idle | 不变 |

实测（`make qemu CPUS=1`）：

```
$ schedtest
hierarchical scheduler demo, 30 ticks per phase
worker    phase1  phase2
fair100   74%  0%
fair25    22%  96%
idle      3%  3%
(phase2: fair25 is rt prio 60)
```

- 阶段一：`74% : 22% ≈ 3.4 : 1`，接近理论权重比 `100 : 25 = 4 : 1`。剩余误差来自整数增量、系统调用期间的 tick 不计入 vruntime、阶段边界上的半轮以及 idle 进程的启动 tick。
- 阶段二：`fair25` 切换为 rt 后拿到 96%，`fair100` 降为 0%，说明**运行时策略切换**和**rt 抢占**都生效。
- `idle` 在两个阶段都只有约 3%，说明它只在其他人退出后才得到 CPU。

### 7.3 覆盖测试 schedtests.c

10 个场景覆盖方案 B 的每一条要求：

| # | 场景 | 验证点 |
|---|---|---|
| 1 | rt90 vs rt10 | rt 内部按优先级排序 |
| 2 | 3× rt50 | 同优先级 5 tick 轮转 |
| 3 | rt10 运行中 rt90 醒来 | 唤醒抢占（`tick_rt` 的高优先级分支） |
| 4 | rt + fair + idle | 三类共存时的优先级顺序 |
| 5 | 3× fair50 | CFS 等权重公平 |
| 6 | fair100 vs fair25 | 加权公平约 4:1 |
| 7 | fair + idle | idle 在有 fair 可运行时被饿死 |
| 8 | 单个 idle | idle 类确实会被选中 |
| 9 | rt→idle 中途降级 | 离开 rt 类立即释放 CPU |
| 10 | 非法 pid / policy | 系统调用参数校验 |

实测：

```
$ schedtests
sched tests (scheme B), 30 ticks per phase
      rt90=100% rt10=0%
  [PASS] rt: prio 90 preempts prio 10
      shares=32% 37% 30%
  [PASS] rt: equal prio round-robin
      phase1 rt10=100%  phase2 rt90=100%
  [PASS] rt: waking higher prio preempts running lower
      rt=100% fair=0% idle=0%
  [PASS] class order: rt>fair>idle
      shares=31% 35% 32%
  [PASS] fair: equal weight -> equal share
      w100=79% w25=20%
  [PASS] fair: weight 100:25 ~= 4:1
      fair=100% idle=0%
  [PASS] idle: starved when fair runnable
      idle rounds=6049
  [PASS] idle: runs when nothing else
      phase1 rt=100% fair=0%  phase2 fair=100% idle=0%
  [PASS] switch: rt->idle releases CPU
      badpid=-1 badpolicy=-1 valid=0 edge=0
  [PASS] syscall: bad pid/policy -> -1, valid -> 0
Summary: 10/10 passed
```

### 7.4 测试设计上的一个关键点

**子进程的调度策略必须由父进程在它运行之前设置。**

原因：内核的 `kfork()` 不继承父进程策略，子进程一律从 fair / weight 50 开始。如果让子进程在第一次运行时自己调用 `sched_setscheduler` 切成 rt，会出现竞态：

1. 第一个被调度的子进程变成 rt；
2. rt 优先级高于仍在 fair 的兄弟；
3. 兄弟永远轮不到，也就执行不到自己的切换代码；
4. 窗口过期后记 0 轮。

早期版本因此出现 `shares=100% 0% 0%` 的假象。修正后的做法：

1. 测试父进程把自己设为 `SCHED_RT, prio 99`，保证 fork 和配置期间不被任何子进程抢占；
2. 每次 `fork()` 后立即由父进程调用 `sched_setscheduler(pid, ...)`；
3. 子进程代码本身不再设置策略。

这不是调度器 bug，而是“fork 不继承策略”这一设计选择在测试构造上的直接后果。若要彻底消除这类竞态，可以在内核里实现策略继承（Linux 的做法），但那会改变实验语义。

### 7.5 仍无法黑盒验证的点

1. `fair_boost` 的唤醒公平：需要构造精确的 vruntime 历史，用户态难以做确定性断言，只能靠代码审查和 `Ctrl-P` 观察。
2. 参数钳位：`weight` 超出 1..100、`rt_prio` 超出 0..99 时会被钳位，但用户态没有读取实际值的接口，只能验证非法 policy 返回 -1。若需要，可增加一个只读的 `sched_getparam` 系统调用。

### 7.6 运行方式

```sh
make clean
make qemu CPUS=1
# 进入 xv6 shell
schedtest    # 两阶段演示
schedtests   # 10 个场景的覆盖测试
```

必须用 `CPUS=1`。默认的 `CPUS=3` 下多个 worker 会并行跑在不同核上，百分比不再反映单核上的调度份额；单队列版本在多核下仍然是正确的，只是会竞争同一把队列锁。

---

## 8. 与题目要求的对应关系

| 要求 | 实现位置 | 说明 |
|---|---|---|
| ① rt 类优先级最高 | `scheduler()` 先调用 `rt_sched_class.pick_next` | 任何可运行 rt 进程都会压过 fair/idle |
| ① 高优先级抢占低优先级 | `tick_rt` + `sched_tick` 的跨类检查 | 更高优先级 rt 入队后，当前进程在下一个 tick 让出 |
| ① 同优先级时间片轮转 | `enqueue_rt` 的 FIFO 插入 + `tick_rt` 递减 `slice` | 5 tick 后重新排到同优先级队尾 |
| ② fair 类优先级居中 | 三类选择顺序 | rt > fair > idle |
| ② 维护 vruntime，选最小者 | `pick_fair`、`tick_fair` | 双向链表线性扫描，符合“降维实现”要求 |
| ② `vruntime += 1 * (100 / weight)` | `tick_fair` | 整数运算，weight 取 1..100 |
| ③ idle 仅在无其他任务时选中 | 选择顺序 + `tick_idle` + `wfi` | xv6 无 idle 进程，用 `wfi` 表达 |
| ④ 策略动态切换与共存 | `sched_setscheduler` + `policy/sclass` 字段 | 三个类同时存在于队列中，运行时可迁移 |

---

## 9. 已知简化与后续扩展

1. **idle 不是独立进程**。xv6 没有内核 idle task，三个队列为空时直接 `wfi`。这与“idle 只在没有其他任务时被选中”的语义一致，但没有可观察的 idle 进程实体。
2. **内核态 tick 不累加 vruntime**。`kerneltrap` 的时钟中断仍走原生 `yield()`，只有用户态 tick 进入 `sched_tick()`。因此系统调用耗掉的时间不计入权重份额，系统调用频繁的进程会略占便宜；rt 进程若长时间在内核态，时间片也不会递减。若要完整计入，可以把这里也换成 `sched_tick()`——由于 xv6 持自旋锁时会关中断，`kerneltrap` 不可能在持锁状态下进入，这样改是安全的。当前保留 `yield()` 是为了让统计口径只覆盖用户态执行。
3. **fork 不继承调度策略**。子进程一律从 fair/weight 50 开始，需要时由用户态自行调用 `sched_setscheduler`。若要贴近 Linux，可在 `kfork` 中复制父进程的 policy/weight/rt_prio。测试程序受此影响，必须由父进程在子进程运行前完成策略设置，详见 7.4。
4. **单队列、无负载均衡**。所有 CPU 共享 `rq`，正确但有锁竞争，也没有 per-CPU 队列、窃取和缓存亲和性。
5. **多核扩展路径**：
   - 把 `struct rq rq` 改成 `struct rq rq[NCPU]`；
   - `enqueue` 进入本地队列（或 `last_cpu` 指定的队列）；
   - `pick_next` 本地为空时遍历其他 CPU 的 fair 队列，`trylock` 后偷取；
   - 三个调度类的 `enqueue/pick_next/task_tick` 代码不需要改动。

---

## 10. 一次性修改摘要

| 位置 | 修改 |
|---|---|
| `kernel/proc.h` | 新增策略常量、`struct sched_class` 前向声明、`struct proc` 的 10 个调度字段 |
| `kernel/proc.c` 顶部 | 新增 `struct rq`、`static struct rq rq`、`sched_op_lock` |
| `kernel/proc.c` `procinit` | 初始化 `rq.lock` 与 `sched_op_lock` |
| `kernel/proc.c` 新增调度块 | `rq_insert/rq_detach/fair_min_vruntime/fair_boost`、六个类操作、三个 `tick_*`、`struct sched_class` 与三个实例、`sched_tick`、`sched_setscheduler` |
| `kernel/proc.c` `allocproc` | 初始化调度字段并 `fair_boost` |
| `kernel/proc.c` `freeproc` | 防御性摘链 |
| `kernel/proc.c` `userinit/kfork` | RUNNABLE 后入队 |
| `kernel/proc.c` `scheduler` | 重写为“按类 peek → 认领复核 → 摘链运行” |
| `kernel/proc.c` `yield` | 让出前重新入队 |
| `kernel/proc.c` `sleep` | 睡眠前摘链 |
| `kernel/proc.c` `wakeup/kkill` | 唤醒时入队并做 fair boost |
| `kernel/proc.c` `procdump` | 输出 policy/prio/weight |
| `kernel/trap.c` | 用户态时钟中断改调 `sched_tick()` |
| `kernel/defs.h` | 声明 `sched_tick`、`sched_setscheduler` |
| `kernel/syscall.h/.c`、`kernel/sysproc.c` | 新系统调用 23 的完整链路 |
| `user/user.h`、`user/usys.pl` | 用户侧常量、声明、系统调用桩 |
| `Makefile` | UPROGS 增加 `$U/_schedtest`、`$U/_schedtests` |
| `user/schedtest.c` | 新增两阶段演示程序 |
| `user/schedtests.c` | 新增 10 场景覆盖测试 |
