# repo
# Knowledge Transfer — OS / QNX (Nissan-CDC Project)

> **Audience:** Ethernet (Vehicle Network) team — Nissan CDC program (Cheetah platform)
> **Scope covered:** ① What QNX is and what makes it special vs. other OSes ② Processes, threads & thread priorities ③ Scheduling algorithm used by QNX (and by this project) ④ Timers (kernel model + project framework) and their logic ⑤ How everything maps to the actual Nissan-CDC code, with focus on **MgrCSM** (the Ethernet/Camera Switch Monitoring service) and **eHAL/Broadcom switch** stack.
> All file paths in this document are relative to the project root (`Desktop\qnx`).

---

## Table of Contents

1. [Project context — Nissan CDC / Cheetah](#1-project-context)
2. [What is QNX and why is it special](#2-what-is-qnx-and-why-is-it-special)
3. [Processes and threads in QNX](#3-processes-and-threads-in-qnx)
4. [Scheduling algorithm in QNX (and in this project)](#4-scheduling-algorithm)
5. [Thread priorities and the priority logic used in this project](#5-thread-priorities-and-the-logic)
6. [Timers — QNX kernel model and the CTimer framework](#6-timers)
7. [IPC — channels, pulses, MsgReceive loop, watchdog chain](#7-ipc)
8. [MgrCSM deep dive (Ethernet-team focus)](#8-mgrcsm-deep-dive)
9. [Cheat sheet: QNX API ↔ Nissan-CDC code](#9-cheat-sheet)
10. [Debugging tools, glossary, KT checklist](#10-tools-glossary-kt-checklist)

---

## 1. Project context

Nissan-CDC is a **Cockpit Domain Controller** — a single high-performance SoC board running one QNX instance that serves the instrument cluster / cockpit ("meter") plus system-level services. The workspace we are working in:

```text
qnx\
├── meter\                        ← Instrument-cluster side (LG "Cheetah" framework)
│   └── cheetah\
│       ├── CmnBase\              ← Common framework: CReceiver, CTimer, CSender,
│       │   └── utils\            ←   CMqReceiver, CConnManager  (IPC + timer core)
│       ├── CmnOSAL\              ← OS Abstraction Layer: CQnxOSA / CLinuxOSA,
│       │                            CQnxWatchdog / CLinuxWatchdog
│       ├── MgrTsk\               ← Process/watchdog manager: launches & monitors all
│       │   └── TaskParser.py     ←   manager processes (generates g_TaskList from *.conf)
│       ├── MgrSys, MgrGfx, MgrHWIO, MgrODI, mgrsafetymonitor, mgrsafetytelltale, ...
│       └── clusterapp\, recoveryuiapp\
└── system\                       ← System services
    ├── mgrcsm\                   ← ★ MgrCSM: Ethernet switch monitoring service (our service)
    │   ├── service\Common\       ← Main.cpp, CMgrCSM.cpp, CEthernetMonitor.cpp
    │   ├── service\Std_Variant\  ── variant builds (Std / High)
    │   ├── service\High_Variant\
    │   └── ethhal\               ← eHAL + Broadcom SDK (BCMLIB / bcm_rpc_proxy), build scripts
    ├── ehal\                     ← Ethernet HAL (published library: include/, interface/)
    ├── confighub\, dlt-daemon\, earlycamera\, factorycmdservice\
    ├── lifecyclemanager\, mgrservice\ (service manager = watchdog servant), mgrtime\,
    ├── mgrupdate\ (OTA), mgraudio\, mgrmc\, recoveryusbservice\ ...
    └── vendor\broadcom\ethsdk\
```

**Where our Ethernet work sits**

- `MgrCSM` (DLT app id `MCSM`) is a *system*-level QNX process: it monitors the **Ethernet switch** (Broadcom, driven through **eHAL** / BCM RPC proxy) — link status, link-down counters, FCS error counters, SQI (signal quality index), raises **DTCs**, reports to MgrMC/ODI, and participates in the platform **watchdog**, suspend/resume and FOTA flows.
- It is started **after** `MgrTsk` (see [Its service conf](../system/mgrcsm/service/conf/cdc.MgrCSM.conf)): `"Unit": { "After": "MgrTsk", "Requires": ["MgrTsk"] }`, `"Service": { "ExecStart": "/mnt/app/bin/MgrCSM", "Dltappid": "MCSM", "Priority": 0 }`.

Everything in this document is grounded in the real code listed above; each section shows **which file proves what**.

---

## 2. What is QNX and why is it special

### 2.1 One-line definition

**QNX (QNX Neutrino RTOS)** is a **hard real-time, POSIX-certified, microkernel** operating system designed for embedded/safety-critical environments (automotive cluster/cockpit, medical, industrial). In this project it is the OS running on the Nissan CDC SoC (AArch64 build — see the `aarch64/` build trees everywhere and QNX `.qnx_internal.mk` files).

### 2.2 The microkernel is *the* speciality

A traditional (monolithic) kernel puts drivers, file systems and the network stack **inside kernel space**. In QNX almost nothing runs in kernel space:

- The kernel (Neutrino, `procnto*`) only implements: threads/scheduling, timers, **message-passing IPC**, interrupts and memory management.
- Everything else — process manager, file systems, device drivers, the network stack (`io-pkt`), even the watchdog device library — runs as **ordinary user processes** you can kill/restart without rebooting the OS.

```mermaid
flowchart TB
    subgraph MONO ["Monolithic kernel (Linux-classic)"]
        direction TB
        U1["User apps"] -->|syscall| K1["Kernel: scheduler + drivers + FS + netstack<br/>(fault = whole system down)"]
    end
    subgraph MICRO ["QNX microkernel"]
        direction TB
        U2["User processes:<br/>MgrTsk, MgrCSM, eHAL consumer apps,<br/>devc, io-pkt, FS, dlt-daemon, servicemanager"]
        MK["Neutrino microkernel:<br/>threads, ScheduleQ, timers,<br/>MsgSend/MsgReceive, interrupts"]
        U2 -->|synchronous message passing| MK
    end
```

**Consequences we rely on daily in this project:**

| Property | Meaning for Nissan-CDC |
|---|---|
| **Fault isolation** | A driver or manager process crash does not kernel-panic. `MgrTsk` / servicemanager can re-spawn it (see §7.5 watchdog chain). |
| **Deterministic IPC** | `MsgSend/MsgReceive/MsgReply` are synchronous; a server is scheduled *when it has work*, and **inherits the caller's priority** — no random latency spikes like async daemons. |
| **Everything is a resource manager** | Hardware appears as `/dev/...` paths; the watchdog reach is via a runtime-loaded library `CQnxWatchdog` → `dlopen("/base/usr/Inc/lib/libOS.so.1")` + `dlsym("IsWdtReset"/"WdtControl"/"Kick")` (see [CQnxWatchdog.cpp](meter/cheetah/CmnOSAL/CQnxWatchdog.cpp)). |
| **POSIX API** | The same source builds on Linux and QNX — that is exactly why `CmnOSAL` has `CQnxOSA.cpp` **and** `CLinuxOSA.cpp` behind one `IOSA` interface, selected by `_SUPPORT_QNX_` / `_SUPPORT_LINUX_` compile switches. |
| **Small, inspectable kernel** | `pidin`, kernel profiling and `tracelogger` give real scheduling data (§10). |

### 2.3 QNX vs the alternatives you will be asked about

| Aspect | **QNX Neutrino** | Linux (GPOS) | FreeRTOS / classic RTOS | VxWorks / Integrity |
|---|---|---|---|---|
| Kernel model | **Microkernel**; drivers/FS/net are user processes | Monolithic (+ optional modules) | Very small, flat (no processes, just tasks) | Monolithic-ish / certified kernels |
| Real-time | **Hard RT**, deterministic, bounded kernel preemption | Soft RT unless PREEMPT_RT patches | Hard RT | Hard RT (VxWorks), certified (Integrity) |
| Scheduler | Fixed-priority **FIFO** default (256 levels), RR optional, APS module | CFS (fair-share, time-slice) | Fixed-priority (typically 32–56 levels) | Fixed-priority + AE partitions |
| IPC | **Synchronous message passing** as first class + pulses/mqueues | Pipes/sockets/semaphores; drivers `ioctl` | Queues/semaphores | Similar sockets/windmailboxes |
| Priority handling | 0–255, priority inheritance on **mutexes and message passing** | nice values, CFS weights, RT classes | Low count, manual | Similar |
| Drivers crash | Restart the driver process | Kernel module crash → panic | N/A (in-loop) | Depends |
| POSIX | Certified | Mostly | Partial | Partial/proprietary |
| Typical use | Automotive cluster/CDC, safety-critical | IVI, backend, servers | MCU-class | Avionics/legacy automotive |

**QNX specialities (memorize these 6 bullets for the KT):**

1. True **microkernel** → fault containment + restartable OS services.
2. **Message passing is the design foundation** — not an add-on; even device access (`open/devctl`) is message passing to a resource-manager process.
3. **256-priority O(1) scheduler**, FIFO-first, real-time deterministic.
4. **Priority-inheritance everywhere it matters** (mutexes and `MsgSend`/pulses with `SIGEV_PULSE_PRIO_INHERIT`) → avoids classic priority inversion.
5. **POSIX conformance** → portable application code (proven by the OSAL design in this repo).
6. Optional **Adaptive Partitioning Scheduler (APS)** to guarantee CPU budgets per group of threads.

---

## 3. Processes and threads in QNX

### 3.1 Object model

- **Process** (`pid`): owns address space, file descriptors, channels; contains ≥1 thread. Costs more to create than a thread.
- **Thread** (`tid`, per-process): owns stack + registers; the *last word in QNX scheduling* — QNX schedules **threads, not processes**.
- **Channel / Connection**: channel = kernel receive point in a process (`name_attach()`), connection (`coid`) = client's handle to that channel.
- **Pulse**: a small (8-byte) pre-defined asynchronous message — QNX's "signal light instead of a phone call".
- **sigevent**: a kernel event descriptor — how *timers/interrupts* notify you (pulse, thread wakeup, signal, ...).

### 3.2 Threads in this project

Each manager (MgrTsk, MgrCSM, ...) = **one QNX process** with these threads:

| Thread | Where created | Role |
|---|---|---|
| **Main thread** | process start | Runs `main()` → `DoProcess()` → init → `CreateReceiver()` enters blocking loop |
| **`<ProcName>-mq-recv`** | `CMqReceiver` (a `Thread`, named via `pthread_setname_np(pthread_self(), GetProcName() + "-mq-recv")` — see [CMqReceiver.cpp:60](meter/cheetah/CmnBase/utils/CMqReceiver.cpp)) | Blocks on POSIX `mq_receive()`; when an mqueue message arrives, forwards it into the process channel with QNX `MsgSend()` |
| **Timer callback threads** | kernel, on expiry of a timer registered with `SIGEV_THREAD_INIT` (see §6) | Runs the registered `std::function` (e.g. `CMgrCSM::isTimerCallback`) |
| **MgrTsk monitor thread** | [CMonitorThread.cpp](meter/cheetah/MgrTsk/CMonitorThread.cpp) / [CMonitorProc.cpp](meter/cheetah/MgrTsk/CMonitorProc.cpp) | Periodically checks all manager processes alive; restarts dead ones |
| **servicemanager watchdog thread(s)** | `mgrservice` | Receives periodic `IDM_WATCHDOG_KICK` from every manager; if a kick stops → triggers recovery/reset |

> Key idea to present in the KT: **in QNX the scheduler does not see "MgrCSM"; it sees the threads inside it.** Priorities are therefore assigned per *thread* (`pthread_setschedparam`) or per *process* (`sched_setparam`), exactly what `CQnxOSA::SetPriority` does (§5).

---

## 4. Scheduling algorithm

### 4.1 The answer: fixed-priority, preemptive, mostly **FIFO**

What QNX Neutrino uses (and therefore what our Nissan-CDC image uses):

1. **Default policy: `SCHED_FIFO` (fixed-priority first-in-first-out, "preemptive priority")**
   - 256 priority levels: **0 – 255, higher number = more important**.
   - A running thread keeps running *until it blocks, is preempted by a higher priority, or yields*. No automatic time-slicing between equal-priority threads (that is FIFO behavior).
   - Priority **0** = the idle thread; **interrupts are delivered as high-priority threads** (upper 1xx–2xx region on most BSPs); our app managers live in the low tens by design (default `10` — see [CQnxOSA.cpp:41](meter/cheetah/CmnOSAL/CQnxOSA.cpp): `const int32_t DEFAULT_THREAD_PRIORITY = 10;`).

2. **`SCHED_RR` (round-robin)** — same 0–255 priorities but equal-priority threads share the CPU in time slices. Can be selected per thread with `pthread_setschedparam`/`sched_setscheduler`; the OSAL code keeps the *current policy* and only changes the *priority*:
   ```cpp
   // meter/cheetah/CmnOSAL/CQnxOSA.cpp  (CQnxOSA::SetPriority)
   pthread_getschedparam(pthread_self(), &policy, &param);   // keep existing policy
   param.sched_priority = DEFAULT_THREAD_PRIORITY - prio;    // nice-like value → QNX priority
   pthread_setschedparam(pthread_self(), policy, &param);    // policy unchanged
   ```

3. **`SCHED_SPORADIC` (POSIX)** and the **Adaptive Partitioning Scheduler (APS)** exist in Neutrino for guaranteed-budget/CPU-partitioning use-cases; our build ships with default FIFO scheduling — worth mentioning as a QNX speciality, but not configured in this project.

### 4.2 Scheduling logic (how the kernel actually decides)

```mermaid
flowchart TD
    A["Timer / interrupt / syscall /<br/>MsgSend-Reply / thread ready"] --> B{Any higher-priority<br/>thread READY?}
    B -- yes --> C["Preempt: save current thread context,<br/>enqueue to READY queue of its priority"]
    B -- no --> D["Continue running thread"]
    C --> E["Scheduler picks the<br/>HIGHEST priority non-empty<br/>READY queue (O(1) table of 256)"]
    E --> F{Policy of that queue?}
    F -- FIFO --> G["Run at head until<br/>block/preempt/yield"]
    F -- RR --> H["Run for time slice,<br/>then rotate within same priority"]
    G --> I["On block: thread moves to<br/>BLOCKED/WAIT state (e.g. MsgReceive)"]
    H --> I
    I --> A
```

**Priority inheritance (the anti-inversion logic) — two mechanisms you must know for this project:**

- **Mutexes:** a thread holding a lock inherits the priority of the highest-priority thread waiting on it (`PTHREAD_PRIO_INHERIT`, default when enabled) → prevents the "low-priority holder starves high-priority waiter" classic bug.
- **Message passing:** a server thread that does `MsgReceive()` is temporarily **boosted to the priority of the client whose message it is handling**, so a high-priority requester (e.g. a safety telltale request) is served before everyone queued ahead. Pulses follow the same idea: `SIGEV_PULSE_INIT(..., SIGEV_PULSE_PRIO_INHERIT, ...)` in [CTimer.cpp](meter/cheetah/CmnBase/utils/CTimer.cpp) makes a timer pulse be delivered *at the priority of the sender context it is attributed to* — the receiver therefore processes it with the right urgency.

### 4.3 Worked micro-example (use this in the KT session)

| Thread | Priority | Behaviour |
|---|---|---|
| T1 Idle | 0 | nothing |
| T2 1-s DTC timer callback (MgrCSM) | 10 | runs `errorHandler()` (~2 ms) every 1 s |
| T3 mq-recv forwarder | 10 | wakeup-driven, steals < 1 ms |
| T4 Driver interrupt thread | e.g. 120 (BSP) | preempts *everything* when an IRQ fires |

Timeline (single CPU):

```mermaid
gantt
    title Fixed-priority (SCHED_FIFO) behaviour on one core
    dateFormat X
    axisFormat %s
    section pri 10
    T2 DTC callback          :active, 0, 2
    section pri 10
    T2                :0, 1
    T4 interrupt (preempts!)      :crit, 1, 1
    T2 resumes           :0, 2
    section pri 10
    T3 mq-recv        :0, 3
    section pri 10
    CPU idle -> T2 next tick (1s)   :milestone, 990, 4
```

Read it as: *the 1 ms callback is preempted mid-flight by the interrupt thread and simply resumes later; nothing is time-sliced because all app threads share priority 10 and each of them blocks immediately after its work.*

### 4.4 Where the scheduling policy touches *our* code

- All managers are spawned by `MgrTsk` **at the conf-file priority**, then do blocking `MsgReceive()` — i.e. our services are not CPU hogs; they are *event-driven*.
- Periodic work is driven by **kernel timers firing pulses/threads** (§6), not by busy loops.
- The only time we explicitly touch scheduling in code is priority adjustment during spawn (§5.2) and the per-port **PCP queue priorities on the Ethernet switch** — which are *not* OS priorities (do not confuse them! `set_port_vid_and_priority` pri 0–7 in [brcm_util.cpp](system/mgrcsm/ethhal/libEthHal/src/brcm_util.cpp) is the 802.1p CoS priority inside switch frames / CoS queues via `update_cos_vlan(vlan_id, use_queue_priority, queue_priority)`).

---

## 5. Thread priorities and the logic

### 5.1 The mapping rule used in this project: "nice-style" conf value → QNX priority

The service `.conf` files store a `Priority` field in *nice-style* (bigger = lower). The OSAL converts it to a QNX priority:

$$p_{\text{QNX}} \;=\; P_{\text{DEFAULT}} \;-\; p_{\text{conf}}, \qquad P_{\text{DEFAULT}} = 10$$

- `MgrCSM` conf: `"Priority": 0` → QNX priority `10 - 0 = 10` (normal app priority).
- A conf with `"Priority": 3` would run at QNX priority `7` (lower).

Code paths (QNX build):

```cpp
// meter/cheetah/CmnOSAL/CQnxOSA.cpp  — line ~41
const int32_t DEFAULT_THREAD_PRIORITY = 10;

int32_t CQnxOSA::SetPriority(const pid_t pid, const int32_t prio)
{
    struct sched_param param = { 0, };
    if (pid == 0) {                                   // 0 → this *thread*
        pthread_getschedparam(pthread_self(), &policy, &param);
        param.sched_priority = DEFAULT_THREAD_PRIORITY - prio;
        pthread_setschedparam(pthread_self(), policy, &param);
    } else {                                          // specific process
        sched_getparam(pid, &param);
        param.sched_priority = DEFAULT_THREAD_PRIORITY - prio;
        sched_setparam(pid, &param);
    }
    return (result == EOK) ? 0 : -1;
}

int32_t CQnxOSA::GetPriority(const pid_t pid)  // inverse: returns 10 - param.sched_priority
```

> KT sound-bite: **"`SetPriority(0)` touches only the calling thread (`pthread_setschedparam`); `SetPriority(pid)` touches a process (`sched_setparam`). The Linux twin `CLinuxOSA.cpp` implements the same `IOSA` methods with `nice()`/`setpriority()` so upper layers never see the OS."**

### 5.2 Launch-time priority logic in `MgrTsk` (the priority *inheritance by spawn* pattern)

`MgrTsk` reads every `*_*.conf` via [TaskParser.py](meter/cheetah/MgrTsk/TaskParser.py) (which extracts `Name/After/Requires/ExecStart/Priority/Dltappid` into `g_TaskList`, an array with `int16_t priority` per manager), then spawns each process *at its own priority* so the child **inherits** it:

```cpp
// meter/cheetah/MgrTsk/CMgrTsk.cpp  (process launch)
int32_t curPriority   = OSAL::GetPriority(0);
OSAL::SetPriority(0, g_TaskList[iLaunchProc].priority);   // drop to child's conf priority
const pid_t pid = OSAL::SpawnProcess(ucProcPath, arg_list, false);  // QNX spawnv(P_NOWAIT,…)
OSAL::SetPriority(0, curPriority);                        // restore MgrTsk's own priority
m_pData->SetPid(iLaunchProc, pid);
```

And under the hood the QNX spawn is:

```cpp
// meter/cheetah/CmnOSAL/CQnxOSA.cpp
pid_t CQnxOSA::SpawnProcess(const char* path, const char* const argv[], const bool bIsWait, int32_t* rStatus)
{
    int32_t mode = bIsWait ? P_WAIT : P_NOWAIT;
    pid_t pid = static_cast<pid_t>(spawnv(mode, path, const_cast<char* const*>(argv)));
    ...
}
```

**Why this matters:** QNX children inherit the creating thread's priority at `spawn` time. Temporarily re-prioritising the parent before `spawnv()` is the clean way to give every manager its conf-defined QNX priority — no extra privileges or `chrt` needed.

### 5.3 Priority summary table for the platform (what to draw on the whiteboard)

| Thread / process | Rough QNX priority | Source of truth |
|---|---|---|
| Idle | 0 | kernel |
| Managers & services incl. **MgrCSM** (conf `Priority: 0` → 10) | ~10 | each `*.conf` → `g_TaskList` → spawn-time set |
| GUI/compositor workers | typically ≤ 10 (per conf) | same mechanism |
| Drivers / resource managers | per BSP, higher than apps | BSP/`mkqimage` |
| Interrupt threads | high (BSP-defined, upper range) | kernel + BSP |
| Priority-inherited sections | momentarily boosted | mutex / MsgSend / `SIGEV_PULSE_PRIO_INHERIT` |

*(Exact numbers per manager come from the corresponding `conf/*.conf` — showTask `pidin info`/`pidin priority` on target to print the real table during KT.)*

---

## 6. Timers

### 6.1 QNX kernel timer model (the theory)

- A QNX timer is a **kernel object attached to a thread/context** which, on expiry, delivers a **`struct sigevent`** — the *notification method* is your choice:
  - **`SIGEV_PULSE_INIT(&ev, coid, prio, code, value)`** → send an 8-byte **pulse** to a channel (non-blocking; the worker of choice).
  - **`SIGEV_THREAD_INIT(&ev, func, value, attr)`** → **spawn/callback**: kernel calls `func(sigval)` (in a helper thread).
  - `SIGEV_SIGNAL`, `SIGEV_INTR`, ... (less used here).
- Creation/arming is the standard POSIX pair, **plus `CLOCK_MONOTONIC` for safety** (immune to wall-clock/NTP jumps):
  ```c
  timer_create(CLOCK_MONOTONIC, &sigevent, &timerid);   // one kernel timer object
  timer_settime(timerid, 0, &itime, NULL);              // it_value = first expiry
                                                        // it_interval = 0 → one-shot, else period
  timer_delete(timerid);       // destroy
  timer_gettime(timerid, &remaining);                   // inspect
  timer_getoverrun(timerid);                            // missed expiries when receiver is too slow
  ```
- Resolution: the kernel clock tick (default 1 ms; `ClockPeriod()`/BSP can refine). Timers never drift from the app loop — they are **kernel-side**, not software sleep loops.

### 6.2 The project's timer framework: `CTimer` (CmnBase)

Single wrapper used by **every manager** (incl. MgrCSM): [CTimer.h](meter/cheetah/CmnBase/CmnInc/Utils/CTimer.h) + [CTimer.cpp](meter/cheetah/CmnBase/utils/CTimer.cpp). It is a singleton (`CTimer : Singleton<CTimer, CMutex>`) with a lifecycle map:

```cpp
std::map<int32_t, std::tuple<timer_t, bool, std::function<void(const int32_t)>>> m_timerList;
//           user timerId  →  (kernel timer_t, hasCallback?, callback)
```

The complete logic, in one flow:

```mermaid
sequenceDiagram
    participant App as Manager (e.g. CMgrCSM)
    participant CT as CTimer (singleton)
    participant K as QNX Kernel
    participant CB as TimerHandler thread
    App->>CT: SetTimer(id, sec, msec, bInterval, pCbFunc)
    CT->>CT: if id already exists -> KillTimer (AUTO kill + recreate)
    alt pCbFunc != null
        CT->>K: SIGEV_THREAD_INIT(&ev, TimerHandler, id, NULL)
    else no callback
        CT->>K: SIGEV_PULSE_INIT(&ev, coid, SIGEV_PULSE_PRIO_INHERIT, TIMER_PULSE_CODE, id)
    end
    CT->>K: timer_create(CLOCK_MONOTONIC, &ev, &timerid)
    CT->>K: timer_settime(it_value = sec/msec, it_interval = bInterval ? same : 0)
    CT->>CT: m_timerList[id] = (timerid, hasCb, pCbFunc)
    Note over K: ... time passes ...
    K-->>CB: expiry (sigval.sival_int = id)
    CB->>CT: lock mutex, look up id, fetch callback, unlock
    CB->>App: callback(id)  [else pulse TIMER_PULSE_CODE -> DispatchMessage()]
```

Implementation details worth calling out (all verifiable in [CTimer.cpp](meter/cheetah/CmnBase/utils/CTimer.cpp)):

1. **Notified callback-mode** (`SIGEV_THREAD_INIT` → `TimerHandler(union sigval)`) is used **whenever a `std::function` callback is registered**. `TimerHandler` looks the id up under the singleton's mutex (so a `KillTimer` racing an expiry cannot crash), then runs the callback *outside* the lock.
2. **Pulse-mode** (`SIGEV_PULSE_INIT` with `TIMER_PULSE_CODE`) is used otherwise: the kernel sends an 8-byte pulse with the `timerId` as `value`; the process's `CReceiver` loop gets `rcvid == 0`, sees `pulse.code == TIMER_PULSE_CODE`, and `DispatchMessage()` routes it (this is why `CMgrCSM::DispatchMessage` starts with `if (code == TIMER_PULSE_CODE) isTimerCallback(value);` — see [CMgrCSM.cpp](system/mgrcsm/service/Common/CMgrCSM.cpp)).
3. **Periodic vs one-shot**: `bInterval == true` ⇒ both `it_value` and `it_interval` set (self-re-arming kernel timer); `false` ⇒ `it_interval = {0,0}` (fires once).
4. **Re-arming the same id**: `SetTimer()` on an existing id *auto-kills* the old kernel timer first ("TIMER AUTO kill" log) — prevents duplicates.
5. **`CLOCK_MONOTONIC`** is hard-coded: suspend/wake or NTP corrections never distort watchdog/monitor cadence.
6. **The "900 timers" fix**: connection ids (`coid`) are a limited per-process resource; older code exhausted them after ~900 timer recreations, fixed by reusing a stored connection (`GetConnectionId`, see the comment *“Fix issue when timer is created more than 900 times”*).
7. **Inspection APIs**: `KillTimer → timer_delete`, `KillAllTimers`, `GetRemainTime → timer_gettime` (+ the commented `timer_getoverrun` debug aid) — handy when an Ethernet-team timer looks "late".

### 6.3 The timers MgrCSM actually runs (learn these three cold)

```cpp
// system/mgrcsm/service/Common/CMgrCSM.cpp — CMgrCSM::DoProcess()
SetTimer(innerTimer_t::ID_TIMER_ETHERNET_DIAGNOSE, 10, 0, true,  pCbFunc); // every 10 s
SetTimer(innerTimer_t::ID_TIMER_ETHERNET_DTC_NOTI,  1, 0, true,  pCbFunc); // every 1 s
SetTimer(MGRCSM_WATCHDOG_KICK_VALUE /*0x5678*/,    10, 0, true,  pCbFunc); // every 10 s
SendMessage(servicemanager::NAME, IDM_WATCHDOG_KICK, &watchdogTimeoutSec /*30s*/, sizeof(...));
CreateReceiver();   // enter blocking MsgReceive loop
```

| Timer id | Period | What it does (`isTimerCallback`) |
|---|---|---|
| `ID_TIMER_ETHERNET_DIAGNOSE` | **10 s** | `pEthDidMonInstance->monitoringDid()` — the DID/status diagnostic sweep (link state per port via eHAL). Suspended state is propagated via `mIsSuspended` |
| `ID_TIMER_ETHERNET_DTC_NOTI` | **1 s** | `pEthDtcMonInstance->errorHandler()` — evaluates link-down / FCS-error counters vs thresholds and raises/clears DTCs unless `mIsSuspended` |
| `MGRCSM_WATCHDOG_KICK_VALUE = 0x5678` | **10 s** | `SendMessage(servicemanager::NAME, IDM_WATCHDOG_KICK, &watchdogTimeoutSec)` with `watchdogTimeoutSec = 10 × 3 = 30 s` — the MgrCSM heartbeat; if the 30 s reservation expires without a kick, servicemanager treats MgrCSM as dead (recovery) |

The watchdog library itself is reached through the OSAL: [CQnxWatchdog.cpp](meter/cheetah/CmnOSAL/CQnxWatchdog.cpp) `dlopen`s a platform watchdog library and binds `IsWdtReset`, `WdtControl`, `Kick` by `dlsym` — the microkernel/resource-manager design (hardware behind a loadable service) in action.

> **Timing correctness guarantee to explain in KT:** because the periods come from *kernel timers*, the 1 s DTC evaluation stays 1 s even if one evaluation takes longer than expected — the next expiry is already queued in the kernel (and `timer_getoverrun` can even tell us when we lag behind).

---

## 7. IPC

### 7.1 The topology

```mermaid
flowchart LR
    subgraph P1 ["process A (e.g. MgrODI)"]
        S1[CSender] -->|"ConnectAttach(…chid)"| C
        S1 -->|MsgSendPulse(coid, -1, procId, (cmd«16)|value)| CH
        M1[CMqReceiver thread -mq-recv] -->|mq_receive; then MsgSend| CH
        Q1[(POSIX mqueue)]
        M1 --> Q1
    end
    CH(("Channel of process B<br/>name_attach(procName) → chid"))
    subgraph P2 ["process B (MgrCSM)"]
        R[CReceiver<br/>MsgReceive loop] --> D[DispatchMessage<br/>/ isTimerCallback]
    end
    CH --> R
```

### 7.2 Receiver side — the heart of every manager

- [CConnManager.cpp](meter/cheetah/CmnBase/utils/CConnManager.cpp): every process registers itself in the pathname space at construction: `name_attach(NULL, GetProcName(), 0)` → returns `m_attach->chid`. Other processes can find the channel *by name*.
- [CReceiver.cpp](meter/cheetah/CmnBase/CReceiver.cpp): `CreateReceiver()` (called last in `DoProcess()`) runs:

```cpp
m_rcvid = MsgReceive(m_chid, buf, sizeof(_buffer), &msg_info);  // blocks the thread — 0% CPU
if (m_rcvid == 0)          HandlePulseMessage(_pulse*)          // pulses (incl. TIMER_PULSE_CODE)
else                       HandleMqMessage / HandleSyncMessage  // messages; sync answered by MsgReply
```

- **`MsgReceive` receives *both* QNX-native messages and pulses on one channel** — and because the thread simply blocks, a sleeping MgrCSM consumes no CPU (FIFO scheduling of blocked threads).
- The [CMqReceiver](meter/cheetah/CmnBase/utils/CMqReceiver.cpp) companion thread bridges the legacy POSIX-mqueue channel into the native one: `mq_receive()` → `MsgSend()` into `chid` (connected via `ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0)`), so old mqueue producers keep working unchanged.

### 7.3 Sender side — pulses to peer channels

[CSender.cpp](meter/cheetah/CmnBase/utils/CSender.cpp):

```cpp
msg = (cmd << 16) | (data & 0x0000FFFF);
nRetVal = MsgSendPulse(coid, -1 /*priority: inherit*/, GetProcId(), msg);
if (nRetVal == -1) { coid = GetConnectionIdRefresh(dest); MsgSendPulse(coid, -1, GetProcId(), msg); }
```

- Async, tiny, cannot fail the *sender* (no waiting) → used for all notifications (`IDS_UPDATE_*`, `IDM_*`).
- Priority `-1` + `SIGEV_PULSE_PRIO_INHERIT` = the pulse is queued so the receiver effectively processes it at the right urgency (priority inheritance, §4.2).

### 7.4 CMgrCSM dispatch — where all three concepts meet

```cpp
// system/mgrcsm/service/Common/CMgrCSM.cpp
void CMgrCSM::DispatchMessage(const ProcId code, const int16_t cmd, const int16_t value,
                              const void* pData, const size_t size) {
    if (code == TIMER_PULSE_CODE) {           // ← from kernel timers (§6)
        isTimerCallback(value); return;
    }
    switch (cmd) {
      case IDS_UPDATE_GET_LINKDONW_COUNTER:          // ← from mgrdiagbridge (DID client)
      case IDS_UPDATE_ACTIVATE_LINKDONW_COUNTER:     //    counter activation / thresholds
      case IDS_UPDATE_GET_FCSERROR_COUNTER:
      case IDS_UPDATE_SET_FCSERROR_COUNTER_THRESHOLD: ...
      case IDM_MCSM_MHWIO_ETH_SWITCH_ERROR_NOTIFICATION: linkdownvaltoMC(...);   // → MgrMC
      case IDM_FOTA_UPGRADE_START_NOTIFICATION: handleFotaUpgradeStartNotification(...);
      case IDM_HOST_PREPARE_SUSPEND / IDM_HOST_RESUME:  handlePrepareSuspend()/handleResume();
      case IDM_WATCHDOG_KICK_CONFIRM: ...
    }
}
```

### 7.5 The watchdog chain (have this diagram ready for questions)

```mermaid
sequenceDiagram
    participant T as MgrCSM timer every 10s
    participant M as MgrCSM
    participant SM as servicemanager (watchdog servant)
    participant HW as HW watchdog (via CQnxWatchdog/LibOS.so)
    T->>M: timer 0x5678 fired
    M->>SM: SendMessage(IDM_WATCHDOG_KICK, watchdogTimeoutSec=30s)
    Note over SM: postpones its requirement to kick HW by 30s
    SM->>HW: periodic Kick() as long as ALL managers report alive
    Note over M,HW: If MgrCSM hangs → kicks stop → SM calls IsWdtReset/WdtControl<br/>→ recovery/reset (isTimercallback MGRCSM_WATCHDOG_KICK_VALUE)
```

Supporting evidence: `MGRCSM_WATCHDOG_KICK_VALUE 0x5678`, `watchdogTimeoutSec = 10×3` in [CMgrCSM.cpp](system/mgrcsm/service/Common/CMgrCSM.cpp); the dlopen/dlsym watchdog binding in [CQnxWatchdog.cpp](meter/cheetah/CmnOSAL/CQnxWatchdog.cpp); MgrTsk's own monitor thread in [CMonitorThread.cpp](meter/cheetah/MgrTsk/CMonitorThread.cpp).

---

## 8. MgrCSM deep dive

### 8.1 What the service is responsible for

`MgrCSM` (DLT app `MCSM`) is the **health & diagnostics guardian of the in-vehicle Ethernet switch** (Broadcom device behind **eHAL** and the BCM SDK **RPC proxy**). Responsibilities visible in code:

1. **Port link monitoring** — fixed port set `mPortArr = { PORT_PCU, PORT_CAMERA, PORT_QNX, PORT_GVM }` ([CEthernetMonitor.cpp](system/mgrcsm/service/Common/CEthernetMonitor.cpp)); per-port DTC mapping `mPortTodtcCode = { {PORT_PCU, DTC_GET_PCU_LINKDOWN_CHK}, {PORT_CAMERA, DTC_GET_CAMERA_LINKDOWN_CHK}, {PORT_QNX, DTC_GET_QNX_LINKDOWN_CHK}, {PORT_GVM, DTC_GET_GVM_LINKDOWN_CHK} }`.
2. **Link-down & FCS-error counters** with diagnostic activation/deactivation and **threshold** commands from the diagnostic stack (`IDS_UPDATE_(GET|ACTIVATE|DEACTIVATE)_LINKDONW_COUNTER`, `..._FCSERROR_COUNTER`, `IDS_UPDATE_SET_*_THRESHOLD`), including "deactivate = reset counter to 0" semantics.
3. **DTC evaluation every 1 s** (`errorHandler()`) — compares counters against thresholds (`mNoOfLinkDownThreshold = 20`, `mNoOfFcsErrThreshold = 20`, trespass caps 10000), tracks `mLastDtcStatus`, and reports **DTC 0x932F/0x8F/0x49** family results per port.
4. **SQI (signal quality index)** per port, worst-value aggregation: `getSqiWorstValue()`, `percentageOfSQI()` with `SQIMINVAL = 0`, `SQIMAXVAL = 7`.
5. **MC/master-control notification** of link-down value: `linkdownvaltoMC()` on `IDM_MCSM_MHWIO_ETH_SWITCH_ERROR_NOTIFICATION` (switch error from MgrHWIO).
6. **BCM RPC-proxy supervision** — `checkAndRecoverBcmRpcProxy()` / `restartBcmRpcProxy(bool)` with `BCM_RPC_POST_RECOVERY_VERIFY_SEC = 3`: if the proxy that fronts the Broadcom SDK dies, CSM restarts it and re-verifies after 3 s. (This is exactly the "restart the driver process, not the OS" microkernel story — §2.2.)
7. **Power lifecycle** — participates in `IDM_HOST_PREPARE_SUSPEND/RESUME/SHUTDOWN` (stops its DTC evaluation while suspended, reports completion to servicemanager) and in **FOTA** upgrade windows (`IDM_FOTA_UPGRADE_START/STOP_NOTIFICATION` freeze monitoring during flash).
8. **Watchdog heartbeat** as described in §7.5.

Variant split: `service/Std_Variant/*` vs `service/High_Variant/*` (compile flag `HIGH_VARIANT_SUPPORT`) gives different switch configurations/port feature sets, behind identical base classes (`CEthernetMonitor`, `CEthernetInfo`, `CPacketLogger`).

### 8.2 The monitoring algorithm (logic walkthrough)

```mermaid
flowchart TD
    A["1s timer: ID_TIMER_ETHERNET_DTC_NOTI"] --> B{mIsSuspended?}
    B -- yes --> Z["skip (suspend phase)"]
    B -- no --> C["errorHandler(): read switch status via eHAL<br/>(link state, FCS counters, link-down counters)"]
    C --> D{counter > threshold?}
    D -- "no" --> E["clear/mark PASS per port"]
    D -- "yes" --> F["increment trespass counters, set FAIL for port,<br/>emit per-port DTC (e.g. DTC_GET_QNX_LINKDOWN_CHK)"]
    F --> G["linkdownvaltoMC → notify MgrMC (mclinkdownval)"]
    E --> H["10s timer: monitoringDid() → DID sweep & packet statistics<br/>(CPacketLogger, CEthernetInfo)"]
    F --> H
```

The per-port state machine transitions `R_FAIL_LINK → DOWN_LINK/UP_LINK` (enum `link_t`) with `mPrevLinkStatus/mCurrLinkStatus` arrays and per-port `mDtcCheckCount` debouncing — standard "N consecutive confirmations before raising DTC" logic; be ready to explain the debounce counts on the whiteboard.

### 8.3 Ethernet-team-three-layers recap

| Layer | Component | File hint | Talks to |
|---|---|---|---|
| Service logic | `CMgrCSM`, monitors, packet logger | `system/mgrcsm/service/**` | CMnBase IPC, timers (§6–7) |
| Hardware abstraction | **eHAL** (`ehal.cpp`: `get/set_port_vid_and_priority` with pri 0–7 check, `update_cos_vlan(vlan_id, use_queue_priority, queue_priority)`) | `system/mgrcsm/ethhal/libEthHal/**`, published in `system/ehal/` | switch registers via |
| Vendor SDK | **BCM SDK + RPC proxy** (`xcvr_*`, `bcm_switch_*` calls, `bcmlib/bcm_rpc_proxy`) | `system/mgrcsm/ethhal/bcmlib/**`, `vendor/broadcom/ethsdk` | physical switch ASIC |

> Distinguish clearly in KT: **OS thread priority (0–255, §5) vs switch CoS/PCP priority (0–7 per 802.1p tag, `set_port_vid_and_priority`) vs CoS queue mapping (`update_cos_vlan`)** — three different "priorities" in one screen.

### 8.4 Unit tests / mocks for onboarding

- `system/mgrcsm/unittests/` and `meter/cheetah/CmnBase/unittests/` are gmock-based; note the QNX-API stubs like [UT_GMOCK_CReceiver_QNX.cpp](meter/cheetah/CmnBase/unittests/testscripts/UT_GMOCK_CReceiver_QNX.cpp) that fake `MsgReceive`/`MsgReply`, and `CTimer` QNX fixtures `UT_GMOCK_CTimer_QNX.cpp` — ideal material to *demonstrate* the timer and IPC logic without hardware.

---

## 9. Cheat sheet

| QNX API | Purpose | Used in (this repo) |
|---|---|---|
| `name_attach()`, channel id | create named channel | [CConnManager.cpp](meter/cheetah/CmnBase/utils/CConnManager.cpp) |
| `MsgReceive/MsgReply` | blocking server loop, sync answer | [CReceiver.cpp](meter/cheetah/CmnBase/CReceiver.cpp) |
| `MsgSendPulse` | async 8-byte notification | [CSender.cpp](meter/cheetah/CmnBase/utils/CSender.cpp) |
| `ConnectAttach/_NTO_SIDE_CHANNEL` | client handle to channel | [CMqReceiver.cpp](meter/cheetah/CmnBase/utils/CMqReceiver.cpp) |
| `timer_create(CLOCK_MONOTONIC)`, `timer_settime`, `timer_delete`, `timer_gettime`, `timer_getoverrun` | kernel timers | [CTimer.cpp](meter/cheetah/CmnBase/utils/CTimer.cpp) |
| `SIGEV_THREAD_INIT` / `SIGEV_PULSE_INIT` / `SIGEV_PULSE_PRIO_INHERIT` | timer notification modes | [CTimer.cpp](meter/cheetah/CmnBase/utils/CTimer.cpp) |
| `pthread_getschedparam/setschedparam`, `sched_getparam/setparam` | thread/process priorities | [CQnxOSA.cpp](meter/cheetah/CmnOSAL/CQnxOSA.cpp) |
| `spawnv(P_WAIT/P_NOWAIT)` | process creation | `CQnxOSA::SpawnProcess`, invoked from [CMgrTsk.cpp](meter/cheetah/MgrTsk/CMgrTsk.cpp) |
| `mq_open/mq_receive` (+ bridge thread) | POSIX mqueue compatibility | [CMqReceiver.cpp](meter/cheetah/CmnBase/utils/CMqReceiver.cpp) |
| `devctl(DCMD_PROC_MAPDEBUG_BASE)` on `/proc/<pid>/as` | find PID by process name | `CQnxOSA::GetPid` |
| `dlopen/dlsym` (watchdog lib) | HW watchdog control | [CQnxWatchdog.cpp](meter/cheetah/CmnOSAL/CQnxWatchdog.cpp) |
| `pthread_setname_np` | name threads for pidin/DLT | [CMqReceiver.cpp:60](meter/cheetah/CmnBase/utils/CMqReceiver.cpp) |
| `syspage.h`, `procfs.h` | system introspection (CPU/mem) | [CQnxOSA.cpp](meter/cheetah/CmnOSAL/CQnxOSA.cpp) |

**Registering a new periodic job in any manager (Ethernet-recipe):**

```cpp
// inside <MyMgr>::DoProcess(), after CGlobalData::GetInstance()->SetProcName(...)
auto cb = [this](int32_t id){ isTimerCallback(id); };
SetTimer(MY_TIMER_ID /*unique*/, periodSec, periodMsec, /*bInterval=*/true, cb);
// handle the id inside isTimerCallback(id)  →  business logic
CreateReceiver();   // MUST be last — never returns while process runs
```

---

## 10. Tools, glossary, KT checklist

### 10.1 On-target debugging tools (mention/demo if possible)

- `pidin info` / `pidin priority` / `pidin threads` — live process+thread priority table (validate §5).
- `slog2info`, and **DLT** (`dlt-daemon` is in-tree, DLT app `MCSM`) — application logs.
- `tracelogger` + QNX IDE (microkernel tracing) — shows FIFO preemptions, pulses and timer fires (great demo for §4 and §6).
- `qs`/`zdb`? no — for switch-side: eHAL debug/diag modes in `MgrODI`/diag DIDs via `mgrdiagbridge`.
- Unit-test harnesses (gmock) listed in §8.4.

### 10.2 Glossary

| Term | Meaning |
|---|---|
| **CDC** | Cockpit Domain Controller — the head unit/armboard this software targets |
| **QNX / Neutrino** | The hard-RTOS microkernel OS running on the CDC |
| **Channel / coid / chid** | Kernel receive endpoint (`name_attach`) / client connection id |
| **Pulse** | Tiny async pre-defined message; `TIMER_PULSE_CODE` = our timer notifications |
| **sigevent** | Descriptor of *how* the kernel notifies (pulse / thread / signal) on timer or IRQ |
| **FIFO / RR / APS** | Fixed-priority-runnable-till-block / round-robin time-slicing / Adaptive Partitioning Scheduler |
| **OSAL** | OS abstraction (`IOSA` → `CQnxOSA` / `CLinuxOSA`) |
| **MgrTsk** | Process supervisor: spawns all managers (with conf priority), monitors aliveness |
| **MgrCSM** | Ethernet switch monitoring service (this team's service; DLT app `MCSM`) |
| **eHAL / BCM RPC proxy** | Abstraction over the Broadcom Ethernet switch SDK; proxy is restartable |
| **DTC** | Diagnostic Trouble Code (`DTC_GET_*_LINKDOWN_CHK`, FCS errors, 0x932F family) |
| **SQI** | Signal Quality Index per switch port (0–7, worst-of aggregation) |
| **PCP / CoS** | 802.1p frame priority / switch output-queue mapping (`set_port_vid_and_priority`, `update_cos_vlan`) |
| **FIFO** | Also: frame checksum = FCS; don't confuse SCHED_FIFO with FCS counters! |

### 10.3 Suggested 45-minute KT session flow (for the presenter)

1. **5 min** — repo tour: `meter/cheetah` vs `system`, where MgrCSM/eHAL live (§1).
2. **10 min** — QNX microkernel story + comparison table (§2) — draw monolith vs micro.
3. **10 min** — scheduler: 256 priorities, FIFO default, inheritance; live `pidin priority` if on target (§4–5, incl. the `10 − conf_pri` rule from [CQnxOSA.cpp](meter/cheetah/CmnOSAL/CQnxOSA.cpp) and the MgrTsk spawn dance).
4. **10 min** — timers: kernel timer → sigevent → pulse/callback; walk `CTimer::SetTimer` then the three MgrCSM timers (§6) with the 1 s DTC / 10 s DID / 10 s watchdog table.
5. **7 min** — MgrCSM flow end-to-end: `DoProcess → timers → isTimerCallback → errorHandler → DTC → linkdownvaltoMC` and the watchdog chain (§7–8).
6. **3 min** — recap cheat-sheet + Q&A starters: *“What happens if `bcm_rpc_proxy` dies?”* (§8.1-6), *“Why `CLOCK_MONOTONIC`?”* (§6.2-5), *“Who sets priorities and when?”* (§5.2), *“What does `SIGEV_PULSE_PRIO_INHERIT` prevent?”* (§4.2).

### 10.4 FAQ (expected questions & short answers)

- **Q: Does QNX time-slice our managers?** A: Not at the same priority by default (SCHED_FIFO). Tiers come from conf priorities; blocking `MsgReceive` yields naturally. RR can be enabled per-thread but is not used here.
- **Q: Where is the scheduling algorithm implemented in code?** A: In the kernel — never in our code. Our code only *chooses* priorities ([CQnxOSA.cpp](meter/cheetah/CmnOSAL/CQnxOSA.cpp)) and *runs* periodic logic (timers, §6).
- **Q: What if a timer callback takes > period?** A: With `SIGEV_THREAD`, callback invocations can overlap quickly-rising callbacks — `CTimer` protects only bookkeeping (mutex), so keep callbacks short-lived and re-entrant; kernel counters (`timer_getoverrun`) expose lag.
- **Q: Same code on Linux?** A: Yes — the OSAL pattern (`_SUPPORT_QNX_` vs `_SUPPORT_LINUX_`, `CMakeLists` + QNX `.qnx_internal.mk`) keeps every manager compilable on both; timers become `SIGRTMIN`-signal based on Linux (see the `#ifdef _SUPPORT_LINUX_` branch in [CTimer.cpp](meter/cheetah/CmnBase/utils/CTimer.cpp)).
- **Q: How do I test QNX APIs without the target?** A: The gmock stubs under `unittests/testscripts/stub/qnx/` (e.g. `sys/neutrino.h`) mock `MsgReceive`, `ConnectAttach`, etc.

---

*End of Knowledge Transfer document — generated from the actual Nissan-CDC source tree (2026-12); verify file line numbers against your branch if they shift over time.*












# Nissan-CDC — Knowledge Transfer: QNX OS through **MgrCSM** (Ethernet Team)

> **Audience:** Ethernet (Vehicle Network) team joining the Nissan-CDC program
> **Focus:** Everything explained from the **`system/mgrcsm`** folder — the MgrCSM process this team owns. OS theory (QNX scheduling, priorities, timers) is taught *using MgrCSM's own code*. Framework details that live outside `mgrcsm` (CmnBase `CTimer`/`CReceiver`, `CQnxOSA`) are marked ⚙ **[framework]** and kept to what MgrCSM consumes.
> **Companion doc:** [kt.md](./kt.md) — platform-wide QNX KT (deeper OS theory, full framework code walkthroughs).

---

## Table of Contents

1. [MgrCSM — what the process is](#1-mgrcsm--what-the-process-is)
2. [Folder & architecture map](#2-folder--architecture-map)
3. [Startup — `Main.cpp` → `DoProcess()`](#3-startup--maincpp--doprocess)
4. [Threads & thread priorities in MgrCSM (QNX model)](#4-threads--thread-priorities-in-mgrcsm)
5. [Scheduling algorithm QNX uses — and how MgrCSM behaves under it](#5-scheduling-algorithm)
6. [Timers — the ones MgrCSM runs and their exact logic](#6-timers)
7. [IPC — how MgrCSM talks (pulses, messages, diag bridge)](#7-ipc)
8. [Monitoring deep dive — `monitoringDid()`](#8-monitoring-deep-dive--monitoringdid)
9. [DTC state machine — `errorHandler()` (1 s timer)](#9-dtc-state-machine--errorhandler)
10. [LAN physical layer commands — the `bcmphyutil` table](#10-physical-layer-commands--bcmphyutil)
11. [SQI computation](#11-sqi-computation)
12. [BCM RPC-proxy supervision & recovery](#12-bcm-rpc-proxy-supervision--recovery)
13. [Power lifecycle — suspend / resume / FOTA / shutdown](#13-power-lifecycle)
14. [Watchdog chain](#14-watchdog-chain)
15. [Build, tests, on-target debugging](#15-build-tests-debugging)
16. [Glossary + KT Q&A + session plan](#16-glossary--qa--kt-session-plan)

---

## 1. MgrCSM — what the process is

**MgrCSM** is a QNX process on the Nissan CDC head unit that **guards the health of the in-vehicle Ethernet (Broadcom switch + PHYs)**. Its charter, straight from the code:

| Responsibility | Where in code |
|---|---|
| Per-port **link down** detection & counter tracking | `chkLinkDown()`, `sendLinkDownChk()` — [CEthernetMonitorSTD.cpp](system/mgrcsm/service/Std_Variant/CEthernetMonitorSTD.cpp) |
| **FCS error** counter monitoring, auto **power-reset** on threshold | `updateFCSerrorForInterface()`, `powerReset()` (SRS `ETH-NWK-CSM-032a.1`) |
| **DTC raising/clearing** via diag bridge (debounced 5 s) | `sendDtcState()` → `DiagManager::getInstance().setDTC(...)` |
| Diagnostic DID servicing on the 10 s timer | `monitoringDid()` task table — §8 |
| **SQI** (signal quality index) aggregation per port | `setSqiValue()`, `getSqiWorstValue()`, `percentageOfSQI()` — [CMgrCSM.cpp](system/mgrcsm/service/Common/CMgrCSM.cpp) |
| **bcm_rpc_proxy supervision** (restart + verify) | `checkAndRecoverBcmRpcProxy()`, `restartBcmRpcProxy()` |
| Platform **watchdog heartbeat** | 0x5678 timer → `servicemanager` `IDM_WATCHDOG_KICK` |
| Power/OTA cooperation | `IDM_HOST_PREPARE_SUSPEND/RESUME/SHUTDOWN`, `IDM_FOTA_UPGRADE_*` |
| Link-fault notification to master control | `linkdownvaltoMC()` ← `IDM_MCSM_MHWIO_ETH_SWITCH_ERROR_NOTIFICATION` |

**Process identity** ([cdc.MgrCSM.conf](system/mgrcsm/service/conf/cdc.MgrCSM.conf)):

```json
{
  "Name" : "MgrCSM",
  "Unit" : { "After": "MgrTsk", "Requires": ["MgrTsk"] },
  "Service" : {
    "Type": "simple",
    "ExecStart": "/mnt/app/bin/MgrCSM",
    "Restart": "none",
    "Dltappid": "MCSM",
    "Priority": 0
  }
}
```

- Started **after** `MgrTsk` (the supervisor that spawns it with this conf's priority — §4).
- Logging goes to **DLT** (app `MCSM`) and `slogf`; registered in the constructor: `DLT_REGISTER_APP("MCSM", "CSM Manager Application")`.

---

## 2. Folder & architecture map

```text
system\mgrcsm\
├── Makefile                          ← top build entry
├── Inc\                              ← public headers of the service
│   ├── CMgrCSM.h                     ← main class (CReceiver subclass)
│   ├── CEthernetMonitor.h / Std.h / High.h   ← monitoring base + variants
│   ├── CEthernetInfo.h  / Std.h / High.h     ← DID readers (eHAL consumers)
│   ├── CPacketLogger.h  / Std.h / High.h     ← packet/port statistics
│   ├── CEthernetUtils.h              ← shell-command utility
│   ├── EthTypes.h / MgrCsmCmd.h      ← enums: timers, DIDs, DTCs, commands
│   └── ...
├── service\
│   ├── Common\
│   │   ├── Main.cpp                  ← main()
│   │   ├── CMgrCSM.cpp               ← core: timers + dispatch + watchdog + recovery
│   │   ├── CEthernetMonitor.cpp      ← monitoringDid() loop, sendReset()
│   │   ├── CEthernetUtils.cpp        ← executeCommand wrapper
│   │   └── CPacketLogger.cpp         ← base packet statistics
│   ├── Std_Variant\                  ← "standard" build (base head unit): CEthernetMonitorSTD.cpp …
│   ├── High_Variant\                 ← "high" build (extra ports/features): + ARL table etc.
│   ├── SystemUtils\SystemUtils.cpp   ← file/system helpers
│   └── conf\cdc.MgrCSM.conf          ← launch config (↑ above)
├── ethhal\                           ← Broadcom SDK glue: libEthHal (ehal.cpp, brcm_util.cpp),
│                                        bcmlib\bcm_rpc_proxy, build scripts, toolchain cmake
├── unittests\                        ← gmock suites (UT_GMOCK_CEthernetMonitorSTD.cpp, …)
└── lib\, log\, test\
```

Class layout:

```mermaid
classDiagram
    class CReceiver {
        <<framework CmnBase>>
        +CreateReceiver()
        +DispatchMessage()*
    }
    class CMgrCSM {
        -pEthInfInstance : CEthernetInfoStd/High
        -pPktCntInstance : CPacketLoggerStd/High
        -pEthDidMonInstance : CEthernetMonitorStd/High
        -pEthDtcMonInstance : CEthernetMonitorStd/High
        -mSqiWortValues : vector~uint8_t~
        -mIsSuspended : bool
        +DoProcess()
        +DispatchMessage()
        +isTimerCallback(timerId)
        +getSqiWorstValue() / setSqiValue() / percentageOfSQI()
        +checkAndRecoverBcmRpcProxy() / restartBcmRpcProxy()
        +handlePrepareSuspend() / handleResume()
    }
    class CEthernetMonitor {
        <<abstract>>
        +monitoringDid()
        +sendReset()
        +chkPortBusy()*
        +chkComReady()*
        +errorHandler()*
        +powerReset()*
    }
    class CEthernetMonitorStd {
        -mbFcsEnableFlag
        +sendLinkDownChk() -getLinkStatus()
        +updateFCSerrorForInterface() -sendDtcState()
    }
    class CEthernetInfo { <<abstract>> +eth1000BaseT1() +macAddrEcu() +arpTableDiag() ... }
    class CPacketLogger { <<abstract>> +ethMacDiag() +ethOpenTcpUdpPort() }
    class DiagManager { <<mgrdiagbridge lib>> +setDTC(dtc, faultType, pass) }
    CReceiver <|-- CMgrCSM
    CEthernetMonitor <|-- CEthernetMonitorStd
    CEthernetMonitor <|-- CEthernetMonitorHigh : (parallel High variant)
    CMgrCSM o-- CEthernetMonitor : 2 instances (DID monitor, DTC monitor)
    CMgrCSM o-- CEthernetInfo
    CMgrCSM o-- CPacketLogger
    CMgrCSM ..> DiagManager
```

> The same `CMgrCSM` skeleton compiles **Std vs High** with `HIGH_VARIANT_SUPPORT`; the variant factories are picked in the constructor (`make_unique<CEthernetInfoStd>()` vs `<CEthernetInfoHigh>()`).

---

## 3. Startup — `Main.cpp` → `DoProcess()`

```cpp
// system/mgrcsm/service/Common/Main.cpp
int32_t main(int32_t argc, char *argv[]) {
    auto* instance = com::lge::csmmgr::CMgrCSM::getInstance().get();
    if (instance != nullptr) { instance->DoProcess(); }      // never returns while process lives
    ...
}
```

`CMgrCSM` is a **singleton**; its constructor builds everything:

1. `DLT_REGISTER_APP("MCSM", ...)` / `DLT_REGISTER_CONTEXT_LL_TS(dlt_csm, ...)`
2. `mSqiWortValues.assign(MAX_PORT_CNT, 0)` (SQI worst values, 7 slots)
3. Installs the **variant** instances (Std or High) for Inform/PktLog/DID-mon/DTC-mon
4. `systemUtils = std::make_unique<SystemUtils>()`
5. `semaphoreInit()` → `sem_init(&mTimerCallbackSem, 0, 1)` — protects timer-callback re-entry (§6)

Then **`DoProcess()`** — the complete wiring in one screen ([CMgrCSM.cpp](system/mgrcsm/service/Common/CMgrCSM.cpp)):

```cpp
void CMgrCSM::DoProcess(void) {
    auto pCbFunc = [this](int32_t arg) { isTimerCallback(arg); };

    CGlobalData::GetInstance()->SetProcName("MgrCSM");
    auto& diagmgr = DiagManager::getInstance();
    diagmgr.subscribe(static_cast<base::CmnBase*>(this), nullptr);

    auto timerId = SetTimer(innerTimer_t::ID_TIMER_ETHERNET_DIAGNOSE, 10, 0, true, pCbFunc); // 10 s
    auto timerId = SetTimer(innerTimer_t::ID_TIMER_ETHERNET_DTC_NOTI,   1, 0, true, pCbFunc); //  1 s
    (void)SetTimer(MGRCSM_WATCHDOG_KICK_VALUE /*0x5678*/, MGRCSM_WATCHDOG_TIME_SECOND /*10*/, 0, true, pCbFunc);

    SendMessage(servicemanager::NAME, IDM_WATCHDOG_KICK, (void*)&watchdogTimeoutSec /*30 s*/, sizeof(...));

    CreateReceiver();                       // blocks forever in MsgReceive()
}
```

After this point MgrCSM is **pure event-driven**: 3 kernel timers + incoming IPC only. This is the canonical QNX service pattern — *never busy-wait*.

---

## 4. Threads & thread priorities in MgrCSM

### 4.1 The QNX object model you need first

- QNX schedules **threads, not processes**. A process = address space + ≥1 thread.
- A thread's state: *RUNNING / READY / BLOCKED* — QNX keeps a **ready-queue table of 256 priority levels** and always runs the head of the highest non-empty queue.
- Threads can be created by the *application* (`pthread_create`) or by the **kernel on your behalf** (timer expiry → `SIGEV_THREAD`, as MgrCSM's timers do).

### 4.2 The threads inside the MgrCSM process

| # | Thread | Created by | What it does in MgrCSM | CPU profile |
|---|--------|-----------|------------------------|-------------|
| 1 | **main** | process start | `main()` → constructor → `DoProcess()` → ends inside `CreateReceiver()` loop | blocking |
| 2 | **`MgrCSM-mq-recv`** | ⚙[CMqReceiver](../../meter/cheetah/CmnBase/utils/CMqReceiver.cpp) (`pthread_setname_np(..., "MgrCSM-mq-recv")`) | blocks on POSIX `mq_receive`; on arrival converts the legacy-queue message into a QNX `MsgSend` into MgrCSM's channel → picked up by `CReceiver` | blocking |
| 3 | **timer callback threads** | QNX kernel on each expiry of a timer registered with `SIGEV_THREAD_INIT` | runs the `pCbFunc` lambda → `isTimerCallback(id)` → `monitoringDid()` / `errorHandler()` / `SendMessage(IDM_WATCHDOG_KICK)` | periodic bursts every 10 s / 1 s |
| 4 | **MsgReceive receiver** | same as #1 (the `CreateReceiver()` loop runs in the main thread) | receives QNX pulses + messages, calls `DispatchMessage()` | blocking |

**Key point for the KT:** MgrCSM has *no worker threads of its own* — its concurrency skeleton is (main + framework mq-forwarder + kernel timer threads). All heavy operations (eHAL shell calls) run inside timer-callback context.

### 4.3 Priority wiring for MgrCSM (the "0" in the conf)

⚙**[framework but essential]** [CQnxOSA.cpp](../../meter/cheetah/CmnOSAL/CQnxOSA.cpp) defines the conversion used at spawn:

$$p_{\text{QNX}} = 10 - p_{\text{conf}}\qquad (\texttt{DEFAULT\_THREAD\_RIORITY}=10)$$

- MgrCSM conf `"Priority": 0`  →  QNX priority **10** (the platform's default application priority).
- `MgrTsk` (spawner) performs, for every manager including MgrCSM ([CMgrTsk.cpp](../../meter/cheetah/MgrTsk/CMgrTsk.cpp)):

```cpp
int32_t curPriority = OSAL::GetPriority(0);
OSAL::SetPriority(0, g_TaskList[iLaunchProc].priority);   // conf value → thread priority
const pid_t pid = OSAL::SpawnProcess(...);                // QNX spawnv(P_NOWAIT,...) — child INHERITS priority
OSAL::SetPriority(0, curPriority);                        // restore supervisor priority
```

> **Inheritance rule:** a QNX child process/thread inherits the *creating* thread's priority. That is why MgrTsk temporarily re-prioritises itself around `spawnv()` — elegant, no special privileges needed.
> `SetPriority(0, x)` sets the **calling thread** (`pthread_setschedparam`); `SetPriority(pid, x)` sets a **process** (`sched_setparam`).

### 4.4 Where priorities can still vary inside MgrCSM

- Timer-callback threads created at a timer expiry start with the priority of the creating context — i.e. effectively the process priority (10), unless the callback is dispatched through a boosted section (priority inheritance below).
- **Priority inheritance boosts:** any QNX synchronization MgrCSM passes through (pulses sent with `SIGEV_PULSE_PRIO_INHERIT`, mutexes with priority-inherit protocol, `MsgSend` to a server being boosted by the sender's priority) can transiently raise effective priority. MgrCSM's `mTimerCallbackSem` (`sem_init(&mTimerCallbackSem,0,1)`) is the in-process example.
- **Do not confuse with switch priorities:** 802.1p **PCP (0–7)** and CoS queue mapping on the Broadcom switch (`set_port_vid_and_priority` / `update_cos_vlan` in `ethhal/libEthHal/src/brcm_util.cpp`, `CHECK priority > 7U` → `INVALID_PARAM`) are *network* priorities inside Ethernet frames/queues — entirely different from OS thread priority (0–255).

---

## 5. Scheduling algorithm

### 5.1 The one-line answer

**QNX Neutrino uses a 256-level, 0(1) fixed-priority scheduler; the default and this project's policy is `SCHED_FIFO` — a preemptive priority scheduler where a thread runs until it blocks/is preempted/yields.** Threads of equal priority do **not** time-slice by default (that would be `SCHED_RR`), and the kernel pre-empts instantly on any higher-priority wakeup (timer pulse, interrupt, message arrival).

### 5.2 Decision logic (kernel-side)

```mermaid
flowchart TD
    E["Event: timer expiry (MgrCSM 1 s/10 s)<br/>/ pulse arrival / IRQ / MsgReply-wake"] --> Q{"Higher-priority<br/>thread READY?"}
    Q -- yes --> P["PREEMPT running thread (FIFO: it resumes later at head of its priority queue)"]
    Q -- no --> K["Keep running"]
    P --> S["Scheduler: pick READY queue<br/>with highest priority — O(1) 256-entry table"]
    S --> D{policy}
    D -- SCHED_FIFO --> F["Run until block / preempt / yield"]
    D -- SCHED_RR --> R["Run one time slice, rotate within same priority"]
    D -- SCHED_SPORADIC / APS --> T["(available in Neutrino; not configured in this image)"]
    F --> B["Block e.g. on MsgReceive / sem_wait / mq_receive"]
    R --> B
    B --> E
```

### 5.3 How this plays out on MgrCSM (worked example)

Simplify to one CPU:

| Real-time point | Sequence |
|---|---|
| t = 0.0 s | MgrCSM main thread is BLOCKED in `MsgReceive` (0 % CPU) — FIFO scheduler runs other priorities |
| t = 1.0 s | 1 s DTC kernel timer fires → kernel creates/reuses **SIGEV_THREAD** → callback thread **becomes READY at priority 10** of MgrCSM |
| — | It calls `pEthDtcMonInstance->errorHandler()` → `bcmphyutil`/eHAL access (blocking on files/proxy) → immediately BLOCKED each time it waits |
| t = 10.0 s | Both the 10 s DID timer and the 0x5678 watchdog-kick timer expire at the same tick; both callbacks queue; the 1 s/10 s work contention is serialized by `mTimerCallbackSem` |
| interrupt fires | A switch/PHY IRQ thread (BSP priority, high) pre-empts the callback mid-run — resumes later; no work lost |

**Why no scheduler tuning is in our code:** MgrCSM is *event-driven by design*; the three timers + blocking receive already give it tiny CPU duty-cycle (~few ms per second). Scheduling correctness is guaranteed by fixed-priority + inheritance, not by our code spinning.

**QNX vs others (30-second KT contrast):** Linux-CFS = fair-share *time-slice* scheduler with `nice` weights (non-deterministic for 1 ms loops) → automotive uses PREEMPT_RT for better-but-still-soft determinism. FreeRTOS/VxWorks = fixed-priority with low priority counts and no process model. QNX = fixed-priority **+ microkernel processes** + POSIX + strong inheritance semantics — that combination is why Nissan CDC uses it (cluster + networking on one silicon safely).

---

## 6. Timers

### 6.1 QNX timer model (30-second theory)

- A QNX timer is a **kernel object** armed by POSIX calls; on expiry it delivers a **`struct sigevent`** whose type you choose:
  - `SIGEV_THREAD_INIT(&ev, func, value, NULL)` → kernel invokes a *function* (helper thread) — used for MgrCSM timers because `pCbFunc` is registered.
  - `SIGEV_PULSE_INIT(&ev, coid, SIGEV_PULSE_PRIO_INHERIT, TIMER_PULSE_CODE, timerId)` → kernel sends an 8-byte **pulse** to the process channel (`rcvid==0` receive path) — used when no callback is registered.
- Standard lifecycle: `timer_create(clock, &ev, &id)` → `timer_settime(id, 0, &it)` (`it_value` = first expiry; `it_interval` set ⇒ periodic, 0 ⇒ one-shot) → `timer_delete(id)`.
- MgrCSM timers are created on **`CLOCK_MONOTONIC`** ⚙[CTimer.cpp](../../meter/cheetah/CmnBase/utils/CTimer.cpp) — immune to wall-clock jumps (NTP/RTC) → safe for watchdog cadence.

### 6.2 `CTimer` (framework) — the logic MgrCSM actually gets

```mermaid
sequenceDiagram
    participant M as CMgrCSM (DoProcess)
    participant T as CTimer singleton (mutex-protected map)
    participant K as QNX kernel
    participant H as TimerHandler(sigval) thread
    M->>T: SetTimer(id, sec, msec, bInterval, pCbFunc)
    T->>T: id already in m_timerList? → KillTimer first ("AUTO kill")
    T->>K: SIGEV_THREAD_INIT (pCbFunc≠null) ; timer_create(CLOCK_MONOTONIC,&ev,&id)
    T->>K: timer_settime(it_value=sec/msec, it_interval = bInterval? same : 0)
    T->>T: m_timerList[id]=(timerID, hasCb, cb)
    Note over K: dt later…
    K-->>H: expiry → TimerHandler(sigval.sival_int=id)
    H->>T: lock, fetch callback, unlock (race-safe vs KillTimer)
    H->>M: pCbFunc(id) → isTimerCallback(id)
```

Framework extras MgrCSM benefits from (all in [CTimer.cpp](../../meter/cheetah/CmnBase/utils/CTimer.cpp)): `KillTimer`/`KillAllTimers` (`timer_delete`), `GetRemainTime` (`timer_gettime` + commented `timer_getoverrun`), re-registration auto-kill, and the historical **"more than 900 timers"** fix (connection-id exhaustion → reuse stored `coid`).

### 6.3 The MgrCSM timer table (memorize)

| Timer id | Constant | Period | Fired-side handler | Purpose |
|---|---|---|---|---|
| `ID_TIMER_ETHERNET_DIAGNOSE` | `innerTimer_t` (EthTypes.h, base `ID_TIMER_START=8000`) | **10 s**, periodic | `pEthDidMonInstance->monitoringDid()` (passes `mIsSuspended`) | DID diagnostic sweep (§8) |
| `ID_TIMER_ETHERNET_DTC_NOTI` | `innerTimer_t` | **1 s**, periodic | `pEthDtcMonInstance->errorHandler()` **only if `!mIsSuspended`** | DTC evaluation / recovery (§9) |
| `MGRCSM_WATCHDOG_KICK_VALUE = 0x5678` | timer id doubles as watchdog "command" | **10 s**, periodic | `SendMessage(servicemanager::NAME, IDM_WATCHDOG_KICK, &watchdogTimeoutSec)`, `watchdogTimeoutSec = 10×3 = 30 s` | keeps the platform software-watchdog satisfied (§14) |
| `ID_TIMER_BCM_CONTINUOUS_MONITOR` | `innerTimer_t` (EthTypes.h) | 1 s, periodic ( proclaimed "continuous bcm_rpc_proxy health monitoring") | proxy health check → recovery (§12) | guards the Broadcom RPC bridge |

Dispatch — timers and IPC ultimately funnel through one case set:

```cpp
bool CMgrCSM::isTimerCallback(const int32_t timerId) {
    switch (timerId) {
        case ID_TIMER_ETHERNET_DIAGNOSE:
            pEthDidMonInstance->mIsSuspended = mIsSuspended;
            pEthDidMonInstance->monitoringDid();
            break;
        case ID_TIMER_ETHERNET_DTC_NOTI:
            if (!mIsSuspended) {
                if (pEthDtcMonInstance->errorHandler() == STATUS_ERROR) { result = false; }
            }
            break;
        case MGRCSM_WATCHDOG_KICK_VALUE:
            SendMessage(servicemanager::NAME, IDM_WATCHDOG_KICK, &watchdogTimeoutSec, sizeof(...));
            break;
    }
}
```

> **Timing guarantee worth stating:** because periods live in the *kernel* timers, evaluation cadence is exact even if a particular `errorHandler()` runs long; the kernel has already queued the next expiry (and `timer_getoverrun` can reveal lag).

---

## 7. IPC

### 7.1 MgrCSM's communication surface

```mermaid
flowchart LR
    subgraph MgrCSM process
        R[CReceiver: MsgReceive loop] --> D[DispatchMessage / isTimerCallback]
        K(("Channel 'MgrCSM'"))
        R --- K
    end
    MgrTsk[MgrTsk supervisor] -- spawn/monitor pulses --> K
    ODI[MgrODI + diag tools] -- IDS_UPDATE_* (counters, thresholds) --> K
    MC[MgrMC / MgrHWIO] -- IDM_MCSM_MHWIO_ETH_SWITCH_ERROR_NOTIFICATION --> K
    SM[servicemanager] -- IDM_WATCHDOG_KICK_CONFIRM / HOST_* --> K
    FOTA[mgrupdate] -- IDM_FOTA_UPGRADE_* --> K
    D[DiagManager lib] -- setDTC() calls --> Dg[(mgrdiagbridge)]
    MgrCSM -- 'SendMessage(...) pulses' --> SM & MC & ODI
```

### 7.2 Message vocabulary actually grouped in [MgrCsmCmd.h](system/mgrcsm/Inc/MgrCsmCmd.h) & [EthTypes.h](system/mgrcsm/Inc/EthTypes.h)

**DIDs read by `monitoringDid()` (each one is a diag-facing service):**

| DID | Meaning |
|---|---|
| `0xF056` `DID_GET_ETH_1000BASE` | 1000BASE-T1 physical-layer diagnostic |
| `0xF057` `DID_RESET_ETH_1000T1` | reset Ethernet 1000BASE-T1 PHY |
| `0xF05B` `DID_MAC_ADDR_ECU` | MAC addresses of the ECU |
| `0xF05C` `DID_GET_ETH_MAC_DIAG` | Ethernet MAC-layer diagnostic |
| `0xF05D` `DID_ARL_TABLE_INFO` | ARL (address resolution logic) table *(High variant only)* |
| `0xF05E` `DID_ETH_IP_ADDR_DIAG` | IP address diagnostic |
| `0xF05F` `DID_GET_ETH_OPEN_TCP_UDP_PORT` | open TCP/UDP port scan |
| `0xF060` `DID_ARP_TABLE_DIAG` | ARP table diagnostic |

**DTCs sent through `DiagManager::setDTC(dtc, faultType, pass)`:**

| DTC | Meaning | Fault type |
|---|---|---|
| `0x931A` `DTC_GET_PCU_LINKDOWN_CHK` | PCU port link down | `FAULT_TYPE 0x8F` |
| `0x931B` `DTC_GET_CAMERA_LINKDOWN_CHK` | Camera port link down | 0x8F |
| `0x931C` `DTC_GET_QNX_LINKDOWN_CHK` | QNX-side port link down | 0x8F |
| `0x931D` `DTC_GET_GVM_LINKDOWN_CHK` | GVM port link down | 0x8F |
| `0x932F` `ETH_STATE_DTC` / `ETH_FAULT_TYPE 0x49` | aggregate Ethernet-state fault | 0x49 |

**IPC commands handled by `DispatchMessage()`** (grouped):

- `IDS_UPDATE_GET_LINKDONW_COUNTER`, `_ACTIVATE_`, `_DEACTIVATE_` ↔ diag-side counter lifecycle (`DEACTIVATE` also resets the counter to 0)
- `IDS_UPDATE_GET_FCSERROR_COUNTER`, `_ACTIVATE_`, `_DEACTIVATE_`
- `IDS_UPDATE_SET_LINKDONW_COUNTER_THRESHOLD`, `IDS_UPDATE_SET_FCSERROR_COUNTER_THRESHOLD` (via `pData`, applied with `setLinkDownCounterThreshold`/`setFcsErrCounterThreshold`)
- `IDM_MCSM_MHWIO_ETH_SWITCH_ERROR_NOTIFICATION` → `linkdownvaltoMC()` (master-control propagation of `mclinkdownval`, `link_t`)
- `IDM_FOTA_UPGRADE_START/STOP_NOTIFICATION` (values 100/101) and `IDM_ACK_FOTA_MSG_RECEIVED_NOTIFICATION`
- `IDM_HOST_PREPARE_SUSPEND/RESUME/SHUTDOWN` (+ `_COMPLETE` acks back to servicemanager)
- `IDM_WATCHDOG_KICK_CONFIRM`
- Every timer pulse also lands here: `if (code == TIMER_PULSE_CODE) return isTimerCallback(value);`

### 7.3 Send side & under-carriage (framework, in one paragraph)

`SendMessage()` ⚙ resolves the peer channel by process *name* (`name_attach` created it at peer startup) and delivers either a pulse (`MsgSendPulse(coid, -1, procId, (cmd<<16)|value)`, retry with refreshed coid on failure) or a queued message. The blocking `MsgReceive()` in `CReceiver` returns `rcvid==0` for pulses, else a message handled by `HandleMqMessage/HandleSyncMessage` (+ `MsgReply`). The `MgrCSM-mq-recv` companion thread exists purely so legacy POSIX-mqueue producers (`CMqPulseUtil`) get bridged into this native path via `ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0)`.

---

## 8. Monitoring deep dive — `monitoringDid()`

Period 10 s. Runs a **static task table** of DID jobs ([CEthernetMonitor.cpp](system/mgrcsm/service/Common/CEthernetMonitor.cpp)):

```cpp
static const monitoringDidTask tasks[] = {
  { &CEthernetInfo::eth1000BaseT1,   nullptr,                      "1000BASE-T1 PHY diagnostic"  },
  { &CEthernetInfo::resetEth1000T1,  nullptr,                      "Reset of 1000BASE-T1 PHY"    },
  { &CEthernetInfo::macAddrEcu,      nullptr,                      "MAC addresses of ECU"        },
  { nullptr,                         &CPacketLogger::ethMacDiag,   "Ethernet MAC layer diag"     },
  { &CEthernetInfo::ethIpAddrDiag,   nullptr,                      "IP addresses diagnostic"     },
  { nullptr,                         &CPacketLogger::ethOpenTcpUdpPort, "Open TCP ports"         },
  { &CEthernetInfo::arpTableDiag,    nullptr,                      "ARP table diagnostic"        },
};
```

Execution rules (this is the real *logic* of the algorithm):

1. **Variant instance creation** inside try/catch (`std::bad_alloc` guard) — `createEthernetInfoIns()` / `createPacketLoggerIns()`.
2. **Busy gating:** every task is wrapped by `checkBusyStatusAndExecute()` — skipped when `chkPortBusy() != BUSY_IDLE` (error-logged).
3. **Hardware guard:** eHAL-dependent tasks (index 0 and 3) are **skipped while suspended or during FOTA** (`mIsSuspended || bFotaUpgradeFlag`).
4. **High-variant extra:** `ethInfo->arlTableInfo()` runs only when `isCheckVariant() && !mIsSuspended && !bFotaUpgradeFlag`.
5. Exceptions never escape the timer callback; a failed task degrades only the affected DID, and the loop continues with the next task.

---

## 9. DTC state machine — `errorHandler()` (1 s timer)

Std-variant flow ([CEthernetMonitorSTD.cpp](system/mgrcsm/service/Std_Variant/CEthernetMonitorSTD.cpp)) — one evaluation per second:

```mermaid
flowchart TD
    A["1 s timer → errorHandler()"] --> B{"chkPortBusy()"}
    B -- BUSY_OCCUPIED --> Z["skip this tick (log)"]
    B -- IDLE --> C["getLinkStatus() → sendLinkDownChk()"]
    C --> D{"link edge?"}
    D -- "UP → DOWN (prev==UP)" --> E{"link-down counter<br/>ACTIVATED by diag?"}
    E -- yes --> F["mLinkDownCnt++"]
    F --> G{"≥ mNoOfLinkDownThreshold (20)?"}
    G -- yes --> H["sendReset() → powerReset()<br/>bcmphyutil -w 1 0 8000 (SRS ETH-NWK-CSM-032a.1)<br/>mLinkDownCnt=0 ; mLinkDownTrespassCnt = min(+1, 10000)"]
    D -- "DOWN → UP" --> I["mLinkUpCnt++ ; updateFCSerrorForInterface()"]
    I --> J["read FCS counter <br/>bcmphyutil -r 1 9003"]
    J --> K{"cnt≠0?"}
    K -- yes --> L{"FCS counter ACTIVATED?"}
    L -- yes --> M["mFcsErrCnt += readback ; clearFcsError()<br/>bcmphyutil -w 1 9003 0x0000"]
    M --> N{"mFcsErrCnt ≥ mNoOfFcsErrThreshold (20)?"}
    N -- yes --> O["powerReset() ; mFcsErrCnt=0 ;<br/>mFcsErrTrespassCnt = min(+1, 10000)"]
    C --> P["checkSendDtcState() debounce"]
    P --> Q{"mDtcCheckCountStd == 5<br/>(DTC_TIMER_VAL_FIVE_SEC) ?"}
    Q -- "yes & status changed (or first FAIL)" --> R["sendDtcState(): DiagManager.setDTC(0x931A-0x931D family, 0x8F, PASS/FAIL)"]
    Q -- "no" --> S["count++ / wait next tick"]
```

Essence to present in KT:

- **Debounce:** a link state is only *reported* when it has been observed on 5 consecutive 1 s evaluations (`DTC_TIMER_VAL_FIVE_SEC = 0x05`, defined in [CPacketLogger.h](system/mgrcsm/Inc/CPacketLogger.h)); `mDtcPrevStatusStd` ensures we re-send only on *change* (or first FAIL from the unknown state `R_FAIL_LINK`).
- **Two redemption paths to a reset:** link-down count (≥20) or FCS error accumulation (≥20) — both trigger the same `powerReset()` and both push a *trespass* counter up (saturating at `mMaxCntLinkdownTrespass/`mMaxCntFcsErrTrespass` = 10000).
- **Activation gates:** counters only accumulate when the diagnostic tool activated them (`IDS_UPDATE_ACTIVATE_*`); deactivation also zeroes them.
- **Status values** (`link_t` in [CEthernetMonitor.h](system/mgrcsm/Inc/CEthernetMonitor.h)): `LINK_FAILURE=-1`, `R_FAIL_LINK=3` (unknown/baseline), `DOWN_LINK=4`, `UP_LINK=5`.

---

## 10. Physical layer commands — `bcmphyutil`

MgrCSM (Std) talks to the switch PHY through the **`bcmphyutil`** CLI wrapped by `CEthernetUtility::executeCommand()` (log prefix identifies the caller, output parsed with `stringstream`. `.h` constants):

| Purpose | Command | Parsed as |
|---|---|---|
| Link status read | `bcmphyutil -r 1 1` (`LINK_STATUS_BCMPHYUTIL_CMD`) | dev_addr / reg / hex value → `UP_LINK/DOWN_LINK` vs `REG_LINK_UP_VAL/REG_LINK_DOWN_VAL` |
| FCS error counter enable | `bcmphyutil -w 1 9001 0200` (`ENABLE_FCS_ERROR_STATUS_BCMPHYUTIL_CMD`) | — |
| FCS error counter read | `bcmphyutil -r 1 9003` (`FCS_ERROR_STATUS_BCMPHYUTIL_CMD`) | hex count |
| FCS error counter clear | `bcmphyutil -w 1 9003 0x0000` (`CLEAR_FCS_ERROR_BCMPHYUTIL_CMD`) | — |
| PHY power reset (& 1000BASE-T1 reset) | `bcmphyutil -w 1 0 8000` (`POWER_RESET_EXEC_BCMPHYUTIL_CMD`) | — |
| SQI read | `bcmphyutil -r 1 8052` (`SQI_STATUS_BCMPHYUTIL_CMD`) | hex SQI |
| Master/Slave status | `bcmphyutil -r 1 834` (`MASTER_SLAVE_STATUS_BCMPHYUTIL_CMD`) | hex |
| Channel-diagnostics init / trigger | `bcmphyutil -i` / `bcmphyutil -u` (`CHANNEL_DIAG_INIT_/EXEC_...`) | — |

> Helper class used here (same folder): [SystemUtils.cpp](system/mgrcsm/service/SystemUtils/SystemUtils.cpp) (`systemCall`, `openFile`, `getLine`, `removeFile`) — used by the packet logger / info classes for file-based reads and log parsing, with `WEXITSTATUS` error reporting.

---

## 11. SQI computation

Per-port signal-quality values are maintained in `CMgrCSM`:

- `setSqiValue(portId, value)` — stores raw SQI (from `SQI_STATUS_BCMPHYUTIL_CMD` reads) into `mSqiWortValues` (`MAX_PORT_CNT` slots).
- `getSqiWorstValue(portId)` — returns the **worst** (most degraded) reported SQI across samples for a port.
- `percentageOfSQI(value)` — normalizes to a percentage against the valid range: $ \text{pct} = \dfrac{\text{value}-\text{SQIMINVAL}}{\text{SQIMAXVAL}-\text{SQIMINVAL}} \times 100 $ with `SQIMINVAL = 0`, `SQIMAXVAL = 7` (i.e. SQI valid band 0..7).

High-variant/Std differ slightly in how many SQI sources they aggregate — same formula.

---

## 12. BCM RPC-proxy supervision & recovery

The Broadcom SDK stack in `ethhal/` is fronted by a helper process/daemon, **`bcm_rpc_proxy`** (see `ethhal/bcmlib/bcm_rpc_proxy`, and the SDK sub-tree `bcmsdk_2.6_host/applications/rpc_proxy`). Because QNX is microkernel-style, that daemon is an ordinary user process — and MgrCSM is its babysitter:

1. `ID_TIMER_BCM_CONTINUOUS_MONITOR` (1 s, periodic — see `innerTimer_t`) health-checks the proxy connection.
2. On failure: `checkAndRecoverBcmRpcProxy()` → `restartBcmRpcProxy(shouldKillFirst)` — kills if requested and respawns the proxy.
3. `BCM_RPC_POST_RECOVERY_VERIFY_SEC = 3` — after restart, CSM waits 3 s then re-verifies the proxy before normal traffic metrics are trusted again.
4. During FOTA and suspend, this monitoring also pauses/resumes with the rest of the service (§13).

> This is the QNX fault-isolation principle (§5 companion doc) realized in our service: **the switch library's support daemon can crash without taking MgrCSM — or the OS — down; we detect and restart it.**

---

## 13. Power lifecycle

Handled in `DispatchMessage` / dedicated handlers:

| Event | MgrCSM behaviour |
|---|---|
| `IDM_HOST_PREPARE_SUSPEND` | sets `mIsSuspended = true` (`handlePrepareSuspend()`) → 1 s DTC evaluation halts; 10 s DID task's eHAL jobs skipped; replies `IDM_HOST_PREPARE_SUSPEND_COMPLETE` to servicemanager |
| `IDM_HOST_RESUME` | `handleResume()` clears the flag → monitoring resumes; replies `IDM_HOST_RESUME_COMPLETE` |
| `IDM_HOST_PREPARE_SHUTDOWN` | straight ack: `IDM_HOST_PREPARE_SUSPEND_COMPLETE` back to servicemanager |
| `IDM_FOTA_UPGRADE_START_NOTIFICATION` | `handleFotaUpgradeStartNotification()` sets `bFotaUpgradeFlag` → eHAL-dependent DID tasks + FCS/link resets paused while flash is being written; `IDM_FOTA_UPGRADE_STOP_NOTIFICATION` clears it |

The DTC timer keeps firing during suspend but its handler checks `mIsSuspended` and no-ops — *the kernel timer stays the heartbeat, the guard-flag prevents side effects*. Remember `CLOCK_MONOTONIC` timers keep running across the boot-time-y suspend only for a QNX userspace alive system; the flag is what makes the design safe.

---

## 14. Watchdog chain

```mermaid
sequenceDiagram
    participant T as MgrCSM timer (10 s)
    participant M as CMgrCSM
    participant SM as servicemanager
    participant HW as QNX HW watchdog (CQnxWatchdog/LibOS.so)
    T->>M: expiry of MGRCSM_WATCHDOG_KICK_VALUE (0x5678)
    M->>SM: SendMessage(IDM_WATCHDOG_KICK, watchdogTimeoutSec=30 s)
    Note over SM: SM periodically kicks HW watchdog only while ALL managers report in time
    SM-->>M: IDM_WATCHDOG_KICK_CONFIRM
```

- `watchdogTimeoutSec = MGRCSM_WATCHDOG_TIME_SECOND × 3 = 10 × 3 = 30` — if MgrCSM misses ~3 kicks, servicemanager considers it hung and triggers recovery (process kill / platform reset per policy).
- Platform-side watchdog primitives used by managers: `OSAL::Watchdog::Finalize()/Kick()`, and the QNX-specific HAL binding in ⚙[CQnxWatchdog.cpp](../../meter/cheetah/CmnOSAL/CQnxWatchdog.cpp): `dlopen("/base/usr/Inc/lib/libOS.so.1")` + `dlsym("IsWdtReset"/"WdtControl"/"Kick")`.

---

## 15. Build, tests, debugging

### 15.1 Build

- Top: [Makefile](system/mgrcsm/Makefile) (recursive-make), plus CMake paths for tooling: `ethhal/CMakeLists.txt`, `qnx_toolchain.cmake`.
- Target arch: **AArch64 QNX** (`service/aarch64/o-le`, `so-le`), variants via preprocessor `HIGH_VARIANT_SUPPORT`.
- Result binary: `/mnt/app/bin/MgrCSM` (from the conf `ExecStart`).

### 15.2 Unit tests (gmock)

- [unittests/testscripts/](system/mgrcsm/unittests/testscripts) — notably `UT_GMOCK_CEthernetMonitorSTD.cpp` / `...HIGH.cpp` (state machine coverage incl. `DTC_TIMER_VAL_FIVE_SEC` transitions), `UT_GMOCK_CMgrCSM.cpp`, and mocks in `mock/` for the framework classes.
- Demo-worthy: the HIGH monitor tests directly drive `mDtcCheckCount[PORT_PCU] = DTC_TIMER_VAL_FIVE_SEC ± 1` to show the debounce logic.

### 15.3 On-target debug commands

```sh
pidin info | grep MgrCSM          # confirm process, pid, priority (should be pri=10)
pidin -p <pid> threads            # see main + MgrCSM-mq-recv + timer threads
slog2info | grep -i mcsm          # slogf lines
# DLT viewer (dlt-daemon in system/dlt-daemon) — app "MCSM", context "MCSM"
bcmphyutil -r 1 1                 # manual link status read (same call CSM makes)
bcmphyutil -r 1 9003              # manual FCS counter read
```

---

## 16. Glossary + Q&A + KT session plan

### 16.1 Glossary (MgrCSM-specific)

| Term | Meaning |
|---|---|
| **CSM / MgrCSM** | Ethernet/Camera Switch Monitoring service (DLT app `MCSM`) |
| **DID** | Diagnostic ID (0xF056–0xF060 table above) |
| **DTC** | Diagnostic Trouble Code (0x931A–0x931D link-downs, 0x932F state) |
| **FCS** | Frame Check Sequence errors — CRC-failed frames counter on a port |
| **SQI** | Signal Quality Index 0–7 per 1000BASE-T1 link |
| **PCU / GVM** | Peer CDC Ethernet nodes connected to switch ports |
| **trespass counter** | number of times a monitored counter blew past its threshold (drives reset accounting) |
| **bcmphyutil** | CLI to read/write Broadcom PHY registers (Svc manner via `CEthernetUtility`) |
| **bcm_rpc_proxy** | user-space daemon bridging MgrCSM/eHAL calls into the Broadcom SDK |
| **eHAL** | Ethernet HAL library (`system/ehal`, and `ethhal/libEthHal` implementation) |
| **servicemanager** | QNX service that collects watchdog kicks from every manager process |

### 16.2 Expect these questions in the KT session

1. **Q: What scheduling policy does MgrCSM run under?** → QNX default SCHED_FIFO, fixed-priority preemptive, priority 10 (from `"Priority": 0` … `10 − 0`). No time-slicing at equal priority; blocking calls keep CPU free.
2. **Q: Who sets MgrCSM's priority and when?** → It inherits at spawn; `MgrTsk` temporarily sets *its own* thread to the conf priority before `spawnv(P_NOWAIT, ...)` so the child inherits it (§4.3).
3. **Q: What are MgrCSM's timers and their exact periods?** → 10 s DID sweep, 1 s DTC evaluation, 10 s watchdog kick (0x5678), 1 s bcm_rpc_proxy monitor (`ID_TIMER_BCM_CONTINUOUS_MONITOR`) (§6.3).
4. **Q: How is a timer delivered — pulse or thread?** → With registered callback (`pCbFunc`) → `SIGEV_THREAD` (kernel-created helper thread running `TimerHandler` → our lambda). Without → `SIGEV_PULSE` with `TIMER_PULSE_CODE` handled inside `DispatchMessage` (§6.2).
5. **Q: Why `CLOCK_MONOTONIC`?** → watchdog & debounce logic must not drift with wall-clock changes (NTP/RTC).
6. **Q: What if a timer callback overruns its period?** → kernel fires again (possible overrun visible via `timer_getoverrun`); our design tolerates it because evaluation reads counters rather than sleeps. Heaviest callbacks are gated by `chkPortBusy` and `mTimerCallbackSem`.
7. **Q: What happens when the bcm_rpc_proxy dies?** → 1 s monitor fails → `restartBcmRpcProxy()` → 3 s verify (`BCM_RPC_POST_RECOVERY_VERIFY_SEC`) — process-level recovery, no OS reboot (§12).
8. **Q: When does MgrCSM raise a DTC vs reset the link?** → DTC after 5 consecutive ticks of changed/unlink state (debounce); power-reset only when link-down or FCS counters cross 20 (or on UP-edge book-keeping), tracked additionally in saturating trespass counters (§9).
9. **Q: Difference between switch priority and OS priority?** → OS: 0–255 thread priorities (FIFO scheduler). Switch: 802.1p PCP 0–7 and CoS queues (`set_port_vid_and_priority`, `update_cos_vlan`) — unrelated domains.
10. **Q: Why is there a second receive thread (`MgrCSM-mq-recv`)?** → bridges legacy POSIX mqueue producers into QNX message-passing; keeps `MsgReceive` channel as the single control plane (§7.3).

### 16.3 30-minute KT flow (MgrCSM edition)

1. (3 min) What MgrCSM is: conf file, DLT id, ports monitored `PCU/CAMERA/QNX/GVM` (§1).
2. (5 min) Startup: `Main → DoProcess → 3 timers → CreateReceiver` (§3) — emphasize event-driven QNX pattern.
3. (6 min) Threads/priorities + QNX FIFO scheduler (§4–5) — `pidin priority` demo if target available.
4. (5 min) Timers: kernel model + `CTimer` + the MgrCSM timer table (§6) — sequence diagram.
5. (6 min) The 1 s state machine (§9) + the `bcmphyutil` command table (§10) + SQI (§11).
6. (3 min) Recovery/lifecycle/watchdog (§12–14) + proxy restart story.
7. (2 min) Tests & debug commands (§15); leave the Q&A list (§16.2) as hand-out.

---

*Generated from `system/mgrcsm` source (Cheetah / Nissan-CDC workspace, 2026-12). Line numbers may shift between branches; file paths are stable.*













# MgrCSM Module — Complete Explanation (Nissan-CDC)

> One document that answers five questions about the MgrCSM module of the Nissan-CDC (Cheetah platform, QNX OS):
> **What is there?** — code inventory & architecture. **How does it work?** — startup, threads, timers, IPC. **What does it do?** — duties. **What does it monitor?** — full monitoring catalog. **How does it do the main things?** — the mechanisms (shell/EHAL/Diag bridge/state machines) plus the important concepts behind the design.
> Companion files: [kt.md](./kt.md) (platform QNX KT) · [nissan-cdc.md](./nissan-cdc.md) (QNX topics mapped to MgrCSM).
> All paths relative to workspace root `Desktop\qnx`.

---

## 1. What is MgrCSM?

**MgrCSM** (DLT app id `MCSM`) is a **user-space QNX process** on the Nissan CDC that acts as the **health guardian of the vehicle Ethernet** — the Broadcom switch inside the CDC and the 1000BASE-T1 links hanging off it.

Its mission, in one sentence: *every second decide "is the Ethernet healthy?", raise DTCs to diagnostics when it is not, auto-recover switch/PHY/proxy faults it can fix, serve diagnostic (DID) queries about the network, and prove to the platform watchdog that it itself is alive.*

Launch configuration — [cdc.MgrCSM.conf](system/mgrcsm/service/conf/cdc.MgrCSM.conf):

```json
{ "Name": "MgrCSM",
  "Unit":  { "After": "MgrTsk", "Requires": ["MgrTsk"] },
  "Service": { "Type": "simple", "ExecStart": "/mnt/app/bin/MgrCSM",
               "Dltappid": "MCSM", "Priority": 0 } }
```

| Fact | Value | Consequence |
|---|---|---|
| OS | QNX Neutrino (microkernel RTOS) | restartable process, event-driven, fixed priorities |
| Spawned by | `MgrTsk` (supervisor) | started with conf-priority → QNX prio 10 (`10 − 0`) |
| Binary | `/mnt/app/bin/MgrCSM` | AArch64 QNX build (`service/aarch64/o-le`) |
| Logging | DLT `MCSM` + `slogf` | visible via dlt viewer / `slog2info` |
| Restart policy | `Restart: none` | MgrCSM is *service-managed*, watchdog-driven, not auto-respawned by conf |

---

## 2. Architecture — how it sits in the system

```mermaid
flowchart TB
    subgraph DIAG ["Diagnostics domain"]
        DT[Diag tooling / tester]
        DB[DiagManager - mgrdiagbridge lib]
        DT <--> DB
    end

    subgraph SYSTEM ["QNX processes"]
        MT[MgrTsk<br/>supervisor]
        SM[servicemanager<br/>watchdog servant]
        MC[MgrMC master control]
        OD[MgrODI diag interface]
        FW[mgrupdate FOTA]
        CSM["MgrCSM<br/>(this module)"]
        BP[bcm_rpc_proxy<br/>Broadcom SDK daemon]
    end

    subgraph HW ["Hardware"]
        SW["Broadcom switch ASIC<br/>ports: PCU / CAMERA / QNX / GVM"]
        PHYs[1000BASE-T1 PHYs]
    end

    MT -- spawns + monitors --> CSM
    CSM -- kick every 10 s (30 s budget) --> SM
    FW -- FOTA start/stop --> CSM
    MC -- switch error notif --> CSM
    OD -- counter control / thresholds --> CSM
    CSM -- setDTC / setMonitoringDID --> DB
    CSM -- exec bcmphyutil / netstat / ifconfig / arp --> HW
    CSM -- eHAL / BCM SDK calls --> BP --> SW
    SW --- PHYs
```

**Main data flow inside MgrCSM:**

```mermaid
flowchart LR
    T1["10 s timer"] --> MD[monitoringDid]
    T2["1 s timer"] --> EH[errorHandler]
    T3["10 s timer 0x5678"] --> WK[watchdog kick]
    T4["1 s proxy monitor"] --> RC[checkAndRecoverBcmRpcProxy]
    MD & EH & RC --> EHAL[eHAL / bcmphyutil / shell]
    EH -- thresholds crossed --> RS[powerReset + DTC]
    RS & MD --> DG[DiagManager]
    MSG[MsgReceive channel] --> DM[DispatchMessage] --> EH & DG
```

---

## 3. What is there — code inventory

```text
system\mgrcsm\
├── Inc\                        ← interfaces & the "vocabulary" of the module
│   ├── MgrCsmCmd.h             DIDs (0xF056–0xF060), DTCs (0x931A–0x931D), command enums
│   ├── EthTypes.h              timer IDs (innerTimer_t), error/status enums, link_t
│   ├── CMgrCSM.h / CEthernetMonitor.h / CEthernetInfo.h / CPacketLogger.h   base classes
│   ├── CEthernetMonitorStd.h/.High  variant constants (bcmphyutil FCS/reset commands)
│   ├── CEthernetInfoStd.h/.High     variant constants (PHY register commands)
│   ├── CPacketLoggerStd.h      netstat commands, DTC debounce constant
│   └── CEthernetUtils.h        executeCommand / readPhyRegisterDetails utility
├── service\
│   ├── Common\
│   │   ├── Main.cpp            main(): singleton → DoProcess()
│   │   ├── CMgrCSM.cpp         ★ core: DoProcess, isTimerCallback, DispatchMessage,
│   │   │                       SQI APIs, proxy recovery, suspend/resume, FOTA
│   │   ├── CEthernetMonitor.cpp monitoringDid() task loop + sendReset()
│   │   ├── CEthernetInfo.cpp   concrete DIDs: macAddrEcu, ethIpAddrDiag, arpTableDiag
│   │   ├── CPacketLogger.cpp   ethOpenTcpUdpPort base
│   │   └── CEthernetUtils.cpp  command execution wrapper
│   ├── Std_Variant\            standard build: CEthernetMonitorSTD / InfoSTD / PacketLoggerSTD
│   ├── High_Variant\           high build:      …HIGH + ARL table, different awk commands
│   ├── SystemUtils\SystemUtils.cpp  file/system call helpers
│   └── conf\cdc.MgrCSM.conf    launch config (§1)
├── ethhal\                     Broadcom stack glue: libEthHal (ehal.cpp, brcm_util.cpp),
│   │                           bcmlib\bcm_rpc_proxy, bcmsdk_2.6_host (SDK source), build scripts
├── unittests\testscripts\      gmock: UT_GMOCK_CMgrCSM.cpp, UT_GMOCK_CEthernetMonitorSTD/HIGH.cpp …
└── lib\, log\, test\
```

Class relationships:

```mermaid
classDiagram
    class CReceiver {<<framework>> +CreateReceiver() +DispatchMessage()*}
    class CMgrCSM {-mIsSuspended -mSqiWortValues +isTimerCallback()
        +getSqiWorstValue() +percentageOfSQI() +linkdownvaltoMC()
        +checkAndRecoverBcmRpcProxy() +restartBcmRpcProxy()}
    class CMgrCSM__Deploy {IPC notify helpers: isLinkDownCounterResultNotify, linkdownvaltoMCNotify...}
    class CEthernetMonitor {<<abstract>> +monitoringDid() +sendReset() +chkPortBusy()* +errorHandler()* +powerReset()*}
    class CEthernetMonitorStd {+sendLinkDownChk() +updateFCSerrorForInterface() +sendDtcState() +chkLinkDown()}
    class CEthernetInfo {<<abstract>> +eth1000BaseT1()* +resetEth1000T1()* +arlTableInfo()* +macAddrEcu() +ethIpAddrDiag() +arpTableDiag()}
    class CPacketLogger {<<abstract>> +ethMacDiag()* +ethOpenTcpUdpPort()}
    class SystemUtils {+systemCall() +openFile() +getLine() +removeFile()}
    CEthernetMonitor <|-- CEthernetMonitorStd
    CEthernetMonitor <|-- CEthernetMonitorHigh
    CMgrCSM --|> CReceiver
    CMgrCSM o-- CEthernetMonitor : pEthDidMonInstance + pEthDtcMonInstance
    CMgrCSM o-- CEthernetInfo : pEthInfInstance
    CMgrCSM o-- CPacketLogger : pPktCntInstance
    CMgrCSM o-- SystemUtils
    CEthernetMonitor o-- CEthernetInfo : composed per DID run
    CEthernetMonitor o-- CPacketLogger
```

Two variant families coexist behind identical base classes, selected by `HIGH_VARIANT_SUPPORT`; the constructor picks them (`make_unique<CEthernetInfoStd>()` vs `<CEthernetInfoHigh>()`), and small deltas exist even in shell commands (`ifconfig emac0` hardware-address line differs between Std/High platforms).

---

## 4. How it works — startup, concurrency, event flow

### 4.1 Startup sequence

```cpp
// main.cpp (abridged)
CMgrCSM::getInstance()->DoProcess();
```

`CMgrCSM::DoProcess()` ([CMgrCSM.cpp](system/mgrcsm/service/Common/CMgrCSM.cpp)):

1. Registers the process name → `CGlobalData::SetProcName("MgrCSM")`.
2. Subscribes to the diag bridge: `DiagManager::getInstance().subscribe(this, nullptr)`.
3. Arms its **periodic kernel timers** (framework `SetTimer` → QNX `timer_create(CLOCK_MONOTONIC)`, §6 detail in [drill-down](#6-timers--how-the-roads-are-kept-open)):
   - `ID_TIMER_ETHERNET_DIAGNOSE` — 10 s, periodic → DID sweep
   - `ID_TIMER_ETHERNET_DTC_NOTI` — 1 s, periodic → DTC evaluation
   - `MGRCSM_WATCHDOG_KICK_VALUE 0x5678` — 10 s, periodic → heartbeat
   - plus `ID_TIMER_BCM_CONTINUOUS_MONITOR` — 1 s, periodic → proxy health
4. Tell servicemanager that its kicks carry a **30 s grace** (`watchdogTimeoutSec = 10×3`).
5. `CreateReceiver()` → the thread **blocks forever** in QNX `MsgReceive()`. From now on MgrCSM owns **zero CPU when idle** — everything happens on timer/pulse/message events.

### 4.2 Threads inside the process

| Thread | Origin | Role |
|---|---|---|
| main | process entry | init → becomes the `MsgReceive` receiver loop |
| `MgrCSM-mq-recv` | framework (`pthread_setname_np`) | bridges POSIX-mqueue messages into the QNX channel |
| timer-callback threads | **kernel**, on each `SIGEV_THREAD` expiry | run `isTimerCallback(id)` |
| (diag bridge ctx) | DiagManager lib | asynchronous DTC/DID delivery |

The classically QNX part: **concurrency is rented, not owned** — the module builds almost no threads itself; the kernel delivers work.

### 4.3 Event dispatch — the single funnel

```cpp
void CMgrCSM::DispatchMessage(ProcId code, int16_t cmd, int16_t value, const void* pData, size_t size)
{
    if (code == TIMER_PULSE_CODE) { isTimerCallback(value); return; }   // timers (pulse mode)

    switch (cmd) {
      /* ---- diagnostic counter control (from MgrODI/tools) ---- */
      case IDS_UPDATE_GET_LINKDONW_COUNTER:        isLinkDownCounterResultToUtil(...);  break;
      case IDS_UPDATE_ACTIVATE_LINKDONW_COUNTER:   setActDeActLinkDownCounter(ACTIVATE);break;
      case IDS_UPDATE_DEACTIVATE_LINKDONW_COUNTER: reset counter + DEACTIVATE;            break;
      case IDS_UPDATE_GET_FCSERROR_COUNTER / ACTIVATE / DEACTIVATE:   ...                 break;
      case IDS_UPDATE_SET_LINKDONW_COUNTER_THRESHOLD / _FCSERROR...:  set threshold       break;

      /* ---- faults & lifecycle ---- */
      case IDM_MCSM_MHWIO_ETH_SWITCH_ERROR_NOTIFICATION: linkdownvaltoMC(code, getMCLinkDownval()); break;
      case IDM_FOTA_UPGRADE_START_NOTIFICATION:     handleFotaUpgradeStartNotification(code); break;
      case IDM_FOTA_UPGRADE_STOP_NOTIFICATION:      handleFotaUpgradeStopNotification(code);  break;
      case IDM_HOST_PREPARE_SUSPEND:   handlePrepareSuspend();  ack servicemanager; break;
      case IDM_HOST_RESUME:            handleResume();          ack servicemanager; break;
      case IDM_HOST_PREPARE_SHUTDOWN:  ack servicemanager;      break;
      case IDM_WATCHDOG_KICK_CONFIRM:  /* log only */           break;
    }
}
```

And the timer side of the same funnel:

```cpp
bool CMgrCSM::isTimerCallback(const int32_t timerId) {
    switch (timerId) {
        case ID_TIMER_ETHERNET_DIAGNOSE:  pEthDidMonInstance->monitoringDid();  break;   // 10 s
        case ID_TIMER_ETHERNET_DTC_NOTI:  if (!mIsSuspended) pEthDtcMonInstance->errorHandler(); break; // 1 s
        case MGRCSM_WATCHDOG_KICK_VALUE:  SendMessage(servicemanager::NAME, IDM_WATCHDOG_KICK, &watchdogTimeoutSec, sizeof); break;
        case ID_TIMER_BCM_CONTINUOUS_MONITOR: /* proxy health → recovery */      break;
    }
}
```

---

## 5. What it monitors — the complete catalog

### 5.1 Ports (the fixed topology)

```cpp
// Inc/CEthernetInfo.h
typedef enum port : uint8_t { PORT_PCU = 0, PORT_CAMERA = 4, PORT_QNX = 5, PORT_GVM = 6 } port_t;
```

| Port | Connected world |
|---|---|
| `PORT_PCU` (idx 0) | PCU — powertrain/chassis controller over 1000BASE-T1 |
| `PORT_CAMERA` (idx 4) | camera node |
| `PORT_QNX` (idx 5) | QNX-side internal link |
| `PORT_GVM` (idx 6) | GVM vehicle-domain node |
| emac0 | the CDC's own MAC (used for MAC/IP diagnostics) |

### 5.2 Monitoring catalog (what the 10 s/1 s loops look at)

| # | Monitored item | Data source | Consumer / result |
|---|---|---|---|
| 1 | **Link up/down per port** | `bcmphyutil -r 1 1` → reg 1: `0x0006` = UP, `0x0002` = DOWN | DTC 0x931A–0x931D + master-control notify |
| 2 | **FCS (CRC) error count on link** | enable `-w 1 9001 0200`, read `-r 1 9003`, clear `-w 1 9003 0x0000` | accumulate → threshold 20 → `powerReset()` |
| 3 | **SQI current & worst** | `-r 1 8052`: current = `(v & 0x000E) >> 1`, worst = `(v & 0x00E0) >> 5` | 0xF056 byte 3/4; `getSqiWorstValue (%)` |
| 4 | **Master/Slave role** | `-r 1 834`: `0xc001` = MASTER, `0x8001` = SLAVE | 0xF056 byte 1 (or 0xFF unavailable) |
| 5 | **Channel/cable diagnostic** | `bcmphyutil -i` + `-u`; cable statuses OK/SHORT/OPEN/WRONG_POL | 0xF056 byte 5 — currently forced `UNAVAILABLE 0xFF` (known open issue, comment in code) |
| 6 | **PHY reset state** | write `TRIGGER_PHY_RESET 0xAA` / `RESET_INPROGRESS 0xBB` watch | 0xF057 (reset itself delegated: "not in the CSM") |
| 7 | **MAC address of ECU** | `ifconfig emac0 \| awk ...` (Std/High differ) | DID 0xF05B (7-byte payload) |
| 8 | **IP addresses/interfaces** | `ifconfig \| awk '/broadcast/...'` | DID 0xF05E (count + IP + mask, 9-byte payload) |
| 9 | **Open TCP/UDP ports** | `netstat -a \| awk ...` (Std/High awk differ) | port-scan diagnostic via `ethOpenTcpUdpPort` |
| 10 | **ARP table** | `arp -a \| awk ...`, type DYNAMIC 0x0D / STATIC 0x05 | DID 0xF060 (16-byte payload: local IP, entry IP, MAC, type) |
| 11 | **ARL table (High variant only)** | eHAL switch helper | ARL diagnostic (`arlTableInfo`, skipped in Std) |
| 12 | **Port counter statistics** | eHAL MIB counters through CPacketLogger | packet statistics DID (mac layer diag) |
| 13 | **bcm_rpc_proxy liveness** | 1 s `ID_TIMER_BCM_CONTINUOUS_MONITOR` probe | auto-restart + 3 s verify (§7.4) |
| 14 | **Its own liveness** | watchdog kick timer 0x5678 | servicemanager → HW watchdog (§7.5) |

### 5.3 The DID payload layouts (what diagnostic actually receives)

**0xF056 — 1000BASE-T1 physical layer diagnostic** (5 bytes):

| Byte | Content | Values |
|---|---|---|
| 0 | number of 1000BASE-T1 interfaces | `BASE1000_T1_INTERFACES_STD` |
| 1 | master/slave | `0x00` MASTER · `0xAA` SLAVE · `0xFF` unavailable |
| 2 | link status | `0xAA` UP · `0x00` DOWN · `0xFF` unavailable |
| 3 | SQI current | `(reg8052 & 0x000E) >> 1` |
| 4 | SQI worst | `(reg8052 & 0x00E0) >> 5` |
| 5 | channel diagnostic | `0xFF` (temporarily fixed; see code comment) |

**0xF057 — PHY reset**: byte0 = interface count, byte1 = `UNAVAILABLE` (reset is invoked from another interface by design).

**0xF05B — MAC of ECU**: `[count][6-byte MAC]`.

**0xF05E — IP diagnostic**: `[count][4-byte IPv4][4-byte mask]` (per entry).

**0xF060 — ARP diagnostic**: `[count][4-byte local IP][4-byte entry IP][6-byte MAC][1-byte type]`.

All delivered via `DiagManager::getInstance().setMonitoringDID(did, didData)`.

---

## 6. Timers — how the heartbeats are kept (logic)

| Timer (id) | Period | Handler | Skip conditions |
|---|---|---|---|
| `ID_TIMER_ETHERNET_DIAGNOSE` (`innerTimer_t`, base `ID_TIMER_START = 8000`) | 10 s | `monitoringDid()` | eHAL tasks skipped when `mIsSuspended \|\| bFotaUpgradeFlag` |
| `ID_TIMER_ETHERNET_DTC_NOTI` | 1 s | `errorHandler()` | entire handler skipped when `mIsSuspended` |
| `MGRCSM_WATCHDOG_KICK_VALUE = 0x5678` | 10 s | send kick (30 s grace) | never (must keep running) |
| `ID_TIMER_BCM_CONTINUOUS_MONITOR` | 1 s | proxy health/recovery | paused in suspend/FOTA windows |

Mechanism (framework `CTimer`, consumed by all managers): every timer is a **kernel object** armed with `timer_create(CLOCK_MONOTONIC, ...)` + `timer_settime(it_value, it_interval)`. Because MgrCSM registers a callback, expiry uses `SIGEV_THREAD_INIT` → the **kernel spawns a thread** that runs the registered `std::function`; without a callback the same framework would send a `TIMER_PULSE_CODE` **pulse** received in `DispatchMessage`. `CLOCK_MONOTONIC` ensures NTP/RTC jumps never distort the watch cadence. Re-registering the same id auto-kills the old timer; `KillTimer/GetRemainTime/timer_getoverrun` round out lifecycle inspection.

**Why kernel timers matter here:** the 1 s DTC decision and the 10 s heartbeat are exact *even if* one evaluation overshoots — the next expiry is already queued in the kernel. No software sleep loops, no drift.

---

## 7. How it does the main things — the four mechanisms

### 7.1 Mechanism 1 — shell bridging to the PHY (`CEthernetUtility` + `SystemUtils`)

For most PHY-level data MgrCSM executes the **`bcmphyutil`** CLI and parses stdout (`std::stringstream` + `std::hex`):

| Action | Command | Parse result |
|---|---|---|
| read link | `bcmphyutil -r 1 1` | `REG_LINK_UP_VAL 0x0006` / `REG_LINK_DOWN_VAL 0x0002` |
| read master/slave | `bcmphyutil -r 1 834` | `REG_MASTER_VAL 0xc001` / `REG_SLAVE_VAL 0x8001` |
| read SQI | `bcmphyutil -r 1 8052` | current & worst via bit-shifts (§5.2) |
| enable FCS capture | `bcmphyutil -w 1 9001 0200` | — (sets `mbFcsEnableFlag`; retried if a read fails) |
| read FCS count | `bcmphyutil -r 1 9003` | raw counter |
| clear FCS count | `bcmphyutil -w 1 9003 0x0000` | after sampling |
| power reset PHY | `bcmphyutil -w 1 0 8000` | recovery action (SRS ETH-NWK-CSM-032a.1) |
| channel diag init/trigger | `bcmphyutil -i` / `bcmphyutil -u` | cable status OK/SHORT/OPEN/WRONG_POL |

Failures log with the exact caller (`executeCommand(cmd, output, "chkLinkDown")`-style 3rd arg) and degrade gracefully: FCS reads retry `enableFcsErrBcmUtilStatus()`; invalid register reads become `UNAVAILABLE (0xFF)` bytes rather than crashes.

### 7.2 Mechanism 2 — eHAL / Broadcom SDK path (switch-level data)

Packet statistics, ARL, VLAN/CoS programming go through **eHAL** (`ethhal/libEthHal/src/ehal.cpp`, `brcm_util.cpp`) fronted by the **bcm_rpc_proxy** daemon:
- `get/set_port_vid_and_priority` — 802.1p priority **0–7 only** (`CHECK priority > 7U → INVALID_PARAM`).
- `update_cos_vlan(vlan_id, use_queue_priority, queue_priority)` — CoS queue mapping.
- High variant: ARL table reads.
> Concept: **OS priority (0–255) vs autonomy of the switch: PCP 0–7 & CoS queues** — never mix them up in reviews.

### 7.3 Mechanism 3 — diagnostics reporting (`DiagManager`)

- `setMonitoringDID(did, bytes)` — answers the 10 s sweep with DID payloads (§5.3).
- `setDTC(dtcCode, FAULT_TYPE 0x8F, PASS/FAIL)` — raises/clears the link-down DTCs (0x931A PCU, 0x931B CAMERA, 0x931C QNX, 0x931D GVM).
- Counter/threshold remote control: diag may `ACTIVATE/DEACTIVATE` counters and set `SET_*_THRESHOLD` values via MgrODI commands; deactivated counters also get zeroed.

### 7.4 Mechanism 4 — recovery & self-defense

1. **Counter-driven reset (1 s path).** With a debounced state machine (`checkSendDtcState`): only after **5 consecutive seconds** (`DTC_TIMER_VAL_FIVE_SEC = 0x05` in [CPacketLogger.h](system/mgrcsm/Inc/CPacketLogger.h)) of the same (changed) link state is a **DTC** emitted. Independently, `mLinkDownCnt` / `mFcsErrCnt` accumulate; crossing **threshold 20** (`mNoOfLinkDownThreshold` / `mNoOfFcsErrThreshold`) triggers `sendReset() → powerReset()` — and both reset paths push *trespass counters* (`mLinkDownTrespassCnt`, `mFcsErrTrespassCnt`) up, saturating at 10 000 (`mMaxCnt*`).
2. **Proxy restart (1 s monitor).** `checkAndRecoverBcmRpcProxy()` → `restartBcmRpcProxy(shouldKillFirst)`; `BCM_RPC_POST_RECOVERY_VERIFY_SEC = 3` — re-verify after 3 s before trusting metrics again.
3. **Lifecycle gating.** `IDM_HOST_PREPARE_SUSPEND` sets `mIsSuspended=true` (DTC handler no-ops; eHAL DIDs skipped) → acks to servicemanager; `IDM_HOST_RESUME` re-opens the gates. FOTA does the same with `bFotaUpgradeFlag` so flash-write windows are never disturbed by switch access.
4. **Watchdog (platform-wide).** Every 10 s: `SendMessage(servicemanager::NAME, IDM_WATCHDOG_KICK, 30 s)`. Miss ~3 kicks → servicemanager treats MgrCSM as hung. Underlying HW-watchdog control (used by managers) binds at runtime: `CQnxWatchdog` → `dlopen("/base/usr/Inc/lib/libOS.so.1")`, `dlsym("IsWdtReset"/"WdtControl"/"Kick")`.

### 7.5 What it *is not*

- It does **not** implement the diag protocol itself (DiagManager/mgrdiagbridge does).
- It does **not** drive the switch registers directly (eHAL/BCM RPC proxy does).
- It does **not** re-prioritize itself or spawn worker threads by policy (kernel timers + framework do).

---

## 8. Important concepts (read this before touching the code)

1. **Event-driven, never polling.** After `CreateReceiver()` the main thread sits in `MsgReceive()`; QNX blocks it. ~All CPU cost happens inside timer-callback bursts — this is why MgrCSM never needs `nice`/loop tuning.
2. **Fixed-priority FIFO scheduling.** QNX's 256-level preemptive scheduler; MgrCSM runs at priority 10 (conf `"Priority": 0` mapped `10 − 0`). Children inherit the spawn-time priority, which is why `MgrTsk` re-prioritises itself briefly around `spawnv()`.
3. **Kernel timers vs. software loops.** Periods live in the kernel (`CLOCK_MONOTONIC`); callbacks/adapters (`SIGEV_THREAD`) arrive on time even after long ticks. Consequences: DTC debounce `5 × 1 s` and watchdog `10 s / 30 s` are trustworthy.
4. **Priority inheritance is everywhere.** Pulses are sent with `SIGEV_PULSE_PRIO_INHERIT`; servers get boosted by clients. The module's own `mTimerCallbackSem` (`sem_init(...,0,1)`) guards callback re-entry — respect it when adding timers.
5. **Microkernel fault isolation = recovery, not reboot.** A dead `bcm_rpc_proxy` is detected and **re-spawned**; a hung manager is caught by the watchdog chain. This is *the* QNX design payoff on the CDC.
6. **Debounce before blame.** Link states must persist 5 s before a DTC; counters must cross 20 before a reset. Transient glitches are logged, not reported (prevents stray DTCs in workshops).
7. **Counters vs. trespass counters.** `mLinkDownCnt/mFcsErrCnt` = live hazard level (reset after action); `m*TrespassCnt` = saturation-capped *history* of how many times the threshold was crossed (safety/stats bookkeeping).
8. **Two-variant discipline.** Std vs High differ in ports/CMD grammars/ARL support. Touch the variant headers, not scattered literals — compile flag `HIGH_VARIANT_SUPPORT` is the switch.
9. **Guard-flag lifecycle.** `mIsSuspended` (power) and `bFotaUpgradeFlag` (flash) are checked at *two* levels: whole-handler skip (1 s DTC) and per-task skip (eHAL DIDs in the 10 s sweep) — know both when adding tasks.
10. **"Priorities" come in three flavors** — OS thread priority (scheduler), DTC/fault priority in diag messaging, and switch PCP/CoS (network QoS). MgrCSM only meaningfully touches the last via eHAL and the first only implicitly via conf.

---

## 9. Quick reference — constants table

| Constant | Value | Defined in | Meaning |
|---|---|---|---|
| `PORT_PCU / CAMERA / QNX / GVM` | 0 / 4 / 5 / 6 | CEthernetInfo.h | switch port indices |
| `DTC_GET_PCU_LINKDOWN_CHK` … `_GVM` | 0x931A–0x931D | MgrCsmCmd.h | per-port link-down DTC |
| `DID_GET_ETH_1000BASE … DID_ARP_TABLE_DIAG` | 0xF056…0xF060 | MgrCsmCmd.h | monitored DIDs |
| `FAULT_TYPE / ETH_FAULT_TYPE / ETH_STATE_DTC` | 0x8F / 0x49 / 0x932F | CEthernetMonitor.h | fault classes |
| `LINK_UP_VAL / LINK_DOWN_VAL (reg read)` | 0x0006 / 0x0002 | CEthernetInfo.h | PHY reg 1 decode |
| `MASTER / SLAVE / UNAVAILABLE (reported)` | 0x00 / 0xAA / 0xFF | CEthernetInfo.h | 0xF056 byte 1 |
| `REG_MASTER_VAL / REG_SLAVE_VAL (raw)` | 0xc001 / 0x8001 | CEthernetInfo.h | PHY reg 834 decode |
| `REG_SQI_CURRENT_VAL / WORST (masks)` | 0x000E / 0x00E0 | CEthernetInfo.h | PHY reg 8052 bit-fields |
| `SQIMINVAL / SQIMAXVAL` | 0 / 7 | CMgrCSM.h | SQI normalization band |
| `DTC_TIMER_VAL_FIVE_SEC` | 0x05 | CPacketLogger.h | link-state debounce ticks |
| `mNoOfLinkDownThreshold / mNoOfFcsErrThreshold` | 20 / 20 | CEthernetMonitor.cpp | reset-trigger points |
| `mMaxCntLinkdownTrespass / mMaxCntFcsErrTrespass` | 10000 / 10000 | CEthernetMonitor.cpp | trespass caps |
| `MGRCSM_WATCHDOG_KICK_VALUE` | 0x5678 (timer id) | CMgrCSM.cpp | heartbeat timer id |
| `watchdogTimeoutSec` | 30 (10×3) | CMgrCSM.cpp | kick grace period |
| `BCM_RPC_POST_RECOVERY_VERIFY_SEC` | 3 | CMgrCSM.cpp | proxy re-check delay |
| `MAX_PORT_CNT / MAX_PORT_NUM` | 7 / 4 | CEthernetMonitor.h | SQI array size / active ports |

---

## 10. Self-check (5-minute quiz for new joiners)

1. Which thread consumes no CPU at all during standby, and why?
2. Name MgrCSM's four periodic jobs and their periods.
3. Why `CLOCK_MONOTONIC` and not `CLOCK_REALTIME`?
4. What is reported in 0xF056 byte 3, and how is it computed from register 8052?
5. When exactly does a link-down DTC fire, and what *reset* happens at counter 20?
6. What guards the 10 s sweep during FOTA, and at which two levels?
7. What distinguishes `mFcsErrCnt` from `mFcsErrTrespassCnt`?
8. Who sets MgrCSM's priority, when, and what value results?
9. A tester deactivates the FCS counter — what happens to `mFcsErrCnt` and to reset actions?
10. Where is the one place to add a new periodic job, and what must you handle?

<details><summary><b>Answers</b></summary>

1. The main thread — it blocks in `MsgReceive()`; QNX schedules only ready threads.
2. DID sweep 10 s · DTC evaluation 1 s · watchdog kick 10 s · bcm_rpc_proxy monitor 1 s.
3. Immune to wall-clock (NTP/RTC) steps; heartbeat/debounce must not drift.
4. SQI current — `(reg & 0x000E) >> 1` (worst: `(reg & 0x00E0) >> 5`).
5. After 5 consecutive 1 s evaluations of the changed state (`DTC_TIMER_VAL_FIVE_SEC`); `powerReset()` (`bcmphyutil -w 1 0 8000`) when link-down or FCS count ≥ 20 (SRS ETH-NWK-CSM-032a.1).
6. `bFotaUpgradeFlag` — per-task skip for eHAL DIDs (indices 0, 3) in the sweep *and* handler-level pausing.
7. Live counter (reset to 0 after acting) vs saturated history of threshold crossings (max 10 000).
8. `MgrTsk` before `spawnv()` temporarily sets conf priority → child inherits → QNX prio `10 − 0 = 10`.
9. It is zeroed and left at 0 (DEACTIVATE also prevents accumulation); no reset actions occur until reactivated.
10. `DoProcess()` → `SetTimer(id, sec, msec, true, cb)` with a unique id + `isTimerCallback(id)` case + busy/suspend guards (`mTimerCallbackSem` protects callback re-entry).

</details>

---

*Grounded in `system/mgrcsm` sources (Cheetah / Nissan-CDC, 2026-12). For platform-level QNX theory, see [kt.md](./kt.md); for QNX-topics-mapped-to-this-module, see [nissan-cdc.md](./nissan-cdc.md).*
