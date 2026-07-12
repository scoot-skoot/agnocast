# Understanding Agnocast: A Developer Guide

This guide explains how Agnocast works at a systems level and how to navigate this repository. It complements (does not replace) the topic-specific docs under [`docs/`](./) and the official [Getting Started Guide](https://autowarefoundation.github.io/agnocast_doc/environment-setup/).

---

## Table of Contents

1. [What Agnocast Is](#1-what-agnocast-is)
2. [Big Picture Architecture](#2-big-picture-architecture)
3. [Repository Layout](#3-repository-layout)
4. [Core Data Path (Publish → Subscribe)](#4-core-data-path-publish--subscribe)
5. [Key Abstractions Concepts](#5-key-abstracted-concepts)
6. [Two Integration Stages](#6-two-integration-stages)
7. [Executors and CIE](#7-executors-and-cie)
8. [ROS 2 Bridge](#8-ros-2-bridge)
9. [Discovery and CLI](#9-discovery-and-cli)
10. [Suggested Learning Path](#10-suggested-learning-path)
11. [External Resources](#11-external-resources)
12. [Runnable Samples and Tests](#12-runnable-samples-and-tests)

---

## 1. What Agnocast Is

Agnocast is an **rclcpp-compatible, true zero-copy IPC middleware** for ROS 2. Unlike DDS loaned messages (which typically require fixed-size / bounded types), Agnocast supports **unsized message types** — including dynamically sized fields such as `std::vector` and strings — while keeping payloads in shared memory instead of serializing them across process boundaries.

At a high level:

| Piece | Responsibility |
|-------|----------------|
| **Kernel module (`agnocast_kmod`)** | Topic graph, message entry tracking, QoS depth, reference bitmaps, virtual-address mempool assignment |
| **Heaphook (`agnocast_heaphook`)** | `LD_PRELOAD` library that redirects heap allocations into shared memory during loaned-message construction |
| **Userspace library (`agnocastlib`)** | Pub/sub API, `ipc_shared_ptr`, executors, bridge, message filters |
| **POSIX SHM + MQ** | Payload storage (`/dev/shm/agnocast@pid`) and wake-up notifications (`/dev/mqueue/...`) |

Agnocast does **not** replace DDS for everything. Stage 1 nodes still use ROS 2/DDS for ordinary ROS topics, parameters, and discovery of ROS endpoints. Agnocast owns the zero-copy path for Agnocast publishers/subscribers.

---

## 2. Big Picture Architecture

```mermaid
flowchart TB
    subgraph userspace [Userspace - per process]
        App[ROS 2 / Agnocast node]
        Lib[agnocastlib]
        Hook[agnocast_heaphook via LD_PRELOAD]
        App --> Lib
        Hook -->|malloc/free during borrow window| Lib
    end

    subgraph kernel [Kernel]
        Kmod["agnocast_kmod (/dev/agnocast)"]
        Kmod <-->|ioctl| Lib
    end

    subgraph ipc [POSIX IPC]
        SHM["/dev/shm/agnocast@pid"]
        MQ["/dev/mqueue/agnocast@topic@sub_id"]
        Lib --> SHM
        Lib --> MQ
    end

    subgraph daemons [Background daemons]
        Unlink[Unlink daemon - SHM/MQ cleanup]
        BridgeBM[Bridge Manager]
        Lib --> Unlink
        Lib --> BridgeBM
    end

    subgraph discovery [CLI / discovery]
        Agent[ros2agnocast_discovery_agent]
        CLI[ros2 agnocast verbs]
        Wrapper[agnocast_ioctl_wrapper]
        Agent --> Wrapper --> Kmod
        CLI --> Wrapper
    end

    BridgeBM -->|R2A / A2R| DDS[ROS 2 DDS / RMW]
```

### Process bootstrap

1. Process starts with `LD_PRELOAD=libagnocast_heaphook.so`.
2. Heaphook’s `__libc_start_main` wrapper calls `initialize_agnocast()`.
3. Library opens `/dev/agnocast`, checks version consistency (kmod / heaphook / lib), and issues `AGNOCAST_ADD_PROCESS_CMD`.
4. Kernel assigns a fixed virtual mempool address; userspace maps `/agnocast@pid` with `shm_open` + `mmap`.
5. First process in an IPC namespace may spawn:
   - an **unlink daemon** that cleans SHM/MQ when processes exit
   - a **bridge manager** (depending on `AGNOCAST_BRIDGE_MODE`)
6. Heaphook initializes a TLSF allocator over the mapped mempool.

---

## 3. Repository Layout

```text
agnocast/
├── agnocast_kmod/          # Linux kernel module (ioctl ABI, QoS, refs, mempool VA)
├── agnocast_heaphook/      # Rust LD_PRELOAD heap redirector
├── docs/                   # Design notes and feature guides
├── model_checking/         # Promela models for CIE
├── scripts/                # Setup, build, sample launch, e2e tests
└── src/
    ├── agnocast/                      # Metapackage
    ├── agnocastlib/                   # Core C++ library
    ├── agnocast_components/           # Component containers + CMake register macro
    ├── agnocast_ioctl_wrapper/        # C ABI for Python CLI / discovery
    ├── ros2agnocast/                  # ros2 CLI extensions
    ├── ros2agnocast_discovery_agent/  # Per-IPC-namespace discovery daemon
    ├── ros2agnocast_discovery_msgs/   # Gossip message definitions
    ├── agnocast_cie_thread_configurator/  # CIE scheduling configurator
    ├── agnocast_cie_config_msgs/      # CIE config messages
    ├── agnocast_sample_interfaces/    # Sample message types (e.g. DynamicSizeArray)
    ├── agnocast_sample_application/   # Reference nodes
    └── agnocast_e2e_test/             # Integration / launch tests
```

### Package cheat sheet

| Package | What it does |
|---------|----------------|
| `agnocastlib` | Pub/sub, smart pointers, executors, bridge, message_filters, Stage 2 `agnocast::Node` |
| `agnocast_components` | `agnocast_component_container{,_mt,_cie}` and `agnocast_components_register_node()` |
| `agnocast_ioctl_wrapper` | Stable C API used by Python tools to query kernel state |
| `ros2agnocast` | `ros2 topic list_agnocast`, bridge plugin generation, bag helpers, daemon status |
| `ros2agnocast_discovery_agent` | Snapshots local Agnocast state and gossips on `/_agnocast_discovery` |
| `agnocast_cie_thread_configurator` | Affinity / priority / RT throttling for CIE threads |
| `agnocast_sample_*` / `agnocast_e2e_test` | Learning and validation |

Versioning note: changes that break the **kmod ↔ agnocastlib ioctl ABI** are **minor**; user-facing API breaks are **major**. See [`CONTRIBUTING.md`](../CONTRIBUTING.md).

---

## 4. Core Data Path (Publish → Subscribe)

### Publisher path

```text
borrow_loaned_message()
  → increment borrowed-publisher counter (enables heaphook → SHM)
  → new MessageT() allocated in shared mempool
  → user fills fields (further heap allocs in this window also go to SHM)
publish(std::move(msg))
  → invalidate userspace references on the control block
  → AGNOCAST_PUBLISH_MSG_CMD (kernel inserts entry, applies publisher QoS depth)
  → zero-length MQ notification to each subscriber
  → delete any addresses the kernel released due to depth overflow
```

Concrete API (see `src/agnocast_sample_application/src/minimal_publisher.cpp`):

```cpp
auto message = publisher->borrow_loaned_message();
message->id = count_;
message->data.push_back(...);   // dynamic growth lands in shared memory
publisher->publish(std::move(message));
```

### Subscriber path

```text
create_subscription()
  → AGNOCAST_ADD_SUBSCRIBER_CMD
  → open receiver MQ, register CallbackInfo
executor epoll wakes on MQ
  → mq_receive (empty payload = wake-up only)
  → AGNOCAST_RECEIVE_MSG_CMD
  → mmap any not-yet-mapped publisher SHMs read-only
  → wrap entry addresses in ipc_shared_ptr<const MessageT>
  → invoke user callback
  → last userspace ref drop → AGNOCAST_RELEASE_SUB_REF_CMD
```

Messages are **pointers into a fixed virtual address space**, not serialized DDS samples. Publisher and subscribers mmap the same physical pages at the **same virtual addresses**, which is why unsized nested allocations remain valid across processes.

---

## 5. Key Abstracted Concepts

### Shared memory mempool

- One writable mempool per process, named `/agnocast@pid`.
- Kernel assigns a fixed VA range (default start around `0x40000000000`, default size 8 GB via `mempool_size_gb`).
- Subscribers map publisher mempools **read-only** at the same VA.
- Details: [`docs/shared_memory.md`](./shared_memory.md).

### Heaphook borrow window

Not all heap traffic goes to shared memory. Allocations are redirected only while `agnocast_get_borrowed_publisher_num() > 0` — i.e. between `borrow_loaned_message()` and `publish()`. That approximates “only objects reachable from `ipc_shared_ptr` live in SHM.”

Details: [`docs/heaphook_alignment.md`](./heaphook_alignment.md), [`docs/how_to_set_environment_variables.md`](./how_to_set_environment_variables.md).

### Message queues as wake-ups

POSIX MQs carry **notifications**, not payloads. The payload is intentionally empty; after `mq_receive`, the subscriber must ioctl the kernel for entry IDs and addresses.

Naming: `/agnocast@<topic_with_slashes_as_underscores>@<topic_local_id>`.

Details: [`docs/message_queue.md`](./message_queue.md).

### `ipc_shared_ptr` dual lifetime

| Layer | Mechanism |
|-------|-----------|
| Userspace | Atomic refcount on a per-process `control_block` |
| Kernel | Per-entry bitmap of subscribers that still hold a reference |
| Safety | After `publish()`, publisher-side pointers are invalidated; misuse terminates |

Read: `src/agnocastlib/include/agnocast/agnocast_smart_pointer.hpp`.

### QoS depth

- **Publisher side**: kernel may release oldest *unreferenced* entries when count exceeds publisher depth.
- **Subscriber side**: receive window is derived from newest entry minus subscriber depth; `latest_received_entry_id` prevents duplicates.
- Transient-local subscribers get an immediate history drain when registered with the executor.

### `topic_local_id`

Per-topic IDs for publishers/subscribers (used in MQ names and kernel bitmaps). Distinguishes multiple pubs/subs in the same process on the same topic.

### Cleanup daemon

Forked from the first Agnocast process in an IPC namespace. Polls the kernel for exited PIDs and unlinks leftover SHM/MQ objects. Do **not** kill it with broad `killall` patterns — see root README Troubleshooting.

---

## 6. Two Integration Stages

| Stage | Node type | Executor | When to use |
|-------|-----------|----------|-------------|
| **1** | `rclcpp::Node` + `agnocast::create_publisher/subscription` | `*AgnocastExecutor` | Gradual migration; mix ROS 2 and Agnocast topics |
| **2** | `agnocast::Node` (no DDS participant) | `AgnocastOnly*Executor` | Max performance; Agnocast-only graphs |

Interface comparison: [`docs/agnocast_node_interface_comparison.md`](./agnocast_node_interface_comparison.md).

Stage 1 sample: `minimal_publisher.cpp` / `minimal_subscriber.cpp`.
Stage 2 sample: `no_rclcpp_publisher.cpp` / `no_rclcpp_subscriber.cpp` / `no_rclcpp_pubsub.cpp`.

---

## 7. Executors and CIE

Agnocast executors add an **epoll-driven Agnocast wait path** alongside rclcpp’s wait set so MQ notifications, Agnocast timers, and ROS 2 callbacks can be scheduled together.

| Executor | Behavior |
|----------|----------|
| `SingleThreadedAgnocastExecutor` | One thread; interleaved Agnocast + ROS 2 work |
| `MultiThreadedAgnocastExecutor` | Separate pools for Agnocast vs ROS 2 |
| `CallbackIsolatedAgnocastExecutor` | One OS thread per callback group (CIE) |

CIE docs:

- In-repo: [`docs/callback_isolated_executor_for_agnocast.md`](./callback_isolated_executor_for_agnocast.md)
- Upstream concept: [callback_isolated_executor](https://github.com/autowarefoundation/callback_isolated_executor)
- Thread configurator package: `agnocast_cie_thread_configurator`

Component containers live in `agnocast_components` (`agnocast_component_container`, `_mt`, `_cie`). Prefer `agnocast_components_register_node()` over the deprecated containers still present under `agnocastlib`.

---

## 8. ROS 2 Bridge

The bridge forwards between Agnocast and ordinary ROS 2 endpoints:

- **R2A**: ROS 2 publisher → Agnocast subscriber
- **A2R**: Agnocast publisher → ROS 2 subscriber

Controlled by `AGNOCAST_BRIDGE_MODE`:

| Mode | Value | Shape |
|------|-------|-------|
| Off | `0` / `off` | No ROS interop |
| Standard (default) | `1` / `standard` | One Bridge Manager per Agnocast process |
| Performance | `2` / `performance` | One global manager + prebuilt plugins |

Full details: [`docs/agnocast_ros2_bridge.md`](./agnocast_ros2_bridge.md).

---

## 9. Discovery and CLI

The kernel tracks topic names and QoS, but **not** ROS message type strings. Userspace writes a type registry under tmpfs; the discovery agent merges ioctl snapshots with that registry and publishes `AgnocastDaemonState` on `/_agnocast_discovery`.

Useful entry points:

- `src/ros2agnocast/` — CLI verbs
- `src/ros2agnocast_discovery_agent/` — daemon
- [`docs/ros2_command_extension.md`](./ros2_command_extension.md)

---

## 10. Suggested Learning Path

Work through these in order. Each step has a concrete artifact to open.

### Pass 1 — Conceptual (≈ one sitting)

1. Root [`README.md`](../README.md) — purpose, supported env, build/test entry points
2. [`docs/shared_memory.md`](./shared_memory.md) — mempool model and heaphook policy
3. [`docs/message_queue.md`](./message_queue.md) — notification vs payload
4. Papers / talks listed in [External Resources](#11-external-resources)

### Pass 2 — Kernel ↔ userspace contract

1. `agnocast_kmod/agnocast.h` — ioctl structs and limits
2. Skim publish / receive in `agnocast_kmod/agnocast_ioctl.c`
3. `agnocast_kmod/agnocast_memory_allocator.h` — VA assignment
4. `agnocast_heaphook/src/lib.rs` — when allocations hit SHM

### Pass 3 — Userspace library

1. `src/agnocastlib/src/agnocast.cpp` — init, SHM map, daemons
2. `include/agnocast/agnocast_publisher.hpp` — borrow / publish
3. `src/agnocastlib/src/agnocast_callback_info.cpp` — MQ → ioctl → callback
4. `include/agnocast/agnocast_smart_pointer.hpp` — lifetime rules
5. `src/agnocastlib/src/agnocast_single_threaded_executor.cpp` — scheduling loop

### Pass 4 — Features you need

| If you care about… | Read… |
|--------------------|-------|
| Mixing with ROS 2 nodes | [`agnocast_ros2_bridge.md`](./agnocast_ros2_bridge.md) |
| Real-time callback isolation | [`callback_isolated_executor_for_agnocast.md`](./callback_isolated_executor_for_agnocast.md) |
| Stage 2 `agnocast::Node` | [`agnocast_node_interface_comparison.md`](./agnocast_node_interface_comparison.md) |
| Message sync filters | [`message_filters_user_guide.md`](./message_filters_user_guide.md), [`message_filters_design_document.md`](./message_filters_design_document.md) |
| Autoware | [`autoware_integration.md`](./autoware_integration.md) |
| CLI / discovery | [`ros2_command_extension.md`](./ros2_command_extension.md) |
| Env / LD_PRELOAD | [`how_to_set_environment_variables.md`](./how_to_set_environment_variables.md) |

### Pass 5 — Run something

Follow [Runnable Samples and Tests](#12-runnable-samples-and-tests).

---

## 11. External Resources

### Official documentation site

- [Agnocast docs (Getting Started / environment setup)](https://autowarefoundation.github.io/agnocast_doc/environment-setup/)
- [System configuration](https://autowarefoundation.github.io/agnocast_doc/environment-setup/configuration/)
- [CIE integration guide](https://autowarefoundation.github.io/agnocast_doc/callback-isolated-executor/integration-guide/)

### Papers (primary design rationale)

1. **ROS 2 Agnocast: Supporting Unsized Message Types for True Zero-Copy Publish/Subscribe IPC** (ISORC 2025) — [IEEE](https://ieeexplore.ieee.org/document/11173025) · [PDF](https://www.arxiv.org/pdf/2506.16882)
2. **ipc_shared_ptr: A Publish/Subscribe-Aware Smart Pointer…** (ISORC 2026, to appear) — [arXiv](https://arxiv.org/abs/2605.04226) · [PDF](https://arxiv.org/pdf/2605.04226)
3. **Middleware-Transparent Callback Enforcement…** (RTAS 2025 WiP, CIE) — [IEEE](https://ieeexplore.ieee.org/document/11018762) · [PDF](https://arxiv.org/pdf/2505.06546)

### Talks

- ROSCon 2025: [Agnocast talk (video)](https://vimeo.com/1136159023)
- ROSCon JP 2025: [CIE talk (video, Japanese)](https://vimeo.com/1122709186) · [English summary (TIER IV blog)](https://medium.com/tier-iv-tech-blog/callbackisolatedexecutor-a-novel-executor-that-eliminates-nested-scheduling-in-scheduling-theory-400b0131ed75)

### Related repositories

| Repo | Why it matters |
|------|----------------|
| [autowarefoundation/agnocast](https://github.com/autowarefoundation/agnocast) | Canonical upstream of this codebase |
| [sykwer/agnocast](https://github.com/sykwer/agnocast) | Original research prototype from the papers |
| [callback_isolated_executor](https://github.com/autowarefoundation/callback_isolated_executor) | CIE design Agnocast integrates |
| Linux man pages: [`shm_overview(7)`](https://man7.org/linux/man-pages/man7/shm_overview.7.html), [`mq_overview(7)`](https://man7.org/linux/man-pages/man7/mq_overview.7.html) | POSIX primitives Agnocast builds on |

### Background ROS 2 knowledge that helps

- `rclcpp` executors and callback groups
- Loaned messages / zero-copy in RMW (and why fixed-size limits exist)
- QoS (depth, reliability, durability / transient local)
- `LD_PRELOAD` and symbol interposition

---

## 12. Runnable Samples and Tests

### Build and load (developer machine)

```bash
bash scripts/dev/setup.bash
bash scripts/dev/build_all.bash
cd agnocast_kmod && sudo insmod agnocast.ko && cd ..
# Confirm heaphook is installed:
ls install/agnocastlib/lib | grep libagnocast_heaphook
```

Script map: [`scripts/README.md`](../scripts/README.md).

### Samples to study

| Goal | Source | Launch helper |
|------|--------|---------------|
| Stage 1 pub/sub | `minimal_publisher.cpp`, `minimal_subscriber.cpp` | `scripts/sample_application/run_talker.bash` / `run_listener.bash` |
| Stage 2 (no rclcpp Node) | `no_rclcpp_*.cpp` | `run_no_rclcpp_*.bash` |
| CIE | `cie_tutorial_node.cpp`, `cie_publisher.cpp` | `run_cie_talker.bash` / `run_cie_listener.bash` |
| Take / poll API | `no_rclcpp_take_subscriber.cpp` | `run_no_rclcpp_take_listener.bash` |
| Services | `minimal_client.cpp`, `minimal_server.cpp` | `run_client.bash` / `run_server.bash` |

Always ensure `LD_PRELOAD` includes `libagnocast_heaphook.so` (launch files under `agnocast_sample_application` already do this).

### Tests that teach behavior

| Script | What it exercises |
|--------|-------------------|
| `scripts/test/e2e_test_1to1.bash` | 1:1 pub/sub across Agnocast/ROS2, QoS, take-sub, launch order |
| `scripts/test/e2e_test_2to2.bash` | 2:2 layouts and bridge modes |
| `scripts/test/test_and_create_report.bash` | Unit tests + coverage for `agnocastlib` |
| `scripts/test/run_kunit.bash` | Kernel module unit tests (custom kernel required) |

---

## Quick “where do I look?” Index

| Question | Start here |
|----------|------------|
| How is a message allocated in SHM? | `agnocast_heaphook/src/lib.rs`, `docs/shared_memory.md` |
| What does publish do in the kernel? | `AGNOCAST_PUBLISH_MSG_CMD` path in `agnocast_ioctl.c` |
| How does a subscriber wake up? | `docs/message_queue.md`, `agnocast_callback_info.cpp` |
| How are refs released? | `agnocast_smart_pointer.hpp`, `AGNOCAST_RELEASE_SUB_REF_CMD` |
| How do I talk to plain ROS 2 nodes? | `docs/agnocast_ros2_bridge.md` |
| How do I avoid nested scheduling for RT? | CIE docs + `agnocast_cie_thread_configurator` |
| Why won’t my node start? | `LD_PRELOAD`, kmod loaded?, version mismatch (`dmesg`) |
| Leftover `/dev/shm/agnocast@*`? | README Troubleshooting; unlink daemon may have been killed |

---

## Keeping this guide accurate

Agnocast evolves quickly (ioctl ABI, bridge modes, Stage 2 node APIs). Prefer the **source and the focused docs linked above** when this overview and an implementation disagree. If you find a lasting drift, update this file in the same PR as the behavioral change.
