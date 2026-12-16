---
hide:
  - navigation
---

# kiichigo motion

<div class="kf-hero" markdown>
<div markdown>
<p class="kf-lead">Setpoint-streaming stepper motion control for the Raspberry Pi Pico (RP2040 / RP2350), built for robots.</p>

The host computer (a PC, a Raspberry Pi, a ROS node) plans the motion and **streams absolute joint
positions at a fixed rate**. The Pico turns that stream into smooth, synchronised step pulses, and
handles everything that must be real-time or safe on its own: step timing, velocity and
acceleration limits, limit switches, homing, soft limits, and stopping if the host goes quiet.

[Get started](getting-started/index.md){ .md-button .md-button--primary }
[Learn the concepts](concepts/index.md){ .md-button }
</div>
<video autoplay loop muted playsinline src="assets/video/motion.mp4" aria-label="The kiichigo test rig moving a carriage"></video>
</div>

## See it move

<div class="kf-demo" markdown>
<iframe src="https://www.youtube-nocookie.com/embed/JAJsgOjdFUc" title="kiichigo motion driving a three-axis gantry" loading="lazy" allow="accelerometer; encrypted-media; gyroscope; picture-in-picture; web-share" referrerpolicy="strict-origin-when-cross-origin" allowfullscreen></iframe>
<div markdown>
A three-axis gantry running kiichigo motion on the kiichigo motherboard: a Raspberry Pi Pico 2 W
and three TB67S128FTG drivers at 1/16 microstepping. The host streams the trajectory; the Pico
turns it into synchronised step pulses for every axis.

[Watch on YouTube](https://youtube.com/shorts/JAJsgOjdFUc) ·
[Board reference](hardware/kiichigo_board.md)
</div>
</div>

## What's in the repository

| Part | Path | What it is |
|---|---|---|
| **kiichigo_motion** | `lib/kiichigo_motion/` | The generic C++ library. Drop it into any Pico SDK project. |
| **kiichigo firmware** | `firmware/` | The library configured for the kiichigo board: 3 × TB67S128FTG drivers, limit switches on an MCP23S17. |
| **Python host package** | `host/python/` | `kiichigo.Controller`: connect, home, move, stream trajectories. |
| **Tests and simulator** | `tests/` | Native unit tests, and a real-time simulator to run host code with no hardware. |

## How it works

```mermaid
flowchart LR
    H["Host<br/>planner, IK, teleop<br/>kiichigo.Controller"]
    subgraph PICO["Raspberry Pi Pico"]
        direction LR
        C0["Core 0<br/>HostLink<br/>decode, queue, report"]
        C1["Core 1<br/>servo loop, 1 kHz<br/>step generator, 40 kHz"]
        C0 -- "setpoints, commands" --> C1
        C1 -- "status, events" --> C0
    end
    D["Drivers<br/>STEP / DIR"]
    M["Motors and<br/>limit switches"]
    H -- "positions every 10 ms<br/>(USB, binary frames)" --> C0
    C0 -- "STATUS 50 Hz,<br/>ACKs, EVENTs" --> H
    C1 --> D --> M
    M -. "switch states" .-> C1
```

- **Core 1 runs only motion.** A 25 µs timer interrupt generates step pulses; a 1 ms servo loop
  executes commands, polls switches, interpolates the stream and enforces limits. Nothing on
  core 0 can delay a step or a switch check.
- **Core 0 runs the host link.** It decodes frames, queues setpoints and commands, and reports
  status every 20 ms.
- **One step generator drives every joint from the same clock**, so joints stay synchronised by
  construction.

## Where to go next

<div class="grid cards" markdown>

-   **Getting started**

    ---

    Build and flash the firmware, install the Python package, run your first move, or try it all in the simulator.

    [Quick start](getting-started/index.md)

-   **Concepts**

    ---

    How stepper motors, drivers, microstepping and motion control work, and how kiichigo applies them.

    [Read the concepts](concepts/index.md)

-   **Guides and reference**

    ---

    The Python API, using the library in your own firmware, tuning, configuration fields and the wire protocol.

    [Python host](guides/python-host.md) · [Configuration](reference/configuration.md)

-   **Maintaining the code**

    ---

    A walkthrough of every part of the code with diagrams, a cookbook for common changes, and the invariants to keep.

    [Architecture](ARCHITECTURE.md)

</div>

## Projects using kiichigo motion

| Project | What it does with kiichigo motion |
|---|---|
| [HORTIS](https://github.com/Horticultural-Observation-and-Robotics/hortis_interface) | Greenhouse monitoring platform; its `motion` plugin drives a plant-scanning gantry through the Python `Controller`. |

Using kiichigo motion in your own project? Open a pull request to add it here.
