# API reference

Complete reference for the two programming interfaces, generated from the source code on
every build: the **Python host package** from its docstrings, the **C++ library** from the
`///` comments in its headers. To change a page, edit the code it documents.

## Python host package (`kiichigo`)

| Page | Contents |
|---|---|
| [Controller](python/controller.md) | `Controller`: connect, enable, home, move, stream; the error classes |
| [Protocol module](python/protocol.md) | `Status`, `Info`, `Event`, the enums, frame encoding and decoding |

## C++ library (`kiichigo_motion`)

| Page | Headers | Contents |
|---|---|---|
| [MotionCore and HostLink](cpp/motion-core.md) | `core/MotionCore.h`, `core/HostLink.h` | The controller and the protocol endpoint |
| [Configuration and types](cpp/config.md) | `core/Config.h`, `core/Types.h` | `ControllerConfig`, `JointConfig`, `HomingConfig`; states, codes, `Status` |
| [Hardware interfaces](cpp/hal.md) | `hal/*.h` | `StepperDriver`, `DigitalInput`, `ByteStream` |
| [Pico platform layer](cpp/pico.md) | `pico/*.h` | Runtime, drivers, switch inputs, MCP23S17, USB transport |
| [Protocol, framing and utilities](cpp/protocol.md) | `core/Protocol.h`, `core/Framing.h`, `core/SpscQueue.h`, `core/Platform.h` | Message ids, frame codec, lock-free queue, `KIICHIGO_HOT` |

Everything is in namespace `kiichigo`; the Pico layer is in `kiichigo::pico`.

## Where each part runs

```mermaid
flowchart LR
    PY["Python: Controller"] -- "USB frames" --> BS["ByteStream<br/>(UsbCdcStream)"]
    subgraph PICO["Pico"]
        BS --> HL["HostLink<br/>core 0"]
        HL -- "push_setpoint / push_command" --> MC["MotionCore<br/>core 1"]
        MC -- "pop_event / read_status" --> HL
        MC --> SD["StepperDriver<br/>(TB67S128FTG, StepDirDriver)"]
        DI["DigitalInput<br/>(GpioInput, Mcp23s17Input)"] --> MC
    end
```

How these pieces work internally is in the [Architecture guide](../ARCHITECTURE.md).
