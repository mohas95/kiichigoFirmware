# Protocol module

`kiichigo.protocol` encodes and decodes the wire format, and defines the data classes and
enums that `Controller` returns (`Status`, `Info`, `Event`, `State`, ...). Use it directly
only to write your own client or tools; the format itself is described in the
[protocol reference](../../reference/protocol.md).

```python
from kiichigo import State, AlarmCode, Result, EventCode, Event, Status, Info
from kiichigo import protocol
```

::: kiichigo.protocol
    options:
      heading_level: 2
      members_order: source
      show_root_heading: false
      show_source: false
