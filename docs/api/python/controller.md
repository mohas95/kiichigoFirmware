# Controller

`kiichigo.Controller` is the high-level client: connect, enable, home, move and stream.
It is the class most host code needs. A tour with examples is in the
[Python host guide](../../guides/python-host.md).

```python
from kiichigo import Controller, CommandError, AlarmError
```

::: kiichigo.Controller
    options:
      heading_level: 2
      members_order: source
      show_root_full_path: false

## Errors

::: kiichigo.KiichigoError
    options:
      heading_level: 3

::: kiichigo.CommandError
    options:
      heading_level: 3

::: kiichigo.AlarmError
    options:
      heading_level: 3
