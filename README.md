# PyRI Robotics

Optional PyRI packages for robots and tools: jogging, motion and the robotics blocks and functions. This repository is part of the PyRI Robotics Programming Environment: see [pyri-core](https://github.com/pyri-project/pyri-core) for the project and its [documentation](https://github.com/pyri-project/pyri-core#documentation).

| Folder | Package |
|---|---|
| [pyri-robotics](pyri-robotics) | Plugins and services for robots and tools: the jog and motion services, blocks and sandbox functions |
| [pyri-robotics-browser](pyri-robotics-browser) | The WebUI panels for robots (jogging), runs in the browser |

Each package is released on PyPI on its own. Install with:

```
python -m pip install pyri-robotics
pyri-webui-install
```

`pyri-webui-install` installs the matching `pyri-robotics-browser` for the WebUI.

Blocks and functions reference: [robot_blocks_functions.md](pyri-robotics/doc/robot_blocks_functions.md)
