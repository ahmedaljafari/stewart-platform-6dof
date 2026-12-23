# 6-DOF Stewart platform

A concept for a Stewart platform (hexapod): six electric linear actuators move one platform along X, Y and Z, and in roll, pitch and yaw. The repository has the 3D model, the inverse kinematics in Python, a short lesson and a video.

![Render of the platform tilted in roll, with the stroke of each actuator](media/roll.png)

[Watch the video](media/stewart-platform.mp4) (44 s, no sound)

> **Design concept only.** It has not been built or physically tested. The bolts, brakes, lifting points and safety circuit have not been verified, and there are crush hazards inside the enclosure. A qualified engineer must review the design before anyone builds or powers it.

## What's here

| Path | Contents |
|---|---|
| `stewart.py` | Inverse kinematics, with stroke and travel checks |
| `test_stewart.py` | Tests, including values from the 3D model's solver |
| `cad/partdown/` | Model source, from Claude 3D Builds. Some labels and the build guide are in Romanian |
| `cad/stl/` | One STL per distinct body, in millimetres, each in its own coordinate system |
| `docs/` | Lesson as a [PDF](docs/stewart-platform-lesson.pdf) and as an interactive HTML page to download and open |

## Run it

```
pip install -r requirements.txt
python stewart.py --z 12 --roll 3 --pitch -4
python -m unittest
```

## How it works

The length of each leg is `L = |p + R·a − b|`, where `b` is the lower joint, `a` is the upper joint measured from the platform's centre, `p` is the platform position and `R = Rz·Ry·Rx` is its rotation.

| Movement | Range, one axis at a time |
|---|---|
| X, Y | ±80 mm |
| Z | ±58 mm |
| Roll, pitch, yaw | ±12° |

Combined movements share the travel: the fractions used on all six axes must add up to 1 or less.

## Limits

`stewart.py` checks stroke and shared travel. It does not check collisions, joint angles or singularities, and it is not control software for a real machine.

## Credits

Created with [Claude 3D Builds](https://claude.ai), including the model, code, lesson and video.
