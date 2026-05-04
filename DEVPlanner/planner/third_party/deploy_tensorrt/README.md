# TensorRT Deployment (C++)

This folder contains a C++ TensorRT deployment pipeline for devdiffusion.

## Features

- Input: start point, goal point, history trajectory.
- Output: generated trajectory points (txt file).
- TensorRT engine build/load from ONNX model.
- DDPM sampling loop implemented in C++ with CFG and external gradient-guided mean shift.
- Auto-resolve `model.horizon/traj_dim/cond_dim` from ONNX input shapes.
- Optional auto-load `stats.pos_mean/pos_std` from ONNX metadata.
- Optional auto-load `diffusion.timesteps/cosine_s` from ONNX metadata.
- Library-style API via `TrajectoryPlanner` (initialize once, infer many times).
- Gradient guidance callback is queried at each denoising step.

## Export ONNX From Checkpoint

```bash
python -m devdiffusion.scripts.export_onnx \
  --checkpoint devdiffusion/checkpoints/best.pt \
  --onnx-output devdiffusion/deploy_tensorrt/models/temporal_denoiser.onnx
```

The exporter writes metadata keys for deployment auto-loading:

- `devdiffusion.stats.pos_mean`
- `devdiffusion.stats.pos_std`
- `devdiffusion.model.horizon`
- `devdiffusion.model.traj_dim`
- `devdiffusion.model.cond_dim`
- `devdiffusion.diffusion.timesteps`
- `devdiffusion.diffusion.cosine_s`

## Folder Layout

- `configs/trt_infer.cfg`: single deployment config file.
- `configs/history_example.txt`: history trajectory example.
- `include/deploy_trt`: C++ headers.
- `src`: C++ sources.
- `models`: ONNX/engine files.
- `output`: inference outputs.

Key API files:

- `include/deploy_trt/trajectory_planner.hpp`: public planner class for external modules.
- `src/trajectory_planner.cpp`: planner implementation.

## Build

```bash
cd devdiffusion/deploy_tensorrt
mkdir -p build && cd build
cmake .. -DTENSORRT_ROOT=/path/to/TensorRT
cmake --build . -j
```

## Run

```bash
./devdiffusion_trt_sample --config ../configs/trt_infer.cfg
```

Output trajectory file path is controlled by `paths.output_path` in the config.

This CLI path is intended for file-driven testing and regression checks.

## Library API (Recommended For Integration)

Use `TrajectoryPlanner` to integrate inference into other C++ modules.

Minimal flow:

1. Build planner from config.
2. Call `Initialize()` once.
3. Call `Infer(...)` with start/goal/history and a gradient callback.

Example:

```cpp
#include "deploy_trt/trajectory_planner.hpp"

using namespace devdiffusion::trt;

TrajectoryPlanner planner =
  TrajectoryPlanner::CreateFromConfigFile("devdiffusion/deploy_tensorrt/configs/trt_infer.cfg");
planner.Initialize();

Vec3 start{0.0f, 0.0f, 0.0f};
Vec3 goal{10.0f, 0.0f, 2.0f};
Vec3Sequence history_world;  // optional

PlannerResult result = planner.Infer(
  start,
  goal,
  history_world,
  [](const PlannerRequest& request,
     int timestep,
     int horizon,
     const Vec3Sequence& x_t_world,
     GradientSpace gradient_space) -> Vec3Sequence {
    (void)request;
    (void)timestep;
    (void)horizon;
    (void)x_t_world;
    (void)gradient_space;
    return Vec3Sequence{};  // empty => zero gradient for this step
  });

planner.SaveTrajectoryToFile("devdiffusion/deploy_tensorrt/output/trajectory_points.txt", result.trajectory_world);
```

If the gradient callback is `nullptr`, the planner uses zero gradient at every denoising step.

## Notes

- If `model.auto_from_onnx=true`, C++ resolves model dims from ONNX directly.
- If `stats.auto_from_onnx_metadata=true`, C++ attempts to read stats from ONNX metadata and falls back to config on failure.
- If `diffusion.auto_from_onnx_metadata=true`, C++ attempts to read `diffusion.timesteps/cosine_s` from ONNX metadata and falls back to config on failure.
- All relative file paths in `trt_infer.cfg` are resolved relative to the config file location.
- ONNX input tensors should correspond to `(x, t, cond)` and output to predicted epsilon.
- Gradient guidance is provided through callback-style API in `TrajectoryPlanner::Infer`.
- If no gradient callback is provided (`nullptr`), each denoising step uses zero gradient.
- `input.history_path` supports `.txt/.csv/.dat/.npy`.
- `RunConfiguredTestCase()` keeps file-driven testing behavior and currently runs with zero gradient callback.
