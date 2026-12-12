# ASVLite

## Introduction
ASVLite is a simulator that provides a computationally efficient model of ocean waves and dynamics of marine surface vehicles in waves. The simulator is ideal for applications requiring high run-time performance, such as simulation of a swarm of autonomous marine vehicles or developing optimal vehicle control strategies using reinforcement learning techniques. ASVLite also has a low computational overhead making it ideal for on-board simulation for applications such as online learning for adaptation to changes in the environment. When simulating a swarm of ASVs, ASVLite takes advantage of multiple CPU cores, when available, by multi-threading the computation for each ASV on parallel threads. ASVLite has been implemented with a clear and simple programming interface written in the C programming language, making it easy to integrate with any existing or future software. Refer to the section [Using ASVLite as a software library](#using-asvlite-as-a-software-library) for details of the programming interface.

If you are using this simulator for your research, then please cite: [ASVLite: a high-performance simulator for autonomous surface vehicles](https://ieeexplore.ieee.org/abstract/document/9561815).

The image below show visualisation of the ocean surface and three ASVs simulated by ASVLite.

![visualisation](./simulator.png)

## Build instruction
``` 
git clone --recurse-submodules https://github.com/resilient-swarms/ASVLite.git
cd ASVLite
mkdir build
cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make 
```

## Running the simulator

The simulator requires the following values as command-line arguments:
1. input file, 
2. output file,
3. significant wave height of the sea state to simulate, 
4. predominant wave direction of the wave,
5. random seed number.

Example for simulating vehicle dynamics in a sea with a significant wave height of 1.2 m, wave heading of 20<sup>o</sup>North and with a random number seed of 3:
```
ASVLite input_file out_file 1.2 20.0 3
```

The `input_file` uses `toml` syntax and should provide the inputs required for the simulation. Given below is an example of an input file. 
```
# Physical specification of the vehicle. 

[[asv]]
id = "asv0"
L_wl = 0.3 # m
B_wl = 0.3 # m
D = 0.3  # m
T = 0.1 # m
displacement = 0.007 # m3
max_speed = 2.0 # m/s
cog = [0.15, 0.0, -0.2] # [x(m), y(m), z(m)]
radius_of_gyration = [0.08, 0.08, 0.106] # [r_roll(m), r_pitch(m), r_yaw(m)]
thrusters = [[0.065, -0.085, -0.0485], 
			 [0.235, -0.085, -0.0485], 
			 [0.235, 0.085, -0.0485], 
			 [0.065, 0.085, -0.0485]] # [[x(m), y(m), z(m)]]
asv_position = [5.0, 0.0] # [X(m), Y(m)]
asv_attitude = [0.0, 0.0, 0.0] #[heel(deg), trim(deg), heading(deg)]
waypoints = [[5.0, 20.0]] # [[X(m), Y(m)]]

# For simulating multiple vehicle, define multiple tables of [[asv]]
# A second ASV
[[asv]]
id = "asv1"
L_wl = 0.3 # m
B_wl = 0.3 # m
D = 0.3  # m
T = 0.1 # m
displacement = 0.007 # m3
max_speed = 2.0 # m/s
cog = [0.15, 0.0, -0.2] # [x(m), y(m), z(m)]
radius_of_gyration = [0.08, 0.08, 0.106] # [r_roll(m), r_pitch(m), r_yaw(m)]
thrusters = [[0.065, -0.085, -0.0485], 
			 [0.235, -0.085, -0.0485], 
			 [0.235, 0.085, -0.0485], 
			 [0.065, 0.085, -0.0485]] # [[x(m), y(m), z(m)]]
asv_position = [10.0, 0.0] # [X(m), Y(m)]
asv_attitude = [0.0, 0.0, 0.0] #[heel(deg), trim(deg), heading(deg)]
waypoints = [[10.0, 20.0]] # [[X(m), Y(m)]]

# A third ASV
[[asv]]
id = "asv2"
L_wl = 0.3 # m
B_wl = 0.3 # m
D = 0.3  # m
T = 0.1 # m
displacement = 0.007 # m3
max_speed = 2.0 # m/s
cog = [0.15, 0.0, -0.2] # [x(m), y(m), z(m)]
radius_of_gyration = [0.08, 0.08, 0.106] # [r_roll(m), r_pitch(m), r_yaw(m)]
thrusters = [[0.065, -0.085, -0.0485], 
			 [0.235, -0.085, -0.0485], 
			 [0.235, 0.085, -0.0485], 
			 [0.065, 0.085, -0.0485]] # [[x(m), y(m), z(m)]]
asv_position = [15.0, 0.0] # [X(m), Y(m)]
asv_attitude = [0.0, 0.0, 0.0] #[heel(deg), trim(deg), heading(deg)]
waypoints = [[15.0, 20.0]] # [[X(m), Y(m)]]

[clock]
time_step_size = 40 # milli-sec

[visualisation]
sea_surface_edge_length = 20.0 #m
sea_surface_position = [1000.0, 1000.0] # Position of the bottom-left corner of the simulated surface.
count_mesh_cells_along_edge = 20 # Number of mesh cells along one edge of the sea surface. A larger number means a finer sea surface mesh.
```

## Local OpenGL Visualizer

| Moderate sea (Hs = 2 m) | High sea state (Hs = 5 m) | Close-up view |
|:-:|:-:|:-:|
| ![default view](vis_local/screenshot_default.png) | ![high sea state](vis_local/screenshot_highsea.png) | ![close-up](vis_local/screenshot_closeup.png) |



`vis_local/` is a real-time 3D visualizer for 1–4 ASVs on a physically simulated irregular sea surface. It uses Dear ImGui + ImPlot for the UI and OpenGL 3.3 for rendering, and runs on Linux (or Windows via WSLg).

### Features

- **Physical sea surface** — Bretschneider wave spectrum rendered on a camera-aligned mesh that fills the viewport at all camera angles. Adjustable significant wave height (Hs), mean wave direction, random seed, and number of component waves (9 / 15 / 31).
- **Configurable ASV fleet** — 1–4 ASVs selectable via the GUI, each with an adjustable initial (x, y) position. Each ASV floats freely under wave forces with no thrust applied. Currently supports the Smarty platform hull (diameter 0.32 m, height 0.21 m, draught 0.11 m). ASVs are colour-coded orange → blue → green → yellow; hull discs and white masts are rendered distinctly so vehicles are easy to spot at any camera angle.
- **Rendering controls** — live sliders for mesh density (32–256, triggers GPU rebuild), procedural ripple detail, sun glint sharpness, and whitecap amount. Whitecaps scale automatically with Hs so they remain realistic across all sea states.
- **Orbit camera** — left-drag to orbit, right-drag to pan, scroll to zoom (5–400 m); compass rose and wave-direction indicator in the corner. The wave mesh depth scales automatically with camera distance so the ocean always fills the viewport at any elevation angle.
- **Trajectory panel** — 2D top-down plot of all active ASV paths with matching colours, auto-zoomed to keep all vehicles visible, and a live simulation clock (`T MM:SS.s`).
- **Simulation controls** — Pause/Restart, speed multiplier (1–200×), and z-exaggeration slider.

### Dependencies

| Library | Purpose |
|---------|---------|
| GLFW 3 | Window & input |
| GLEW | OpenGL extension loading |
| GLM | Math |
| Dear ImGui | UI panels |
| ImPlot | Trajectory plot |

### Building

```bash
cd vis_local
bash build.sh          # output: vis_local/asvlite_local
```

The script compiles `main.cpp` together with the ImGui and ImPlot sources in `~/third_party/`. Edit `build.sh` to adjust those paths.

### Running

```bash
DISPLAY=:0 ./asvlite_local
```

On WSL2 with WSLg the window appears on the Windows desktop automatically.

**Headless screenshot mode** — render N frames then save a PPM and exit (useful for CI or scripted image capture):

```bash
DISPLAY=:0 ./asvlite_local --frames 600 --screenshot out.ppm \
    --hs 5.0 --el 15 --az -40 --dist 200
```

Flags: `--hs <m>` significant wave height · `--el <deg>` camera elevation · `--az <deg>` camera azimuth · `--dist <m>` camera distance · `--speed <N>` simulation speed multiplier.

### Configuring ASVs

The **Initial Conditions** panel in the GUI controls:

| Control | Description |
|---|---|
| ASV type | Hull preset — currently "Smarty" (diameter 0.32 m, height 0.21 m, draught 0.11 m) |
| Num ASVs | Number of vehicles, 1–4; changing this auto-restarts the simulation |
| ASV N pos (m) | Initial (x, y) position for each ASV in world coordinates; drag or click to type |

Position changes take effect when you press **Restart**. Sea-state parameters (Hs, wave direction, seed, component count) auto-restart the simulation immediately when changed.

The TOML configuration file described in [Running the simulator](#running-the-simulator) is for the legacy C command-line simulator only and is not used by this visualizer.

## Using ASVLite as a software library

For details of the programming interface provided by ASVLite, refer to the Doxygen generated documentation `doc/html/index.html`.
