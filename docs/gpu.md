# GPU execution

What runs on the GPU, what it needs, and how fast it is.

## GPU execution

The window header displays CUDA or CPU. Both `make demo` and `lunasim run` default to CUDA. They stop with an error if CUDA cannot start, except on macOS, which has no CUDA and always runs on the CPU. Use `make cpu` or `lunasim run runs/cpu_sample --cpu` for explicit CPU execution.

The GPU handles track load and soil displacement, cutting, paired slope exchanges, LiDAR ray tracing, RGB and depth generation, material shading and shadow rays. The CPU handles lift and belt motion, soil falling from the hopper (a small GPU takes twice as long for it), motion integration, obstacles, chassis attitude, mesh generation and acceleration tree construction, LiDAR timing/noise and filtering, transfer to and from GPU memory, Tk controls and file output. Device memory for the mesh hierarchy is reused across frames, and only the rocks that moved are sent again. Soil transfers use a local window. The CPU and CUDA paths differ in avalanche update order and texture/noise details. They do not promise identical images or trajectories. Both colour surfaces with the same code, `lunasim/native/surface.h`, and the arena cameras' pictures from both agree to within 0.3 of 255 brightness levels on average.

The share of the ceiling each cell of the bed sees is worked out on the GPU. The surface finish is updated on the CPU, and only its changed rows are sent. The live view reads back the picture and the depth, not the class and object labels that recordings need.

The native CUDA driver and NVRTC runtime compiler are required. The loader finds NVRTC in the current Python environment. Inside a LANCE workspace it also checks `<workspace>/.venv-rocks`. Otherwise install `nvidia-cuda-nvrtc` in the current Python environment or set `LUNASIM_NVRTC` to the shared library. The driver must support the NVRTC's CUDA version: NVRTC 13 needs driver 580 or newer, NVRTC 12 driver 525 or newer. On start LunaSIM prints the GPU, its compute capability and both versions; `lunasim doctor` checks the whole setup (packages, `trace.so`, Tk, CUDA, ROS, CAD) and says how to fix what is missing. NVRTC compiles machine code (a cubin) for the installed GPU (tested on compute capability 7.5, 8.6 and 8.9), which loads on any driver of the same CUDA major version: NVRTC 13.5 runs on a 13.2 driver. PTX is the fallback for a GPU newer than the NVRTC. The first launch includes compilation. `make gpu-test` compares a clean frame to CPU geometry, times a dig cycle, checks that a seeded drive repeats on CUDA and runs the unit tests in `tests/sim/test_sim.py` and `tests/viewer/test_navigation.py` with CUDA enabled. `make test` runs the CPU checks. A standalone relaxation unit test uses the CPU helper in either mode. The dig-cycle test exercises the GPU slope solver. Without a usable GPU, `make gpu-test` prints the reason and passes, so `make check` works on any machine; set `LUNASIM_REQUIRE_GPU=1` where a skip should fail.

On the RTX 2000 Ada laptop, the 22 s benchmark gave median step times of 2.6 ms for soil, 4.4 ms for LiDAR and 30.5 ms for 640 × 360 camera capture. These are individual timings. A short hidden-window test with the CAD overhead view and front camera active reported about 16 FPS. The more expensive rock inspector and machine power settings can change frame rates.

## CPU execution

Without CUDA the native library (`trace.cpp`) traces every ray on the CPU, on half the cores, so the robot's stack or anything else running alongside keeps the rest (`LUNASIM_THREADS` sets another count). Shadow rays stop at the first thing in the way. The height grid keeps the highest corner of each 8 × 8 block of cells, and a ray clearly above a block steps through it without reading its cells. The camera's contact shading is kept between frames and recomputed only near cells that changed. None of this changes an image, a depth or a LiDAR return. When frames run slow the live window cuts detail from the moving view ([driving](driving.md#looking-around)).

## How fast it runs

`lunasim bench` simulates one 30 s match cycle without a window or ROS: drive,
turn, dig, back out, dump. It runs what `lunasim bridge` runs, with every tick's
LiDAR sweep, IMU and motor feedback, and prints the time of each part and the
real-time factor. Above 1, the machine keeps up with a robot. `--camera` adds
the front camera, ten times a second.

Two things cost more than the cycle: a full hopper falling to the ground
(`--case dump`, 45 kg) and pushing a rock (`--case rock`). Real-time factors on
2026-12-24, over the whole run and in its slowest second:

| Machine | Cycle | Full dump | Rock |
| --- | --- | --- | --- |
| Desktop, Ryzen 5 5600X without its GPU, 6 threads | 2.8, 2.1 | 1.4, 1.1 | 2.9, 2.7 |
| The same desktop, RTX 3070 (CUDA) | 2.7, 1.9 | 1.3, 1.1 | 2.8, 2.5 |
| Mac mini M2, 4 threads | 3.9, 3.1 | 1.7, 1.4 | 3.8, 3.4 |
| Precision 5540 laptop, i7-9850H, 6 threads | 2.2, 1.8 | 1.2, 1.0 | 2.3, 2.0 |
| The same laptop, Quadro T1000 (CUDA) | 2.2, 1.8 | 1.2, 1.0 | 2.1, 1.9 |
| The same laptop, on 2 threads | 2.1, 1.5 | 0.8, 0.7 | |

**A 15-minute match:** `lunasim bench --cpu --cycles 30` took 370 s on the desktop's CPU on 2026-12-26,
2.4× real time, and 1.4× in its slowest second, with other work running beside it. The physics took
67% of that, the LiDAR 19%, IMU and motors 13%. Within them the largest are tracing the LiDAR's rays
(9%), looking for touched rocks (7%), settling soil (4%) and the chassis' own step (3%). No single
part is worth much more work.

So only a full dump on two threads falls behind, for the few seconds it takes.
Before the work on this in December 2026 the cycle ran at 1.1 on the desktop's
CPU and at 0.9 on the laptop's, and a dump at 0.4 on the laptop's.

**Since the soil model of 31 December 2026** the physics takes 15 to 33% longer. On the desktop, with other
work running beside it, the version before and this one reach, over the whole run and in the slowest second:

| Desktop | Cycle | Full dump | Rock |
| --- | --- | --- | --- |
| CPU, before | 2.6, 1.9 | 1.3, 1.1 | 2.7, 2.5 |
| CPU, now | 2.1, 1.4 | 1.1, 1.0 | 2.3, 2.3 |
| CUDA, before | 2.6, 1.9 | | |
| CUDA, now | 2.3, 1.6 | | |

The other machines were not timed again. By the same share the laptop falls just behind in the slowest second of a
full dump.

With LANCE's whole stack on that laptop's CPU (`luna_full:=lance2_ksc_cpu`),
autonomy found its place, drove to the mining zone, dug 26 kg and set off again
in 100 s, at 1.00× throughout. LunaSIM took one core and 0.5 GB, perception two
and a half cores. With all of it held to two of the six cores the same run went
at 0.85×: there perception, not LunaSIM, needs the most.

Starting takes 4 s on the M2, 6 s on the desktop and 7 s on the laptop, and
0.7 GB of memory for a moment (1.2 GB on macOS).

**The camera is the expensive sensor.** A picture traces four rays a pixel:

| Machine | 640 × 360 | 320 × 180 |
| --- | --- | --- |
| Mac mini M2 | 129 ms | 38 ms |
| Laptop, 6 threads | 194 ms | 44 ms |
| Laptop, Quadro T1000 | 47 ms | |

So without a GPU use `lunasim bridge --camera 5 --camera-size 320 180`, which
leaves the laptop time to spare. Ten full pictures a second don't fit: the bench
ran at 0.4 there and at 0.7 on the M2.

**If a machine can't keep up,** let the simulator set the pace instead of
dropping scans: `--mode lockstep` ([pacing](ros-bridge.md#pacing)).

## Changing the code without changing the result

On the CPU the same seed and code always leave the same bed, robot and LiDAR
returns, whatever the number of threads. `lunasim bench --cpu --digest` prints a
hash of all of them: compare it before and after a change that should only make
LunaSIM faster. Compilers and maths libraries differ between platforms, so
compare on one machine. The Linux machines above agree with each other; the Mac
has its own.

Much of the speed comes from skipping work that can't matter: soil at rest, cells
out of the robot's reach, boxes no ray can meet. `tests/speedups/test_speedups.py` checks
each short cut against the plain way.

## The live window

It draws what is left of each frame's time after the physics, and cuts its size
and detail to keep time running at 1× ([driving](driving.md#resolution-and-detail)).
In a 1474 × 874 view, while digging, the laptop drew 15 to 17 pictures a second at
590 to 650 pixels wide on the T1000, and 7 to 11 at 300 pixels wide without it.
