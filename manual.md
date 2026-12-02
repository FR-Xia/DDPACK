# DDPACK user manual

Follow the [README](README.md) for installation and the
[validation guide](docs/VALIDATION.rst) for tests. The standard example suite
has nine cases. Three use the detailed SoftwareX configurations.

| Case | MATLAB entry point | C++ case ID | Main configuration |
| --- | --- | --- | --- |
| Pendulum braking | `example_waypoint_pddp_pendulum` | `pendulum` | From (pi/2, 0) to (pi, 0) in 8 s, damping 1 N m s/rad, 1599 intervals, zero initial torque, limit 10 N m |
| Vibration suppression | `example_free_time_pddp_vibration_regulation` | `vibration` | From (1.2, 0) to (0, 0), damping 0.10 per s, input limit 2, initial duration 40 s, bounds 15 and 55 s, 3136 intervals |
| 3D obstacle avoidance | `example_geometric_safety_pddp_3d_obstacle_avoidance` | `obstacle_3d` | Speed 1 m/s, from the origin to (5, 2, 1) m, sphere centered at (2.4, 1, 0.5) m with radius 0.50 m, 59 intervals, initial duration 6 s, bounds 5.5 and 7 s |

For example, from the repository root in MATLAB:

```matlab
addpath('matlab/tools');
setup_ddpack('IncludeExamples',true);
r = example_waypoint_pddp_pendulum('Visible',false);
```

For a native Release build, invoke the executable with a fresh output path.
Visual Studio places it under the Release subdirectory.

```sh
./build/ddpack_examples pendulum artifacts/braking
```

The MATLAB alias `example_c_pddp_pendulum` also runs the braking
configuration. The C++ case ID `pendulum` is unchanged. The native and MATLAB
oscillator examples share the exact starting control fixture. The oscillator
uses the full 3136-interval discretization. GPOPS-II and SNOPT are used for a
separate numerical comparison. The standard pendulum case runs independently.
See the [experiment protocol](experiments/README.rst) for paired reproduction.

The [Chinese PDF](DDPACK_Manual/DDPACK_Manual.pdf) and
[its LaTeX source](DDPACK_Manual/DDPACK_Manual.tex) document the original
v1.1.0 tag. Their interface guide still applies. Use the case settings above
and the current example source for the three revised experiments.
