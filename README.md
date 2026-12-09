# LINK2R Robot Control

A two-link robot control project built around a nonlinear double-pendulum
simulation and a state-dependent discrete linear-quadratic-integral (LQI)
controller. The model includes link inertia, gravity, Coriolis and viscous
friction terms, plus speed-dependent torque saturation. The simulator scores
tracking using the average squared state error.

## Simulation

[run_simulation.m](simulation/run_simulation.m) takes four controller weights
for position, velocity, integrated error and control effort. [LHS_Sim.m](simulation/LHS_Sim.m)
fits a Gaussian-process surrogate to Latin-hypercube samples. The sequential
experiment in [LHS_Sim1.m](simulation/LHS_Sim1.m) uses expected improvement
and multistart constrained optimization to select new samples.

Use MATLAB with Control System Toolbox, Statistics and Machine Learning
Toolbox, and Optimization Toolbox. Run the scripts from the simulation
directory. Each valid candidate evaluates a long simulation using a 1 ms step,
so the full optimization takes substantial time.

For a single simulation, run this from the MATLAB editor or Command Window with the current folder set to `simulation`:

~~~matlab
trackingCost = run_simulation([0.5, 0.5, 3, 0.3])
~~~

The returned scalar is the mean squared state-tracking error over the simulation. The sequential tuning script evaluates candidate weights and reports the lowest observed cost.

## Companion experiments

- [MATLAB/C++ shared memory](ipc) uses two memory-mapped ring buffers with
  records of the form [tag, value, timestamp]. The Windows C++ project expects
  Eigen 3.4.0 in an eigen-3.4.0 directory next to the Visual Studio solution.
  Initialize the maps with the MATLAB script before launching the C++ program.
- [CUDA/MATLAB logging experiment](experiments/cuda-ipc) preserves a GPU workspace and a memory-mapped log reader from the Robot_Control backup.
- [Windows timing](experiments/windows-timing) measures periodic-loop jitter
  with the performance counter, thread affinity and thread priority.
- [AX-12 serial prototype](experiments/ax12-serial) demonstrates the motor's
  ping, position, speed, torque and load register transactions.
- [Embedded scaffold](experiments/embedded-scaffold) captures early peripheral
  integration with ADC/DMA, encoder and PWM. It requires the accompanying
  STM32-generated peripheral project and its FOC loop is an experimental stub.

The simulation, IPC and device experiments are presented at their checked-in
development stages. The import did not produce new optimization results or run
the hardware experiments.
