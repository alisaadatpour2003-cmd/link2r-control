# CUDA and MATLAB shared-memory experiment

The recovered Visual Studio project pairs a C++/CUDA kernel experiment with a MATLAB reader for per-thread records in a memory-mapped log. The MATLAB reader polls the log using a timer. This is a separate experiment alongside the two-buffer MATLAB/C++ example in [ipc](../../ipc).

The project refers to Eigen, the Visual Studio CUDA integration and a missing IPC module at `ipc/ipc.h` and `ipc/ipc.cu`. The source snapshot retains its original build layout and was not built or benchmarked. [The MATLAB tracking simulation](../../simulation/run_simulation.m) is the entry point for the LINK2R controller.
