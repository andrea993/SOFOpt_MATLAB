# SOFOpt_MATLAB

## Table of contents

- [SOFOpt\_MATLAB](#sofopt_matlab)
  - [Table of contents](#table-of-contents)
  - [A MATLAB and GNU Octave interface for SOFOpt](#a-matlab-and-gnu-octave-interface-for-sofopt)
  - [Usage](#usage)
    - [`SOFOpt`](#sofopt)
      - [Syntax](#syntax)
      - [Basic usage](#basic-usage)
      - [Fixed gain constraints](#fixed-gain-constraints)
      - [Optimization options](#optimization-options)
      - [Fixed gain constraints and options](#fixed-gain-constraints-and-options)
      - [Output structure](#output-structure)
    - [`SOFOptimoptions`](#sofoptimoptions)
      - [Syntax](#syntax-1)
      - [Default options](#default-options)
      - [Option fields](#option-fields)
      - [Practical notes](#practical-notes)
  - [Interface](#interface)
  - [Examples and benchmark](#examples-and-benchmark)
    - [Available examples](#available-examples)
    - [Benchmark results](#benchmark-results)
    - [AC1 comparison with HIFOO](#ac1-comparison-with-hifoo)
    - [COMPleib-like TG1](#compleib-like-tg1)
    - [RoomTemperature](#roomtemperature)
    - [SpringDampers\_x25](#springdampers_x25)
    - [Notes](#notes)
  - [Releases and prebuilt binaries](#releases-and-prebuilt-binaries)
  - [Clone and build](#clone-and-build)
    - [Build the SOFOpt engine](#build-the-sofopt-engine)
    - [Runtime requirements](#runtime-requirements)
    - [Configure MEX](#configure-mex)
    - [Build the MATLAB or Octave interface](#build-the-matlab-or-octave-interface)


## A MATLAB and GNU Octave interface for SOFOpt

This repository provides a common MATLAB and GNU Octave interface for the **[SOFOpt](http://github.com/andrea993/SOFOpt)** engine. MATLAB is supported on Windows and Linux. GNU Octave is supported on Linux and requires the `control` package.

SOFOpt is aimed at solving constrained continuous-time static output feedback LQR problems. Given the continuous-time system

$$
\dot{x} = A x + B u,
$$

with measured output

$$
y = C x,
$$

the goal is to compute a static output feedback gain (K_y) such that

$$
u = -K_y y.
$$

Equivalently, the closed-loop state feedback matrix is

$$
K_x = K_y C.
$$

The optimization problem is to minimize the infinite-horizon quadratic cost

$$
J(x_0) = \int_0^\infty \left(x^\top Q x + u^\top R u\right) dt,
$$

for a given initial condition (x(0) = x_0), possibly subject to fixed-value constraints on selected entries of (K_y).

A fixed-value constraint has the form

$$
\mathrm{constraintGain}[i,j] = 1 \Rightarrow
K_y[i,j] = \mathrm{constraintValues}[i,j].
$$

A sparsity structure is the special case in which the constrained entries are
fixed to zero.

Since static output feedback optimization is generally nonconvex and NP-hard, SOFOpt does not guarantee the global optimum for every problem instance. Instead, it tries to compute a practical stabilizing solution by using the full-state LQR solution as a reference and starting point for the nonlinear optimization process.

The nonlinear objective minimizes the smooth regularized SOF cost after
centering it by the constant full-state LQR cost. This constant shift leaves
the mathematical minimizer and gradient unchanged, while improving the
numerical scale seen by the SQP iteration. The LQR solution is also used as a starting
point, a conditioning aid, and the reference used to define the requested
spectral-abscissa margin. The reported
`LQR_cost` and `Output_cost` are physical, unregularized costs recomputed by
MATLAB/Octave from the Riccati and Lyapunov equations.

More details on the numerical method and the C++ engine can be found in the **[SOFOpt README](https://github.com/andrea993/SOFOpt/blob/main/README.md)**.

## Usage

The MATLAB/Octave interface provides two main functions:

```matlab
SOFOpt()
SOFOptimoptions()
```

### `SOFOpt`

Static output feedback optimization for continuous-time systems.

#### Syntax

```matlab
optim_out = SOFOpt(A,B,C,Q,R,X0)
optim_out = SOFOpt(A,B,C,Q,R,X0,opt)
optim_out = SOFOpt(A,B,C,Q,R,X0,constraintGain,constraintValues)
optim_out = SOFOpt(A,B,C,Q,R,X0,constraintGain,constraintValues,opt)
```

#### Basic usage

```matlab
optim_out = SOFOpt(A,B,C,Q,R,X0)
```

solves the continuous-time static output feedback LQR problem using the default optimization options.

The matrices must define the system

```matlab
dx/dt = A*x + B*u
y     = C*x
u     = -Ky*y
```

where `Ky` is the static output feedback gain optimized by SOFOpt.

#### Fixed gain constraints

```matlab
optim_out = SOFOpt(A,B,C,Q,R,X0,constraintGain,constraintValues)
```

fixes selected entries of `Ky` to prescribed values.

`constraintGain` must be a logical matrix with the same size as `Ky`.
`constraintValues` must be a finite real double matrix of the same size.
Entries for which `constraintGain` is `true` are fixed to the corresponding
entry of `constraintValues`; entries for which it is `false` remain free.

Equivalently,

$$
\mathrm{constraintGain}[i,j] = 1 \Rightarrow
K_y[i,j] = \mathrm{constraintValues}[i,j].
$$

For example, this fixes `Ky(1,1)` to `0.25` and `Ky(2,2)` to zero:

```matlab
constraintGain = logical([1 0; 0 1]);
constraintValues = [0.25 0; 0 0];
optim_out = SOFOpt(A,B,C,Q,R,X0,constraintGain,constraintValues);
```

To recover the previous sparsity-mask behavior, convert a logical
`structure` matrix with:

```matlab
constraintGain = ~structure;
constraintValues = zeros(size(structure));
```

The former calls with `structure` as the only extra matrix are still accepted
for backward compatibility and emit a deprecation warning.

#### Optimization options

```matlab
optim_out = SOFOpt(A,B,C,Q,R,X0,opt)
```

uses the optimization options specified by `opt`.

The options structure can be created with

```matlab
opt = SOFOptimoptions();
```

and then modified before calling `SOFOpt`.

To start the numerical search from an arbitrary full-state gain, set `Kx0`:

```matlab
opt = SOFOptimoptions();
opt.Kx0 = Kx_initial;  % size(B,2)-by-size(A,1)
optim_out = SOFOpt(A,B,C,Q,R,X0,opt);
```

`Kx0` is only the numerical starting point and does not need to stabilize the
plant. Leaving it empty retains the historical full-state LQR initialization.
The LQR solution continues to define the reference cost, preconditioner,
spectral-abscissa bound, and smooth regularization.
Options structures produced by older wrapper versions, which have no `Kx0`
field, are interpreted as if `Kx0=[]`.

#### Fixed gain constraints and options

```matlab
optim_out = SOFOpt(A,B,C,Q,R,X0,constraintGain,constraintValues,opt)
```

uses both fixed-value gain constraints and user-defined optimization options.

#### Output structure

The returned structure `optim_out` contains the following fields:

| Field         | Description                                        |
| ------------- | -------------------------------------------------- |
| `Ky`          | Optimized static output feedback gain.             |
| `Kx`          | Equivalent state feedback gain, with `Kx = Ky*C`.  |
| `LQR_cost`    | Physical cost `J(X0)` obtained with full-state LQR and recomputed from the Riccati solution. |
| `Output_cost` | Physical, unregularized cost `J(X0)` obtained with static output feedback and recomputed from a Lyapunov equation. |
| `Result`      | Optimization result string returned by the solver.      |

### `SOFOptimoptions`

Creates an options structure for SOFOpt.

#### Syntax

```matlab
opt = SOFOptimoptions()
```

#### Default options

```matlab
opt.use_P_precond = true;
opt.rho_alpha     = 0.1;
opt.spectral_measure = 'energytrace';
opt.beta          = [];
opt.r             = 1e-5;
opt.c             = 500;
opt.Kx0           = [];
```

#### Option fields

| Field           | Default | Description                                                                                                                                                                                                                                                                |
| --------------- | ------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `use_P_precond` | `true`  | If enabled, the full-state LQR Riccati matrix `P` is used as an internal state-space preconditioner. This can improve numerical conditioning when the states have different scales or physical units. The returned gains are always expressed in the original coordinates. |
| `rho_alpha`     | `0.1`   | Spectral-abscissa safety ratio. It defines the required closed-loop stability margin relative to the full-state LQR closed loop. Smaller values relax the required decay rate; values closer to `1` require a margin closer to the full-state LQR one.                     |
| `spectral_measure` | `'energytrace'` | Smooth upper bound of the spectral abscissa. `'energytrace'` is differentiable for every matrix; `'logsumexp'` is not differentiable where eigenvalues coalesce, but its gradient is cheaper for large systems. |
| `beta`          | `[]`    | Accuracy of the smooth bound: larger values are closer to `max(real(eig(Acl)))`. Empty selects `1e4` for `energytrace` and `100` for `logsumexp`. Do not reuse a value tuned for the other measure. |
| `r`             | `1e-5`  | Relative safety shift used in the smoothed performance index. It affects where the smooth cost extension starts penalizing unsafe or high-cost regions.                                                                                                                    |
| `c`             | `500`   | Smoothing ratio for the performance index. It controls the sharpness of the transition in the smooth cost extension near unstable or numerically critical regions.                                                                                                         |
| `Kx0`           | `[]`    | Optional full-state gain used as the numerical starting point. A nonempty value must be a finite real `size(B,2)`-by-`size(A,1)` matrix. It may be unstable. An empty value uses the full-state LQR gain.                                                                    |

#### Practical notes

The default values are intended as a robust starting point.

The most relevant tuning parameter is usually `rho_alpha`, because it directly changes the requested stability margin. A smaller `rho_alpha` generally makes the optimization easier, while a larger value asks for a faster closed-loop decay rate and may increase the cost.

The parameters `beta`, `r`, and `c` mainly affect numerical smoothing and convergence. They can be tuned when the optimizer has difficulty converging, when the spectral-abscissa constraint is active, or when the closed-loop system is close to instability.

Using

```matlab
opt.use_P_precond = true;
```

is usually recommended.

## Interface

SOFOpt can be called from MATLAB or GNU Octave in two different ways:

1. through an external executable;
2. through a directly linked dynamic library.

By default, this interface calls the SOFOpt engine through the executable gateway `SOFOpt_exec.mex`.

This choice is intentional. MATLAB loads its own runtime libraries, including BLAS and LAPACK-related libraries. These can conflict with the numerical libraries required by SOFOpt and its dependencies. Calling the external executable isolates the SOFOpt runtime from the MATLAB runtime and is therefore the recommended and more portable approach.

The repository also includes `SOFOpt_mex.mex`, which calls the SOFOpt dynamic library directly. This mode can be faster and more direct, but it is more sensitive to library conflicts and usually requires more careful build and linking strategies. For this reason, the executable interface is recommended for standard use.

The gateways and the SOFOpt engine must be built from matching versions: do not
combine them with an engine or gateway from v0.1.0, whose C interface and wire
protocol are different. After updating the engine, run `SOFOpt_Build()` again.
The executable gateway reports a version mismatch as an error; the direct MEX
gateway cannot detect it.

Both gateways accept the same arguments, including `Kx0` and the spectral measure.

## Examples and benchmark

The repository includes examples and benchmark problems showing the behavior of SOFOpt on constrained static output feedback problems. The examples automatically load the GNU Octave `control` package and use portable plotting and state-transformation helpers, so the same files run in MATLAB and Octave.


### Available examples

| Example             | Description                                                                                                                                                                              |
| ------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `COMPleib_AC1`      | AC1 benchmark from [COMPleib](http://www.complib.de/). Also compared with the HIFOO result reported in [Some control design experiments with hifoo](https://arxiv.org/pdf/math/0609028). |
| `COMPleib_AC10`     | AC10 benchmark from [COMPleib](http://www.complib.de/).                                                                                                                                  |
| `COMPleibLIKE_tg1`  | Test problem inspired by the COMPleib `TG1` benchmark.                                                                                                                                   |
| `LeaderFollower`    | Multi-agent predecessor-following example.                                                                                                                                               |
| `RoomTemperature`   | Room-temperature regulation with limited state measurements.                                                                                                                             |
| `SpringDampers_x25` | Chain of 25 spring-damper systems controlled with 5 inputs and 10 measured outputs.                                                                                                      |

### Benchmark results

The table reports the full-state LQR reference cost, the SOFOpt cost, the relative cost increase, and the closed-loop spectral abscissa.

For continuous-time systems, the closed loop is stable when the spectral abscissa is negative.

| Example             |   LQR cost | SOFOpt cost | Cost ratio | Cost increase |  LQR alpha | SOFOpt alpha | rho_alpha | Alpha bound |
| ------------------- | ---------: | ----------: | ---------: | ------------: | ---------: | -----------: | --------: | ----------: |
| `COMPleib_AC1`      |    13.4735 |     14.3283 |     1.0634 |        6.34 % |    -0.5621 |      -0.2812 |       0.5 |     -0.2810 |
| `COMPleib_AC10`     | 11856.8722 |  2571321.13 |   216.8634 |    21586.34 % |   -0.08677 |     -0.02096 |       0.2 |    -0.01735 |
| `COMPleibLIKE_tg1`  |     6.7670 |     10.5829 |     1.5639 |       56.39 % |    -0.1562 |     -0.05496 |       0.2 |    -0.03124 |
| `LeaderFollower`    | 6133290.86 |  6188934.01 |     1.0091 |        0.91 % |   -0.03162 |     -0.02006 |       0.1 |   -0.003162 |
| `RoomTemperature`   |    14.2695 |     14.2706 |     1.0001 |       0.008 % |    -0.1048 |     -0.05316 |       0.5 |    -0.05239 |
| `SpringDampers_x25` |     6.5927 |      6.8210 |     1.0346 |        3.46 % |   -0.08135 |     -0.04116 |       0.5 |    -0.04068 |

### AC1 comparison with HIFOO

For the `COMPleib_AC1` benchmark, the SOFOpt result is compared with the static output feedback controller reported in the HIFOO experiment note [Some control design experiments with hifoo](https://arxiv.org/pdf/math/0609028).

| Method              |    Cost | Cost ratio | Spectral abscissa | Notes                                                             |
| ------------------- | ------: | ---------: | ----------------: | ----------------------------------------------------------------- |
| Full-state LQR      | 13.4735 |     1.0000 |           -0.5621 | Reference full-state controller.                                  |
| HIFOO SOF reference |       - |          - |          -0.07959 | Static output feedback controller reported in the HIFOO paper.    |
| SOFOpt SOF          | 14.3283 |     1.0634 |           -0.2812 | Static output feedback obtained by SOFOpt with `rho_alpha = 0.5`. |

In this benchmark, SOFOpt obtains a static output feedback solution with a larger stability margin than the HIFOO controller reported in the paper. The SOFOpt cost is about `6.34 %` higher than the full-state LQR reference cost.

The AC1 figure also includes the state trajectories obtained using the HIFOO controller from the paper.

<p align="center">
  <img src="Examples/Image/AC1.svg" alt="COMPleib AC1 state comparison" width="720">
</p>

### COMPleib-like TG1

The `COMPleibLIKE_tg1` example is inspired by the COMPleib `TG1` benchmark.

SOFOpt finds a stabilizing static output feedback solution satisfying the requested spectral-abscissa constraint. The cost is higher than the full-state LQR reference, as expected for an output feedback controller using only measured outputs.

<p align="center">
  <img src="Examples/Image/tg1_like.svg" alt="COMPleib-like TG1 state comparison" width="720">
</p>

### RoomTemperature

The `RoomTemperature` example shows a case where static output feedback closely matches the full-state LQR cost, despite using only limited measurements.

<p align="center">
  <img src="Examples/Image/RoomTemperature.svg" alt="Room temperature state comparison" width="720">
</p>

### SpringDampers_x25

The `SpringDampers_x25` example considers a chain of 25 spring-damper systems with 5 control inputs and 10 measured outputs.

SOFOpt obtains a stabilizing static output feedback solution with about `3.46 %` cost increase with respect to the full-state LQR reference.

<p align="center">
  <img src="Examples/Image/SpringDampers_x25.svg" alt="Spring-damper state comparison" width="720">
</p>

### Notes

The full-state LQR solution is used as a reference and as a numerical guide for the optimization. The static output feedback solution is generally expected to have a larger cost because it uses only

```matlab
y = C*x
```

instead of the full state.

The `COMPleib_AC10` benchmark is significantly harder than `COMPleib_AC1`.
With the default `energytrace` measure, `r = 1e-5`, `c = 100` and `rho_alpha = 0.2`, SOFOpt
terminates with `XTOL_REACHED`, satisfies the requested spectral-abscissa
constraint, and reaches a physical cost of approximately `2.57e6`. The
`logsumexp` measure needs `beta >= 200` for the same result; with `beta = 50`
the cost is approximately `18.2e6`.

The `LeaderFollower` example applies SOFOpt to a multi-agent setting in which each actuator uses only its three local measurements. The cost increase with respect to the full-state LQR reference is about `0.91 %`, while the spectral abscissa moves from approximately `-0.03162` to `-0.02006`, within the requested bound.

## Releases and prebuilt binaries

Prebuilt binary packages are available from the GitHub [Releases page](https://github.com/andrea993/SOFOpt_MATLAB/releases) for Windows and Linux.

MEX files are runtime-specific: a gateway built by MATLAB should not be assumed to load in GNU Octave, or vice versa. For Octave, build the gateways locally with `SOFOpt_Build()`.

## Clone and build

This repository uses **[SOFOpt](https://github.com/andrea993/SOFOpt)** as a Git submodule. Therefore, the repository must be cloned together with its submodules:

```bash
git clone --recurse-submodules https://github.com/andrea993/SOFOpt_MATLAB
cd SOFOpt_MATLAB
```

If the repository was already cloned without submodules, initialize them with:

```bash
git submodule update --init --recursive
```

### Build the SOFOpt engine

Before building the MATLAB/Octave interface, the SOFOpt C++ engine must be built.

Enter the `SOFOpt` submodule directory:

```bash
cd SOFOpt
```

On Linux, build the engine with:

```bash
cmake --preset SOFOpt-Linux
cmake --build out/build/SOFOpt-Linux
```

On Windows with MSVC, build the engine with:

```bash
cmake --preset SOFOpt-MSVC
cmake --build out/build/SOFOpt-MSVC
```

For additional build options, dependencies, and platform-specific details, see the **[SOFOpt README](https://github.com/andrea993/SOFOpt/blob/main/README.md)**.

### Runtime requirements

MATLAB requires the Control System Toolbox to run the examples and tests.

GNU Octave requires the `control` package and the development tools that provide `mkoctfile`. Verify the package with:

```octave
pkg list control
```

If it is not installed, install it from Octave Forge:

```octave
pkg install -forge control
```

The examples call `SOFOpt_require_control` and load the package automatically.

### Configure MEX

In MATLAB, configure a supported C compiler from the command window:

From the MATLAB command window, run:

```matlab
mex -setup c
```

On Linux, this usually selects `gcc`. On Windows, this usually requires a supported Microsoft Visual Studio / MSVC compiler installation.

GNU Octave uses `mkoctfile --mex` automatically. On Debian/Ubuntu systems, `mkoctfile` is commonly supplied by the `octave-dev` package.

### Build the MATLAB or Octave interface

From the root directory of this repository, run the same command in MATLAB or GNU Octave:

```matlab
SOFOpt_Build()
```

The build script detects the active runtime, uses `mex` in MATLAB or `mkoctfile --mex` in Octave, and configures the path to the SOFOpt executable.

On Linux, it expects the SOFOpt engine to have been built in:

```text
SOFOpt/out/build/SOFOpt-Linux
```

and uses:

```text
SOFOpt/out/build/SOFOpt-Linux/bin/solver_exec
SOFOpt/out/build/SOFOpt-Linux/lib/
```

On Windows, it expects the SOFOpt engine to have been built in:

```text
SOFOpt/out/build/SOFOpt-MSVC
```

and uses:

```text
SOFOpt/out/build/SOFOpt-MSVC/bin/solver_exec.exe
SOFOpt/out/build/SOFOpt-MSVC/lib/SOFOpt_Lib.lib
```

The build generates two MEX gateways:

| File               | Description                                                                        |
| ------------------ | ---------------------------------------------------------------------------------- |
| `SOFOpt_exec.mex*` | Recommended interface. It calls the SOFOpt solver through the external executable. |
| `SOFOpt_mex.mex*`  | Direct dynamic-library interface. It links directly against `SOFOpt_Lib`.          |

The executable interface is the recommended one because it isolates the SOFOpt runtime from the MATLAB runtime. This is useful because MATLAB can load its own numerical libraries, such as BLAS and LAPACK implementations, which may conflict with the libraries used by SOFOpt.

To remove gateways generated by either runtime, run:

```matlab
SOFOpt_Clean()
```

