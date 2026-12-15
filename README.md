# cia402-drive-control

A small, self-contained C++17 implementation of the master side of the
**CiA 402** servo drive profile, as used over EtherCAT. It includes a simulated
drive that answers like a real one, so everything builds, runs and is tested on
an ordinary laptop with no hardware.

It covers what a motion controller has to get right before any axis moves:

- **The CiA 402 power state machine.** It decodes the status word, encodes
  control-word commands and walks a drive from *Switch on disabled* to
  *Operation enabled* and back. It also handles quick stop and fault reset,
  which needs a rising edge.
- **Profile position (PP) mode.** The new-set-point / set-point-acknowledge
  handshake (control word bit 4, status word bit 12), target reached, halt, and
  replacing a move in progress.
- **Cyclic synchronous position (CSP) mode.** The master sends a position every
  cycle. Enabling is bumpless: the target tracks the actual position until the
  drive is enabled. A target jump beyond what the drive can follow raises a
  following-error fault.
- **A fixed-rate loop** that drives several axes at 1 ms and reports how well
  it kept time: period, jitter at p99 and max, overruns, and the longest cycle
  body.
- **A process-image adapter** that packs and unpacks the PDOs as little-endian
  bytes at fixed offsets. This is the seam where a real EtherCAT master such as
  [SOEM](https://github.com/OpenEtherCATsociety/SOEM) plugs in.

Project write-up about the original work this sample stands in for:
**[One Motion API for EtherCAT Drives from Many Vendors](https://andresgaona7.github.io/posts/post_11/)**

I wrote this from scratch using the public CiA 402 profile. It is a public
sample of the kind of work I have done professionally; that code is not public
and none of it is used here.

## Build, test, run

You need CMake 3.16 or newer and a C++17 compiler. It is tested on macOS
(Apple Clang) and Ubuntu (GCC). GoogleTest is downloaded at configure time.

```sh
cmake -S . -B build
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

### Example 1: PP moves, a fault and a quick stop

```sh
./build/pp_fault_recovery
```

This example drives one simulated drive through enabling, two moves, a fault
injected in the middle of a move, a fault reset and a re-enable, and a quick
stop. Each state change is printed with the control word that caused it:

```
1. enable in PP mode
  [    2 ms] cw 0x0000  Not ready to switch on -> Switch on disabled
  [    3 ms] cw 0x0006  Switch on disabled     -> Ready to switch on
  [    4 ms] cw 0x0007  Ready to switch on     -> Switched on
  [    5 ms] cw 0x000F  Switched on            -> Operation enabled
2. two moves
  move to 100000: done in 725 ms, at 100000
  move to -50000: done in 975 ms, at -50000
3. fault during a move, reset, re-enable
  [ 2058 ms] cw 0x000F  Operation enabled      -> Fault reaction active
  [ 2059 ms] cw 0x0000  Fault reaction active  -> Fault
  fault, error code 0x2310 at position 300
  [ 2061 ms] cw 0x0080  Fault                  -> Switch on disabled
  ...
```

This example does not sleep, so it finishes instantly.

### Example 2: four axes in CSP at 1 ms

```sh
./build/csp_multi_axis        # 3 s of motion
./build/csp_multi_axis 10     # 10 s
./build/csp_multi_axis 10 --rt  # Linux: SCHED_FIFO + mlockall (needs privileges)
```

This example enables four drives, streams a smooth back-and-forth trajectory to
each one in real time, disables them and prints the loop timing:

```
all 4 axes enabled after 6 cycles

loop: cycles 3007, period 1000 us (measured min 129.0 / mean 1018.5 / max 8204.2), jitter p99 620.8 us, max 7204.2 us, overruns 25, longest body 348.5 us

axis  amplitude  freq  peak speed  max following error  final state
   0      20000  0.50       32000             0 counts  Switch on disabled
   ...
```

That run was on macOS, which is not a real-time OS, and the jitter shows it.
The loop sleeps to absolute deadlines and counts overruns instead of hiding
them, so you can compare it on a PREEMPT_RT kernel with `--rt`. The simulated
motor is ideal, so the following error is zero whenever the target stays
within the drive's maximum velocity. Making that number realistic would need a
motor and current-loop model, which is outside this project.

## How it fits together

```
           every cycle (e.g. 1 ms)
 ┌────────────────────────────────────────────────┐
 │  Axis::update()               master side      │
 │   read inputs  → decode state → pick command   │
 │   → add PP/CSP bits and targets → write outputs│
 └──────────────┬──────────────────▲──────────────┘
                │ DriveOutputs     │ DriveInputs
                ▼                  │
          ┌──────────── IDriveIo ───────────┐
          │ SimulatedDrive      (this repo) │
          │ ProcessImageDriveIo (EtherCAT)  │
          └─────────────────────────────────┘
```

| File | What it holds |
| --- | --- |
| `include/cia402/cia402.hpp` | Control/status word bits, states, commands, modes; decoding and the transition table |
| `include/cia402/axis.hpp` | Master-side control of one drive: enable/disable, quick stop, fault reset, PP handshake, CSP target |
| `include/cia402/simulated_drive.hpp` | A drive that runs the state machine, PP and CSP, and can be told to fault |
| `include/cia402/process_image_io.hpp` | PDO layout and byte packing for a real EtherCAT process image |
| `include/cia402/cyclic_loop.hpp` | Fixed-rate loop with timing statistics |
| `tests/` | 29 GoogleTest cases: decoding, transitions, PP timing and handshake, CSP following, faults, quick stop, byte layout |

### The state machine

```mermaid
stateDiagram-v2
    [*] --> NotReadyToSwitchOn
    NotReadyToSwitchOn --> SwitchOnDisabled: automatic
    SwitchOnDisabled --> ReadyToSwitchOn: Shutdown 0x06
    ReadyToSwitchOn --> SwitchedOn: Switch on 0x07
    SwitchedOn --> OperationEnabled: Enable operation 0x0F
    OperationEnabled --> SwitchedOn: Disable operation 0x07
    SwitchedOn --> ReadyToSwitchOn: Shutdown 0x06
    OperationEnabled --> ReadyToSwitchOn: Shutdown 0x06
    ReadyToSwitchOn --> SwitchOnDisabled: Disable voltage / Quick stop
    SwitchedOn --> SwitchOnDisabled: Disable voltage / Quick stop
    OperationEnabled --> SwitchOnDisabled: Disable voltage 0x00
    OperationEnabled --> QuickStopActive: Quick stop 0x02
    QuickStopActive --> SwitchOnDisabled: stopped / Disable voltage
    FaultReactionActive --> Fault: automatic
    Fault --> SwitchOnDisabled: Fault reset (0→1 on bit 7)
```

Any state can go to *Fault reaction active* when the drive detects a fault.

### Design choices

- **The master only writes inside `update()`.** Calls such as `enable()`,
  `moveTo()` and `quickStop()` record a request, and `update()` turns it into a
  control word once per cycle. That keeps the bus traffic deterministic and
  makes every test a plain sequence of cycles.
- **No automatic re-enable after a fault.** A fault drops the enable request.
  After `resetFault()` the axis stays in *Switch on disabled* until something
  calls `enable()` again.
- **Fault reset is an edge, not a level.** The axis alternates bit 7 between 0
  and 1 until the drive leaves *Fault*, so a drive whose fault cause is still
  present (a latched fault in the simulator) is retried without flooding it.
- **Status bits can be stale.** Bit 10 (target reached) is ignored for inputs
  the drive produced while halted, or before it acknowledged a new set-point.
  A test caught this: without it, `moveDone()` reported success one cycle
  after a halt was released.

## Plugging in a real EtherCAT master

`ProcessImageDriveIo` reads and writes a drive's slice of the process image.
It needs no master library. With SOEM, the wiring would look like this.
It is a sketch, not part of the build:

```cpp
// After ec_config_map(), with each drive's PDOs mapped as documented in
// process_image_io.hpp (set in a PO2SO hook via 0x1C12 / 0x1C13).
std::vector<cia402::ProcessImageDriveIo> io;
for (int s = 1; s <= ec_slavecount; ++s)
  io.emplace_back(ec_slave[s].outputs, ec_slave[s].inputs);
std::vector<cia402::Axis> axes(io.begin(), io.end());

cia402::CyclicLoop loop(std::chrono::milliseconds(1));
loop.run([&](std::size_t) {
  ec_receive_processdata(EC_TIMEOUTRET);
  for (auto& a : axes) a.update();
  ec_send_processdata();
  return true;
}, SIZE_MAX);
```

Real hardware also needs things this project leaves out: distributed clocks
(DC) synchronisation, SDO setup of limits and windows, homing, and the error
handling of the master itself.

## What is simulated, and what is not

- The drive is a generic CiA 402 drive, not a model of any vendor's product.
  It does not buffer PP set-points: a new one always replaces the move in
  progress. Its fault reaction is to stop at once, and quick stop uses option
  code 2 (stop, then *Switch on disabled*).
- The motor has no inertia, friction or current loop. PP moves follow an
  ideal trapezoidal profile, and CSP follows the target exactly up to the
  drive's maximum velocity.
- Only PP and CSP are implemented. Other modes (PV, CSV, CST, homing) are not.

## License

MIT, see [LICENSE](LICENSE).
