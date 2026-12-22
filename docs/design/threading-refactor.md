# Design: threading and data flow refactor

**Status:** design agreed, all questions decided (2.10); implemented (merges 1–9 done; hardware checks pending) · **Date:** 2026-12-21

## Summary

The GUI becomes slow and eventually unresponsive on the Loadcell tab, especially
during the inertia measurement and the calibration, and stays slow after a
calibration. The cause is architectural: robot and loadcell data reach the rest
of the application as one queued Qt signal per sample, all handled on the GUI
thread, and the robot receive loop produces those signals as fast as the CPU
allows. This document describes the current architecture, then proposes a
"latest value" design where producer threads publish immutable snapshots and
consumers read them at their own pace.

---

## Part 1: Current architecture

### 1.1 External connections

| Device | Connection | Opened by | Rate |
|---|---|---|---|
| UR5 control | `rtde_control.RTDEControlInterface(ip, frequency=125)` | `ConnectWorker` | commands on demand; watchdog kicked every 100 ms |
| UR5 state | `rtde_receive.RTDEReceiveInterface(ip, frequency=500)` (a second, independent RTDE connection) | `RTDEReceiveWorker` | robot publishes at 500 Hz (UR5e, PolyScope 5.11.5) |
| Loadcell (SRI M8128) | raw TCP socket, `AT+GSD` starts streaming, 31-byte frames read one at a time; header, checksum and sequence number ignored | `LoadcellWorker` | never set by the app: whatever SMPF is stored in the box; `config.FS_LOADCELL = 1000` Hz is only an assumption |

A single `rtde_c` object is shared by every thread that sends commands. Access
is meant to be serialized by `MainWindow.rtde_lock` (a `threading.Lock`).

### 1.2 Threads

| Thread | Class (file) | Lifetime | What it does |
|---|---|---|---|
| GUI (main) | `MainWindow` (`ui/main_window.py`) | app | all widgets, all signal handlers, three timers (below) |
| Connect / watchdog | `ConnectWorker` (`robot_workers.py`) | while connected | creates `rtde_c`, emits it, then `kickWatchdog()` every 100 ms under `rtde_lock` |
| RTDE receive | `RTDEReceiveWorker` (`robot_workers.py`) | while connected | tight loop: `getActualTCPPose/Q/TCPSpeed`, emits `data_updated(pose, joints, speed)` **every iteration, with no sleep** |
| Loadcell | `LoadcellWorker` (`loadcell.py`) | while connected | blocking `recv` of one packet, decode, emits `reading_updated(tuple)` per packet |
| Action | `ActionWorker` (`robot_workers.py`) | one per jog / move command | runs one `rtde_c` command under the lock, then polls `getAsyncOperationProgress()` every 20 ms (taking the lock each time) until done |
| Calibration | `LoadcellTare` (`sequences.py`) | one per calibration, restarted for the 2nd pass | moves through `Calibration_point`, waits for the robot to stop, samples the loadcell |
| Inertia | `InertiaMesure` (`sequences.py`) | one per run | `moveL` through `Inertia_point` at the requested speed |
| Aero sweep | `AeroMesure` (`sequences.py`) | one per run | `moveL` through a pitch / roll / yaw sweep, 3 s still period per angle |
| Analysis | `AnalyseThread` (`ui/analyse_page.py`) | one per analysis | offline CSV processing (not involved in this refactor) |

GUI-thread timers:

| Timer | Interval | Handler |
|---|---|---|
| `gui_timer` | 80 ms (12.5 Hz; the comment says 25 Hz) | `_refresh_gui` → `LoadcellPage.update_reading(_latest_tared)` |
| `interface_timer` | 40 ms (25 Hz) | `_on_update_interface` → jog / trajectory page `update_state(pose, joints)` |
| `health_timer` | 200 ms | `_check_connection_health` → `rtde_c.isConnected()`, `getRobotStatus()` (**without** `rtde_lock`) |

### 1.3 Data flow

```mermaid
flowchart LR
    subgraph HW["Hardware"]
        ROBOT[("UR5 controller")]
        LC[("Loadcell M8128")]
    end

    subgraph RX["RTDEReceiveWorker thread"]
        RXLOOP["while running:<br/>getActualTCPPose / Q / TCPSpeed<br/>emit data_updated<br/><b>no sleep</b>"]
    end

    subgraph LCT["LoadcellWorker thread"]
        LCLOOP["recv 31 bytes<br/>decode<br/>emit reading_updated"]
    end

    subgraph CW["ConnectWorker thread"]
        WD["kickWatchdog every 100 ms<br/>(holds rtde_lock)"]
    end

    subgraph SEQ["Sequence thread (QThread)<br/>LoadcellTare / InertiaMesure / AeroMesure"]
        RUN["run():<br/>moveJ / moveL async (holds rtde_lock)<br/>msleep loop until _last_tcp_speed == 0"]
    end

    subgraph GUI["GUI thread: Qt event queue"]
        Q[["queued signals<br/>(unbounded)"]]
        ONRTDE["MainWindow._on_rtde_data<br/>stores pose / speed"]
        ONTCP["seq.on_tcp<br/>(one per sequence ever started)"]
        ONREAD["MainWindow._on_loadcell_reading<br/>compensate + CSV write"]
        ONREAD2["LoadcellTare.on_reading"]
        TIMERS["timers: gui 80 ms, interface 40 ms,<br/>health 200 ms (rtde_c calls, no lock)"]
    end

    ROBOT -- "RTDE 500 Hz" --> RXLOOP
    LC -- "TCP ~1 kHz" --> LCLOOP
    RXLOOP -- "data_updated<br/>≫ 500/s" --> Q
    LCLOOP -- "reading_updated<br/>~1000/s" --> Q
    Q --> ONRTDE
    Q --> ONTCP
    Q --> ONREAD
    Q --> ONREAD2
    ONTCP -.->|"writes _last_tcp_speed"| RUN
    RUN -- "rtde_c commands" --> ROBOT
    WD -- "rtde_c" --> ROBOT
    TIMERS -- "rtde_c" --> ROBOT
```

### 1.4 Why it is slow

1. **The receive loop is unbounded.** The `getActual*()` calls return the last
   cached RTDE packet immediately, so `RTDEReceiveWorker.run()` emits
   `data_updated` as fast as Python can loop, far above the robot's 500 Hz. Each
   emission becomes a queued event on the GUI thread. When the GUI thread
   cannot keep up, the queue grows without limit and latency keeps increasing.
   The loop also holds Python's global interpreter lock (GIL) most of the time,
   starving the GUI and loadcell threads. A faster PC just keeps up, which
   explains why it worked on the intern's machine.
2. **Sequence handlers run on the GUI thread.** `LoadcellTare`, `InertiaMesure`
   and `AeroMesure` are `QThread` objects created on the GUI thread, so their
   `on_tcp` / `on_reading` slots run **on the GUI thread**, not in the sequence
   thread. Each started sequence adds handlers to the flooded signals.
3. **Those connections are never removed.** The sequence objects are parented to
   `MainWindow` and stay connected after they finish, so the extra handlers keep
   running, and each new run adds more. This is why the app stays slow after a
   calibration.
4. **After calibration, every loadcell sample is compensated on the GUI
   thread** (rotation matrix and roughly ten numpy operations per sample at about 1 kHz),
   plus CSV writing.
5. Inertia is the worst case because it can only be started after a
   calibration: it gets items 1, 2, 3 and 4 at once.

### 1.5 Other issues in the current design

- `rtde_c` is called from the GUI thread without `rtde_lock` (`health_timer`,
  `_on_tcp_selected`, `_on_freehand_toggled`), while other threads use the lock.
- `config.R_LC_TO_TCP` is a module-level global overwritten by the calibration
  thread and read by the GUI thread.
- The CSV row pairs each loadcell sample with the last pose the GUI thread had
  processed, which can lag far behind when the queue is backed up.
- The loadcell reader assumes every 31 bytes form one frame. A single lost or
  extra byte would misalign every following frame and silently produce garbage
  values; corrupted frames and dropped samples are not detected either.
- Known bugs, each pinned by a strict `xfail` test (bugs 1–5 fixed in merge 3,
  bug 6 in merge 8, where the markers were removed and the tests strengthened):

| # | Bug | Test |
|---|---|---|
| 1 | Inertia loops forever if RTDE drops mid-move, even after `requestInterruption()`; `_handle_connection_lost` only waits 2 s | `test_connection_lost_mid_move_then_interrupted[inertia]` |
| 2 | Inertia ignores interruption while waiting for the robot to stop | `test_interrupt_while_moving_stops_quickly[inertia]` |
| 3 | Aero's 3 s still period is one `msleep(3000)`, so interruption is seen up to 3 s late | `test_interrupt_during_measurement_dwell_stops_quickly[aero]` |
| 4 | Aero and calibration wait for speed **exactly** `0`; sensor noise at rest would hang them | `test_*_tolerates_speed_noise_at_rest` |
| 5 | A sequence started before the first RTDE sample crashes on `None > 0` | `test_sequence_waits_for_first_robot_data[*]` |
| 6 | The display filter assumes 100 / 400 Hz but is fed at 12.5 Hz (cutoff about 8x too low) | `test_display_filter_rate_matches_refresh_rate` |

### 1.6 What is already in place

Before any threading change, the logic was pulled out of the GUI classes and
covered by tests (`uv run pytest`, about 8 s):

- `compensation.py`: `compensate_wrench`, `GravityModel`, `CalibrationSettings`.
- `loadcell_processing.py`: `WrenchProcessor`, `CsvRecorder`,
  `FirstOrderLowPass`, `TrailHistory`. Checked against a verbatim copy of the old
  `MainWindow` code: same displayed values and byte-identical CSV.
- `tests/fakes.py`: a simulated robot and loadcell plus a harness that runs a
  sequence's `run()` synchronously on simulated time. Sequence tests only assert
  observable behaviour (commands sent, signals emitted, identified parameters),
  so they should survive this refactor unchanged; only
  `SequenceHarness._deliver_state` depends on how data reaches a sequence.

---

## Part 2: Proposed design

### 2.1 Principle: share each kind of data the simplest way it is consumed

| Data | Producer | Consumers | Mechanism |
|---|---|---|---|
| Robot state | RTDE receive thread | UI timer, sequences, loadcell thread (pose for compensation and CSV) | **latest value**: immutable `RobotState`, replaced on each update, read when needed |
| Loadcell, latest sample | Loadcell thread | sequences (calibration samples at rest), tare | **latest value**: immutable `WrenchState` |
| Loadcell, every sample | Loadcell thread | live plot | **bounded queue**: `collections.deque(maxlen=…)`, drained by the UI timer |

Replacing an attribute and `deque.append` / `popleft` are atomic in CPython, and
the snapshot objects are immutable, so no locks are needed and a reader never
sees a half-written value. Signals remain only for rare events (connection lost,
sequence finished, calibration results).

Every per-sample operation (frame parsing, compensation, recording) runs on the
loadcell thread. The GUI thread runs **one 25 Hz timer** whose cost depends on
what is displayed, not on the data rates.

```mermaid
flowchart LR
    subgraph HW["Hardware"]
        ROBOT[("UR5 controller")]
        LC[("Loadcell M8128<br/>1000 Hz")]
    end

    subgraph RX["RTDE receive thread"]
        RXLOOP["on new getTimestamp():<br/>read pose, joints, speed"]
        RS[/"latest: RobotState<br/>(t, pose, joints, speed)"/]
        RXLOOP --> RS
    end

    subgraph LCT["Loadcell thread"]
        LCLOOP["recv(4096)"]
        PARSE["M8128FrameParser<br/>header, length, checksum"]
        SEQT["SequenceTracker<br/>timestamp, missed packets"]
        PROC["WrenchProcessor.process<br/>(CompensationConfig snapshot)"]
        REC["CsvRecorder.record"]
        LS[/"latest: WrenchState<br/>(t, seq, n, raw, raw_mean, wrench)"/]
        DQ[["display deque<br/>(t, wrench), maxlen 2 s"]]
        LCLOOP --> PARSE --> SEQT --> PROC
        PROC --> REC
        PROC --> LS
        PROC --> DQ
    end

    subgraph SEQ["Sequence thread"]
        WAIT["wait_until_stopped()<br/>checks interruption every tick,<br/>stale-data timeout"]
    end

    subgraph GUI["GUI thread"]
        T1["ui_timer 40 ms:<br/>robot display (visible page)<br/>drain deque, filter, ring buffer, plot"]
        EV["rare signals: connection lost,<br/>sequence done, calibration results"]
        CFG["swaps CompensationConfig<br/>(calibration, settings dialog, tare)"]
    end

    ROBOT -- "RTDE" --> RXLOOP
    LC -- "TCP, AT+GSD stream" --> LCLOOP
    RS -.->|read| PROC
    RS -.->|read| WAIT
    LS -.->|read| WAIT
    RS -.->|read| T1
    DQ -.->|drain| T1
    CFG -.->|"atomic swap"| PROC
    WAIT -- "rtde_c under rtde_lock" --> ROBOT
    RX -- "connection_lost" --> EV
    SEQ -- "done / results" --> EV
```

### 2.2 Robot state

- New immutable `RobotState(timestamp, pose, joints, speed)`. `timestamp` is the
  local monotonic time at receipt, so readers can tell when data is **stale**.
  The loadcell thread gets zeros (`IDLE_STATE`) instead of a state older than
  `ROBOT_STATE_STALE_S` (0.5 s), so a lost robot connection leaves noiseless
  zeros in the CSV rather than a frozen pose; the Loadcell page shows a warning
  meanwhile.
- `RTDEReceiveWorker.run()` paces itself on the controller timestamp: it reads
  `rtde_r.getTimestamp()` and only reads and publishes the state when the
  value has changed, i.e. once per new RTDE packet; otherwise it calls
  `time.sleep(0.001)`, which releases the GIL (and has about 1 ms resolution
  on Windows since Python 3.11). `initPeriod()` / `waitPeriod()` were
  considered and rejected: their docs do not say whether they release the GIL
  or busy-wait, and either would starve the other threads. It publishes
  `self.latest = RobotState(...)`. `data_updated` is removed;
  `connection_lost` / `connection_failed` stay.
- `MainWindow.pose/speed/joints` and `_on_rtde_data` go away. The UI timer
  (2.7) reads `receive_worker.latest` instead.

### 2.3 Sequences

- Constructors take the state sources (`robot_state: Callable[[], RobotState | None]`,
  and for calibration `loadcell_reading`, the last raw reading, until merge 5
  replaces it with `wrench_state`), instead of `MainWindow` connecting
  signals to `on_tcp` / `on_reading`. Those slots and all `.connect(seq.on_*)`
  calls are deleted, so nothing runs on the GUI thread per sample.
- One shared helper replaces the three copied wait loops:

  ```python
  token = self.start_move(self.rtde_c.moveL, pose, speed, accel)  # async
  if not self.wait_until_stopped(token):  # False: interruption requested
      return
  # raises RobotDataLost (no fresh state for STALE_AFTER_S = 0.5 s) or
  # MoveTimeout (MOVE_TIMEOUT_S = 120 s); run() turns both into `failed`
  ```

  `start_move` reads `getAsyncOperationProgressEx().changeCount()` and sends
  the move under one `rtde_lock` hold, and fails at once if the robot refuses
  the move (`False`). `wait_until_stopped` polls every 50 ms.

  **"At rest" criterion (decides Q2).** Each poll, under `rtde_lock`:
  1. Wait until the async operation has finished: the status `changeCount()`
     differs from the token (the move has started, even if it was too short to
     be seen running) and `isAsyncOperationRunning()` is false. Right after the
     command the robot may not have started yet and still looks steady; the
     token comparison covers that, so the blind `msleep(500)` after each
     command goes away.
  2. Then wait until `rtde_c.isSteady()` is true: the controller's own "fully at
     rest" flag, so there is no speed threshold to tune and noise cannot hang
     the wait.
  3. Then the existing 300 ms settle (`interruptible_sleep`), and for the
     calibration the 1 s average.

  Each poll holds `rtde_lock` for two short calls, every 50 ms, which leaves the
  lock free nearly all the time for the watchdog and jog commands.

  `isSteady()` is always false outside the standard position mode (force mode,
  teach mode). Sequences therefore **refuse to start while freehand (teach
  mode) is on**, with a message; if the mode changes during a run, the
  overall timeout ends it with an error instead of a hang.

  The helper fixes bugs 1, 2 and 5 (interruption checked on every poll, stale or
  missing data handled) and bug 4 (no exact-zero speed test; decides Q5).

  Before the first move, `wait_for_robot_data()` waits up to 10 s for a fresh
  `RobotState` (fixes bug 5 instead of crashing), and fails without moving if
  none arrives.

  `FakeRobot` gets matching fakes: a `changeCount()` that changes when a move
  starts and ends, an optional delay before an async move starts (the robot is
  still at rest meanwhile), `isSteady()` true a configurable delay after the
  stop (50 ms by default, shorter than the 250 ms of post-stop vibration, so
  the calibration's 300 ms settle stays necessary), and refused moves.
- `interruptible_sleep(ms)` replaces long `msleep` calls (fixes bug 3).
- Errors (`SequenceError`, or any exception from `rtde_c`) end the run with the
  `failed(str)` signal, shown by `MainWindow` as a message, instead of killing
  the thread silently. An interruption still ends it quietly.
- With no per-sample connections left, sequence objects need no clean-up when
  they finish; the temporary disconnection logic of merge 1 is removed.
- The calibration's two-pass flow (`_on_calibration_data` restarts the same
  thread after the user adds the object) is kept as is.
- **Calibration samples are 1 s averages instead of one raw packet.** Today each
  pose contributes a single raw packet (`sequences.py:147` and `:180`, the
  latter through `Data_transformation`). Per pose, in both passes:
  1. `wait_until_stopped()`, then the existing 300 ms settle.
  2. Note `n0 = wrench_state().n` (count of samples received so far).
  3. `interruptible_sleep` until `wrench_state().n >= n0 + 1000`, so the
     whole averaging window lies inside the rest period, measured in samples
     rather than wall time.
  4. Use `wrench_state().raw_mean` where the code used `_last_reading`.

  If `n` stops increasing for 0.5 s (`LOADCELL_STALE_S`) the calibration fails
  with a message; an interruption is seen within one 50 ms poll. The test
  harness publishes the loadcell at 1 kHz (10 samples per 10 ms tick, optional
  per-sample noise) with its own sliding mean, independent of `RunningMean`.

  This adds about 1.3 s per pose and pass. A 1 s mean has a noise bandwidth of
  0.5 Hz, against about 7.9 Hz for the 5 Hz first-order display filter (and
  the full sensor bandwidth for a single packet), and its window is exact.

### 2.4 Loadcell protocol (M8128)

Reference: `docs/m8128.pdf` (M8128 User's Manual V2.1), sections 5.5, 5.8 and 6.

**Session.** On every connect, `LoadcellWorker.run()`:

1. Connects (2 s timeout, as today).
2. Sends `AT+GSD=STOP\r\n` and discards incoming bytes until the line has been
   quiet for about 200 ms. This is a precaution in case the box is still
   streaming from a session that was not stopped cleanly.
3. Queries the rate: `AT+SMPF=?\r\n`, reply `ACK+SMPF=<rate>$OK\r\n`.
4. Only if `<rate>` is not 1000: sends `AT+SMPF=1000\r\n` (expects
   `ACK+SMPF=1000$OK\r\n`), then queries again to confirm. Writing only on a
   mismatch avoids rewriting the box's flash on every connect (SMPF is stored in
   non-volatile memory, §6).
5. Any unexpected reply, a confirmed rate other than 1000, or no reply within
   1 s fails the connection with an explicit message (`connection_failed`).
6. Sends `AT+GSD\r\n` and starts parsing the binary stream.

On disconnect it sends `AT+GSD=STOP\r\n` before closing the socket.

The rate is a constant, `LOADCELL_SAMPLE_RATE_HZ = 1000` in `config.py` (it
replaces `LOADCELL_BUFSIZ` / `LOADCELL_POLL_MS`; `FS_LOADCELL` stays as an alias
for the offline analyses), not user-configurable for now. Replies are read one
byte at a time up to `\r\n`, so nothing after a reply is consumed; the worker
records whether the rate had to be written (`sample_rate_written`).

The protocol code lives in `m8128.py`, independent of Qt and of the socket (it
only calls `sendall` / `recv` / `settimeout`); `tests/fake_m8128.py` is a
loopback TCP fake of the box, used for end-to-end worker tests.

To verify on the first hardware session:

- The manual spells the command `SMPF` (§5.5 and the command table) but its
  screenshots and the p.13 example send `SMPR` and get `ACK+SMPF` back. We use
  `SMPF`.

**Frame format** (§5.8, with the defaults: 6 channels, 4 bytes per value, 1
sample per package, SUM check):

| Bytes | Field | Notes |
|---|---|---|
| 0–1 | header | `0xAA 0x55` |
| 2–3 | PackageLength | big-endian, must be 27 (`2 + 6*4*1 + 1`) |
| 4–5 | PackageNo | big-endian, 0 to 65535, then wraps |
| 6–29 | data | 6 × float32 little-endian, engineering units (N, N·m) |
| 30 | SUM | `sum(bytes[6:30]) & 0xFF` |

The checksum rule is not spelled out in the manual. It was derived from, and
checked against, both example frames in the manual (p.13 and p.24); those two
frames become test vectors.

The number of samples per package (DNpCH) cannot be set with any documented
command, so we keep the default of 1 and batch on our side by reading the socket
in large chunks.

**Parser.** `M8128FrameParser` is pure (no socket): `feed(chunk) -> list[Frame]`
with `Frame(seq, values)`. An incomplete frame stays buffered until the next
`feed`. Behaviour:

```mermaid
stateDiagram-v2
    [*] --> SeekAA
    SeekAA --> SeekAA: other byte (discarded)
    SeekAA --> Seek55: 0xAA
    Seek55 --> Seek55: 0xAA
    Seek55 --> SeekAA: other byte
    Seek55 --> Length: 0x55
    Length --> SeekAA: length != 27 (resync)
    Length --> Body: length == 27
    Body --> Check: 27 bytes buffered
    Check --> SeekAA: SUM ok, emit Frame
    Check --> SeekAA: SUM bad, count error (resync)
```

- On a rejected frame, scanning restarts at the byte **after** the rejected
  `0xAA`, so a real header hidden inside garbage is not skipped.
- Counters: `frames_ok`, `checksum_errors`, `length_errors`, `bytes_discarded`.
- Implementation detail: the header scan uses `bytearray.find(b"\xAA\x55")` and
  `struct.unpack_from` rather than a per-byte Python loop; the states above
  define the behaviour the tests check.

The socket is read with `recv(4096)` (about 130 frames). The 2 s socket timeout
stays: no data for 2 s ends the connection with `connection_failed`.

**Sequence numbers.** A `SequenceTracker` turns PackageNo into a timeline:

- Unwrapping: `delta = (seq - prev) % 65536`. `delta == 0` is a duplicate and is
  dropped; otherwise `delta - 1` packets were missed.
- **Timestamp**: `t = (unwrapped_seq - first_seq) / LOADCELL_SAMPLE_RATE_HZ`, so
  the first packet is at `t = 0` and missed packets leave a gap instead of
  shifting later samples. This is device time; it is not synchronized with the
  robot or the PC clock.
- **`missed_packets_per_s`**: missed packets over the last full second of device
  time, updated each time a second of sequence numbers has elapsed. Cumulative
  `packets_received` and `packets_missed` are also kept. These are worker
  attributes only for now; a debug display can show them later.
- Limit: a gap of 65536 packets or more (65 s at 1 kHz) cannot be detected, but
  such a stall already ends the connection through the 2 s socket timeout.

### 2.5 Loadcell processing and recording

- `LoadcellWorker` gets a `WrenchProcessor` and reads the robot state source.
  Per frame: `process(frame.values, robot_state().pose)` → record → update the
  running mean → publish `self.latest = WrenchState(t, seq, n, raw, raw_mean, wrench)`
  → `display_queue.append((t, wrench))`. `reading_updated` is removed.
- `WrenchState` fields: `t` device time (2.4), `seq` PackageNo, `n` samples
  received since connect, `raw` the decoded frame, `raw_mean` the mean of the
  last 1000 raw samples (`None` until 1000 have arrived), `wrench` the
  processed value shown and recorded.
- The running mean is a fixed `(1000, 6)` numpy ring buffer plus a running sum,
  fully re-summed every 1000 samples so rounding errors cannot accumulate. It
  lives on the loadcell thread only; readers get the value through the
  immutable snapshot, so no buffer is shared between threads.
- **`CompensationConfig`** (immutable): `R_lc_to_tcp`, `empty`, `payload`, `cog`,
  `settings`, `active`. The GUI builds a new one and swaps it in whole
  (`MainWindow._update_compensation(**changes)` builds it with
  `dataclasses.replace` and assigns `worker.compensation`), so the worker never
  sees a partly updated calibration. Each calibration pass emits a
  `CalibrationResult(R_lc_to_tcp, model)`; the rotation identified by the empty
  pass is used by the payload pass and stored in the config, which removes the
  mutable global `config.R_LC_TO_TCP` (now the constant `DEFAULT_R_LC_TO_TCP`,
  used before the first calibration; a test fixture checks it is never
  modified). `estimer_biais_et_gravite` takes the rotation as an argument.
- Starting a new calibration suspends the compensation (`active=False`,
  `payload=None`) when the empty pass completes, and the end of the payload
  pass reactivates it. Before, the new empty model was mixed with the previous
  payload model in between.
- Recording: `start_recording(recorder)` / `stop_recording()` hand the request
  to the worker under a lock; the worker applies requests between two socket
  reads and on exit. The file is **opened on the GUI thread**, so an error
  (bad path, permissions) is shown at once, then written and closed only on the
  worker thread. Once `run()` has ended, `start_recording` returns False and
  the window shows "Loadcell non connectée". A loadcell failure or a reconnect
  also ends the recording in the UI (before, the file stayed open with no
  rows). Each row pairs the sample with the latest robot state when the
  sample is processed.
- **CSV timestamps (decides Q4).** Today `timestamp` is `perf_counter_ns()`
  taken when the GUI thread processes the sample, so it is late and jittery
  when the event queue backs up. New columns:
  - `timestamp`: **device time** in integer ns,
    `(unwrapped_seq - first_seq) * 1_000_000` (2.4). Exactly 1 ms apart,
    missed packets leave a gap, strictly increasing. Same name and unit as
    today, so `analyses.py` (`_temps_depuis_timestamp`, `dt_robot`) works
    unchanged.
  - `pc_time_ns`: `perf_counter_ns()` at receipt on the loadcell thread, taken
    once per `recv()` (the frames of one chunk arrived together), last column. It
    keeps a PC time reference for relating rows to the robot data, and lets the
    drift between the box's clock and the PC's (typically tens of ppm, roughly
    0.1–0.2 s per hour) and the processing delay be measured afterwards.
  - The robot columns are still the latest `RobotState` when the sample is
    processed, so the force/pose pairing keeps the PC-side jitter (a few ms).
    Matching by time would be a separate feature.
  - `analyses.py` selects columns by name, so the extra column does not break
    it.
- **The "tare" becomes what it really is: a switch.** Today
  `tare_from_last_reading()` stores a raw packet that nothing ever subtracts;
  its only effect is `compensation_active = any(tare)`, set automatically when
  the calibration finishes (`main_window.py:306`). The stored reading and
  `tare_from_last_reading()` are replaced by `CompensationConfig.active`, set at
  the same moment. Behaviour is unchanged; no manual tare feature is added.
- **The "High Hz" checkbox is removed.** The CSV always gets every sample
  (1000 rows/s); the 100 Hz rate limiter in `CsvRecorder` and the
  `high_frequency` flag go away. This also fixes the offline analysis:
  `analyses.low_pass_filter` assumes `fs = 1000`, so on 100 Hz recordings its
  5 Hz cutoff was effectively 0.5 Hz.
- **CSV precision: 9 significant digits.** `csv.writer` has no float format
  option (it writes `repr()`, up to 17 digits), so `CsvRecorder` formats each
  float with `f"{v:.9g}"` before `writerow`; the two time columns stay
  integers. 9 digits is the minimum that guarantees a float32 value reads back
  exactly, so the raw loadcell data loses nothing; the compensated wrench
  (computed in float64) keeps far more precision than the sensor's resolution
  (1/5000 to 1/10000 of full scale). The robot columns get the same format
  (about 1 nm on a 0.8 m pose coordinate). File size: about 0.9 GB per hour of
  recording, against about 1.3 GB with `repr()`. The byte-identical comparison
  with the legacy CSV in `test_loadcell_processing.py` becomes a numeric
  comparison at that precision.

### 2.6 Display queue

- `display_queue = deque(maxlen=2 * LOADCELL_SAMPLE_RATE_HZ)`, entries
  `(t, wrench)`. The loadcell thread only appends and never blocks.
- The UI timer drains it every 40 ms (about 40 entries at 1 kHz). If the GUI
  stalls for more than 2 s, the oldest display samples are dropped; recording
  and sequences are unaffected.
- No batching on the producer side: an append costs about 100 ns. The GUI side
  turns each drain into one numpy array, which is the batch.

### 2.7 UI timer and live display

- One `ui_timer` at 40 ms (25 Hz) replaces `gui_timer` (80 ms) and
  `interface_timer` (40 ms). `health_timer` (200 ms) stays separate.
- Robot display: the visible page's `update_state(latest.pose, latest.joints)`,
  as today. These handlers only update widgets and send no robot commands
  (checked), so a slow plot cannot delay a command.
- Loadcell display, each tick:
  1. Drain the deque into an `(n, 7)` array (`t` + 6 channels).
  2. If the filter is on, apply the same first-order 5 Hz low-pass as today,
     written as an IIR on the batch: `lfilter([α], [1, α - 1], x, axis=0, zi=state)`,
     with `α` computed from the true sample rate. The filter state carries over
     between ticks and resets when the filter is toggled. Fixes bug 6.
  3. Append to a numpy ring buffer of **10 s** (10 000 samples × 6 channels plus
     `t`), which replaces `TrailHistory`. The x-axis is `t` in seconds.
  4. If the Loadcell page is visible: `setData` per channel. What is drawn
     depends on the display filter:
     - **Filter on** (default): 500 points per curve, each the mean of 20
       samples (`block_mean`, vectorised with `np.add.reduceat`), drawn with
       2 px pens and no antialiasing. 500 points over 10 s is 10 points per
       period at the 5 Hz cutoff, enough for the slow, near-steady signals of
       wind-tunnel runs. The mean also acts as an anti-aliasing filter: a
       first-order low-pass still passes about 20 % at 25 Hz, which plain
       decimation would fold into slow false wiggles. Blocks are aligned on
       the absolute sample index (`SampleRing.total`), so a complete block
       keeps its value as the window scrolls instead of shimmering.
     - **Filter off**: every sample, 1 px antialiased pens, so short spikes
       stay visible.
     In both modes the curves use `setDownsampling(auto=True, method="peak")`
     and `setClipToView(True)`,
     set after `plot()` because `PlotItem.addItem` overwrites both on every
     item it adds. pyqtgraph's `autoDownsampleFactor` defaults to 5 samples
     per pixel, which removes nothing for 10 000 samples on a ~1500 px plot,
     so the page sets it to 1: one block per pixel, drawn by its min and max
     (about 2 points per pixel, peaks kept; no effect on the 500 means).
     There is no setter for it in
     0.14; it is written to `curve.opts`. When hidden, the buffer and the
     filter still advance but nothing is drawn.
     2 px and antialiasing cannot be combined: antialiasing turns off
     pyqtgraph's fast thick-line path, and even 500 points then cost 53–73 ms.
     The x-axis is fixed from −10 to 0 s, time relative to the newest
     sample, and mouse panning in x is off. A scrolling axis is rebuilt by
     pyqtgraph on every refresh, ticks, labels and vertical grid lines; a
     fixed one is not (about 15 % of a refresh).
     The plot is redrawn every other UI tick, every 80 ms (12.5 Hz, the
     rate of the original version, whose 80 ms timer was commented "25 Hz");
     the labels and the robot display stay at 25 Hz. The lab PC is the dev
     laptop, and on its maximized page (2206 × 1347 plot) one software
     repaint is dominated by fixed costs: the empty plot about 30 %, the grid
     about 25 %, the six curves about 45 %. An OpenGL viewport saved only
     about 20 %; caching the axes as pixmaps made it worse while the grid
     is shown.
     Measured back to back with the original version (laptop speed varies
     up to 2× between runs, so compare rows, not runs), one redraw takes:

     | Chart | Per redraw | Redraws/s | GUI thread |
     |---|---|---|---|
     | Original (500 points, 2 px, scrolling axis) | 36–41 ms | 12.5 | about 50 % |
     | Filter on (500 means, 2 px, fixed axis) | 35–40 ms | 12.5 | about 45–50 % |
     | Filter off (every sample, 1 px antialiased) | 54–60 ms | 12.5 | about 70 % |

     A tick that overruns only delays the next one; no sample is lost.
     Removing the grid would save about another 25 % if needed.
     Bare-plot measurements on the same PC
     (1600 × 700 plot, six 10 s curves; ±30 % between runs), one refresh
     (`setData` and repaint):

     | Pen | 5 Hz filtered | Filter off (noisy) |
     |---|---|---|
     | 1 px, no downsampling (pyqtgraph default) | 7–9 ms | 10–28 ms |
     | 1 px, factor 1 | 6–7 ms | 7 ms |
     | 1 px, factor 1, antialiased (chosen, filter off) | 6–7 ms | 10 ms |
     | 2 px, 500 means, no antialiasing (chosen, filter on) | 7.6–14 ms | — |
     | 2 px, no downsampling | 85–90 ms | 125–195 ms |
     | 2 px, factor 1 | 32–54 ms | 96–110 ms |

     A 2 px pen does not fit the 40 ms tick with six curves; one curve alone
     costs about 15 ms, which is why "10k points at 25 Hz with 2 px" works in
     most examples. Already in 0.14 and not enough: the segmented thick-line
     mode (pyqtgraph #2011), the QPolygonF path (#1796), `skipFiniteCheck`,
     `connect="all"`, flat caps. Downsampling harder (factor 0.5 or less)
     fits only with the filter on, and from 0.25 the curves turn into visible
     staircases. The ring and the filter reset when the loadcell reconnects,
     since device time restarts at 0.
  5. Labels show the last sample of the batch.
- The plot now has its own rate (every other tick, see 4); the robot display
  and the labels keep the 25 Hz tick.

### 2.8 RTDE command access

- All `rtde_c` calls go through `rtde_lock`, including the ones currently made
  from the GUI thread (`health_timer`, `setTcp`, `teachMode`).
- The GUI never waits on the lock for a long time: moves are asynchronous, and
  sequences release the lock while waiting, which the harness already checks.
- Implementation: on the GUI thread every call goes through
  `MainWindow._rtde_locked(timeout_s)`, which acquires the lock for at most
  `RTDE_LOCK_TIMEOUT_S` (1 s) and otherwise raises `RobotBusy`, so a stuck
  call elsewhere can never freeze the window. The 200 ms health check does
  not wait at all (`timeout_s=0`): if the lock is busy it skips that tick.
  User actions (freehand, TCP, IK) report "Robot occupé" instead;
  disconnecting on connection loss or on close waits up to 2 s. Jog commands
  capture `rtde_c` when they are built, since `ActionWorker` runs them later.
- `_check_velocity_safety` (cut the jog velocity near a joint limit) was not
  called anywhere: its call was already commented out before this work. It has
  since been deleted; the controller's own joint limits still apply.

### 2.9 Implementation plan

The work is a series of **standalone merges into `main`**. Each one:

- leaves the app fully working: no half-migrated interface, no feature
  temporarily broken. Where an old interface is still needed by a later merge,
  it stays until that merge removes it;
- is one commit on the `perf-issues` branch, in the order below, so the history
  stays linear; `main` is fast-forwarded when the work is done (or to any
  intermediate commit, for example after merge 1). A problem found later is
  fixed in a new commit, not by rewriting history;
- passes the full suite and removes the `xfail` markers of the bugs it fixes;
- has a short hardware check list, run in the lab before merging.

| # | Merge | Depends on | Fixes | Hardware check |
|---|---|---|---|---|
| 0 | Commits already on `perf-issues`: tests, `compensation.py`, `loadcell_processing.py`, rotvec fix, fake-robot harness, this document | – | rotvec near π | quick smoke test: connect, jog, loadcell display, record |
| 1 | **Quick relief**: pace `RTDEReceiveWorker` on the controller timestamp (one publication per RTDE packet); disconnect a sequence's `on_tcp` / `on_reading` when it finishes | 0 | most of the slowness (1.4 items 1 and 3) | jog, calibration, inertia; GUI stays responsive afterwards |
| 2 | `RobotState` published as `latest`; one 40 ms `ui_timer` replaces `gui_timer` and `interface_timer`; `MainWindow.pose/joints/speed` and `_on_rtde_data` removed. `data_updated` is still emitted (at the paced rate) for the sequences | 1 | – | jog page and trajectory page display, loadcell display |
| 3 | Sequences take state sources; `wait_until_stopped` (async finished, `isSteady`, settle, 50 ms poll); `interruptible_sleep`; no start in teach mode; `data_updated` and `on_*` removed. The calibration's loadcell source is a temporary adapter on `MainWindow` (latest raw reading from `reading_updated`) | 2 | 1.4 item 2, bugs 1–5 | **robot moves**: full calibration (both passes), inertia, aero; interrupt each; refusal in freehand |
| 4 | M8128 protocol: `M8128FrameParser`, `SequenceTracker`, SMPF query (write only on mismatch), STOP on disconnect. `reading_updated(tuple)` is unchanged, so nothing else notices | 0 | stream robustness, sample rate | connect / disconnect / reconnect; SMPF spelling and replies; `missed_packets_per_s` near 0 |
| 5 | Loadcell processing and recording on the worker; `CompensationConfig` (with `active` replacing the tare); `WrenchState` as `latest`; `reading_updated` and the global `config.R_LC_TO_TCP` removed; the calibration adapter from 3 replaced by `worker.latest`. Display reads `latest` at the timer rate, as today | 3, 4 | 1.4 item 4 | calibration then compensated display; recording during inertia |
| 6 | CSV: every sample, `.9g`, device `timestamp` + `pc_time_ns`; "High Hz" checkbox removed | 5 | offline filter on 100 Hz files | record, then run `analyses.py` on the file |
| 7 | Calibration samples: 1 s mean (`raw_mean`) per pose | 5 | calibration precision | calibration; compare identified parameters with a previous run |
| 8 | Display queue, batch filter at the true rate, 10 s ring buffer, all-samples plot | 5 | bug 6 | plot during inertia, filter toggle, CPU use |
| 9 | `rtde_c` lock discipline in the GUI thread | 0 | 1.5 | freehand toggle, TCP selection, connection-loss detection |

Order: 0 and 1 first, since together they deliver most of the visible
improvement with little risk. Then 2 → 3 and, independently, 4; then 5; then 6,
7 and 8 in any order. 9 can go at any point.

Merge 1's disconnection of sequence slots is temporary (merge 3 removes those
slots altogether), but it is a few lines and lets the users get the relief
without waiting for the larger merges.

**Test strategy**

- Existing tests stay as the safety net. Only `SequenceHarness._deliver_state`
  (and the `FakeRobot` side of it) changes, in merge 3.
- When a bug is fixed, its `xfail` marker is removed. Strict mode makes a fixed
  bug fail the suite until the marker comes off, so no fix goes unnoticed.
- **Parser**: the manual's two frames as vectors; a stream split at every
  possible byte boundary; garbage before, between and inside frames; a corrupted
  checksum followed by a valid frame; a fake `AA 55` inside the data; a wrong
  length.
- **Sequence tracker**: timestamps from 0, a gap, the 65535 → 0 wrap, a
  duplicate, the missed-per-second window.
- **Session**: a fake M8128 on a `socket.socketpair()`: box already at 1000
  (STOP, query, GSD; no write), box at another rate (STOP, query, write, query,
  GSD), a write that does not take or a missing reply fails the connection,
  STOP on disconnect.
- **Running mean**: matches `np.mean` over the last 1000 samples, `None` before
  1000, no drift over a long run.
- **Calibration averaging**: the fake loadcell adds noise; the harness checks
  that each pose uses samples taken only after the settle, and that the
  identified parameters are closer to the truth than with single packets.
- **CSV**: `.9g` formatting round-trips float32 exactly, one row per sample,
  `timestamp` from the sequence number (gap after a missed packet),
  `pc_time_ns` present, still readable by `analyses.py`.
- **Display filter**: the batch `lfilter` matches `FirstOrderLowPass` sample by
  sample at the same rate, across batch boundaries.
- New **load test**: fake workers producing at full speed (robot 500 Hz,
  loadcell 1 kHz) while counting callbacks per second executed on the GUI
  thread. Target: bounded by the timer rates (tens per second), independent of
  the data rates. Added in merge 1, run first on the unchanged code to record the baseline.

### 2.10 Decisions

| Question | Decision |
|---|---|
| Q1 Thread-safe sharing | Latest-value snapshots for robot state and the latest loadcell sample; a bounded deque for the loadcell display stream; one 25 Hz UI timer for all display updates (2.1, 2.6, 2.7) |
| Q3 Live plot | Every sample, 10 s window, pyqtgraph peak downsampling (2.7) |
| Q6 Loadcell rate | 1000 Hz, fixed; queried on every connect, written and re-queried only on a mismatch (2.4) |
| CSV rate | Every sample (1000 rows/s); "High Hz" checkbox removed (2.5) |
| CSV precision | 9 significant digits (`.9g`) for all float columns (2.5) |
| Q4 CSV timestamps | `timestamp` = device time from the sequence number (integer ns), plus a `pc_time_ns` column (2.5) |
| Calibration samples | Mean of 1000 raw samples per pose, taken after the settle (2.3) |
| Tare | Unchanged behaviour, expressed as `CompensationConfig.active`; no manual tare (2.5) |
| Q2 "At rest" criterion | Async operation finished (`getAsyncOperationProgressEx`), then `isSteady()`, then the 300 ms settle; poll every 50 ms; no sequence start in teach mode (2.3) |
| Q5 Bug 4 timing | Fixed in merge 3 by the Q2 criterion (2.3) |
| Q6 Robot | **UR5e** (e-Series), PolyScope **5.11.5**: RTDE receive stays at 500 Hz, `isSteady()` and `getAsyncOperationProgressEx()` are available, no fallback needed |

### 2.11 Open questions

None. All questions from the first draft are decided above.
