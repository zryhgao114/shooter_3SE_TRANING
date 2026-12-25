# Safety protection and dial CAN3 migration

## Verification status

| Level | Result |
| --- | --- |
| Source changes | Implemented, including the CubeMX `.ioc` settings and both Keil source lists |
| Static checks | Scoped `git diff --check` passed; topology, peripheral timing, pin mapping, startup call and IRQ handlers inspected |
| Host tests | Earlier launcher, CAN, safety and collection/bench results are recorded below; not rerun after Python runner removal |
| Studio host suite | Earlier host stub failure for `huart7` remains historical; no current host runner is provided |
| Configured ARMCLANG 6.24 Keil build | Fresh staged-file export rebuilt and linked successfully, 0 errors and 0 warnings; AXF and HEX generated |
| Configured ARMCLANG 6.24 CMSIS build | Rebuild passed, 1 succeeded and 0 failed; tool-version and legacy-assembler notices remain |
| Alternate ARMCLANG 6.19 build | Earlier temporary-copy result only; not the current default toolchain |
| Physical robot | Not tested; no firmware was flashed |

The repository selects ARMCLANG 6.24. Both current builds used an export containing
only staged files, without the original build outputs or machine-specific tool
paths. Source/documentation merge markers were resolved; generated build outputs
were removed from Git tracking and preserved locally. The Studio host stub
limitation does not prevent the firmware build, which uses the real UART headers.

## Safety behavior

- Friction-wheel stalls and dial overspeed latch a shooter-domain fault. All
  three friction wheels stop together using bounded braking current, and the
  dial receives its disable frame. A shooter-only fault does not release Pitch.
- Pitch overspeed, stall or feedback-loss faults, CAN2 faults, and remote loss
  stop the whole vehicle domain. The existing remote-offline branch reports
  LOCKED; when the remote returns, the retained fault requires manual reset.
- CAN1/CAN3 communication faults stop the shooter domain. CAN2 communication
  faults stop the vehicle domain. Yaw feedback is not monitored by Safety.
  Legacy Yaw code remains for compatibility.
- Clean feedback, a cleared motor `protect` field, restored communication or
  elapsed time cannot clear the Safety latch.
- Reset requires an online remote, both switches UP, B observed released in
  that position, then a new B press. B held before or during entry does not count.
- Reset rechecks previously observed feedback links, pending motor faults,
  DM motor error codes, bus-off status and transmit failure counts.
  A fault reported during that check prevents clearing.
- Successful reset enters LOCKED, not READY/PUSH/LOAD. Existing remote arming
  is still required. If an armed input remains asserted at reset, Safety waits
  until it observes `armed == 0` before accepting subsequent arming.
- Feedback timeout is 50 ms after a link has first been observed. Transmit
  failure threshold is 20 consecutive queue failures or 20 consecutive HAL TX
  submission failures on a bus. A success resets that counter, not the latch.
  Reaching the threshold latches immediately, even if a later success occurs
  before the next decision cycle.
- Bus-off recovery cancels hardware TX requests and drains queued commands for
  the recovering bus through its queue set. Restarting communication does not
  clear the fault or restore motion.

### Explicit limitations

- Dial mechanical stall detection remains **unimplemented**. Dial overspeed
  detection remains active; motor-reported errors at or above `0x8` block reset.
- Absolute Pitch-angle limits are disabled. The Pitch-range fault bit is reserved
  but is not asserted by the current firmware.
- Never-observed links are not treated as lost. CAN faults are latched after
  that bus has first established feedback, retaining the existing motor power-up
  behavior. This is not a startup presence interlock.
- A successful HAL TX submission means accepted into the controller FIFO, not
  that the motor acknowledged or executed it. Feedback monitoring and bus-off
  monitoring provide separate checks.
- Braking effectiveness, electrical timing, fault-stop latency and CAN recovery
  behavior still require physical measurements.

## Bus topology

| Bus | Before | After | Wire protocol |
| --- | --- | --- | --- |
| CAN1 / FDCAN1 | Three friction wheels plus legacy Yaw | Unchanged | Classic CAN, 1 Mbps |
| CAN2 / FDCAN2 | Pitch DM4310 plus dial DM4310 | Pitch only | Classic CAN, 1 Mbps |
| CAN3 / FDCAN3 | Peripheral initialized but unused by the application | Dial DM4310 | CAN-FD, 1 Mbps nominal / 5 Mbps data, BRS enabled |

IDs and payloads are unchanged:

| Device | TX | RX | Payload |
| --- | --- | --- | --- |
| Friction wheels | `0x200` | `0x201`–`0x203` | Three signed big-endian current commands |
| Pitch | `0x06` | `0x16` | MIT control / MIT feedback |
| Dial | `0x108` (`0x100 + 0x08`) | `0x18` | Little-endian position float + velocity float / MIT feedback |

The existing Pitch Master-ID fallback remains on CAN2. CAN3 accepts the exact
dial feedback ID. CAN1/CAN2 TX headers remain classic with BRS off; only CAN3
uses `FDCAN_FD_CAN` and `FDCAN_BRS_ON`.

## Clock and timing

The configured HSE is 24 MHz. PLL1 uses M=2, N=40 and Q=4:

`FDCAN kernel clock = (24 MHz / 2) * 40 / 4 = 120 MHz`.

| Phase | Prescaler | SEG1 | SEG2 | SJW | Total time quanta | Bit rate | Sample point |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Nominal | 3 | 29 | 10 | 1 | 40 | 120 MHz / (3 * 40) = 1 Mbps | 75% |
| Data | 1 | 17 | 6 | 3 | 24 | 120 MHz / (1 * 24) = 5 Mbps | 75% |

CAN3 uses PD12 RX and PD13 TX, AF5, very-high GPIO speed. Automatic
retransmission is disabled. Message RAM offset remains `0x812`, with two
standard-filter slots, 32 RX FIFO1 elements, 32 TX FIFO elements and four TX-event
elements. Payload element size remains eight bytes.

These are source-derived values, not oscilloscope or CAN-analyzer measurements.
The motor firmware and physical CAN-FD transceiver must support the same settings.

## TX and RX paths

TX:

`Shoot_Run -> DM4310 control/enable/disable -> CAN_Instance[2].tx_queue`
`-> CAN_Tx -> Send_Data(&hfdcan3, ...) -> FD+BRS HAL header -> FDCAN3`.

Queue enqueue and HAL submission results feed Safety separately.

RX:

`FDCAN3 -> filter 0x18 -> FIFO1 -> HAL FDCAN IRQ handler`
`-> HAL_FDCAN_RxFifo1Callback -> Can3Received_infoHandle`
`-> DM4310Motor_ParaHandle`.

CAN2's callback dispatches Pitch separately. Existing control payload packing,
dial position wrapping, and LOAD/PUSH sequencing remain unchanged. Existing
launcher tests continue to exercise those real application paths.

## Changed source and test files

Paths below are relative to the repository root.

- `Shooter/Application/Safety/safety.c`, `safety.h`: unified latch, domains,
  reset checks, feedback monitoring and CAN fault reports.
- `Shooter/Hardware/DJI3508/DJI3508.c`, `.h`: latched stall protection and
  checked TX queue results.
- `Shooter/Hardware/DM4310/DM4310.c`, `.h`: latched dial overspeed, CAN3 selection,
  checked TX queue results and documented missing stall detection.
- `Shooter/Hardware/DM4310/DM4310_pitch.c`, `.h`: latched Pitch protection and
  checked TX queue results.
- `Shooter/Hardware/CAN/can.c`, `.h`: third bus/queue/filter/RX dispatch,
  per-controller TX format, submission checks and bus-off handling.
- `Shooter/Core/Src/fdcan.c`, `Shooter/dm_mcV610.ioc`: CAN3 FD+BRS timing and GPIO
  speed. Existing FDCAN3 startup call and IRQ handlers did not need changes.
- `Shooter/Application/system.h`: CAN3 bus index.
- `Shooter/Application/StateMachine/statemachine.c`: domain-specific stop and
  manual-reset/rearm integration.
- `Shooter/Application/StateMachine/ShooterState/Shooter_state.c`: safety stop,
  dial-disable gating and braking sign in raw current/speed coordinates.
- `Shooter/Application/StateMachine/GymbaState/Gymba_state.c`: Pitch range latch
  and vehicle-domain release.
- `Shooter/Task/Task_Decision/task_decision.c`, `Shooter/Task/task_init.c`:
  Safety initialization and decision-cycle integration.
- `Shooter/Data_Collect/Data_Collect.c`: topology comments; generic bus loops
  continue to use `CAN_COUNT`.
- `Shooter/MDK-ARM/dm_mcV610.uvprojx`, `dm_mcV610.cproject.yml`: Safety source
  and include directory.
- `tests/run_launcher_tests.py`, `test_launcher.c`: host stubs, three-bus
  assertions and latch semantics.
- `tests/run_can_tests.py`, `test_can.c`: real CAN driver routing, format,
  failure reporting, malformed-frame rejection and stale-queue recovery checks.
- `tests/run_safety_tests.py`, `test_safety.c`: new safety scenarios.

Other pre-existing staged/merge changes are not part of this file list.

## Historical test evidence

The Python test runners referenced above have since been removed. The following
results describe the earlier validation run, not a rerun of the current tree.
The C/C++ test sources remain, but there is no standalone host-test runner in
this repository. See the root README for the current firmware build procedure.

- Launcher: all 16 test groups passed, including LOAD timing, PUSH step/gap
  sequencing, unchanged payloads, position wrapping, three-bus routing and
  no-Yaw-feedback isolation.
- CAN: passed three-bus initialization, filter/controller isolation, short and
  remote-frame rejection, FD+BRS header isolation, real CAN_Tx HAL failure
  reporting, bus-off latching and queued-command disposal.
- Safety: all 18 test groups passed:
  1. Each single friction-wheel stall latches its own fault.
  2. Recovery and runtime-field reset do not clear the latch.
  3. Whole shooter stops while Pitch remains active for a shooter-only fault.
  4. Dial overspeed latches.
  5. Pitch stall stops the vehicle domain.
  6. Dual-UP without B does not reset.
  7. B held when entering STOP does not reset.
  8. B pressed before STOP does not reset until released and pressed again.
  9. An active fault rejects reset; a rejected held press is not retried.
  10. Offline previously observed feedback rejects reset.
  11. STOP plus a clean fresh B edge clears the latch.
  12. Reset stays LOCKED, with both armed and already-disarmed inputs.
  13. Arming must be renewed.
  14. A subsequent fault latches again.
  15. Remote loss stays latched after reconnection.
  16. Queue/HAL failure thresholds, intervening successes, short failure bursts
      and bus-off recovery across all three buses.
  17. Pitch range and DM motor error reset blockers.
  18. A fault reported during reset is retained.
- Collection/bench: passed startup linkage, creation failure, excitation,
  completion and stop.
- Studio host suite failed at the known `huart7` declaration during that run.
  The test stub was left unchanged; merge markers were subsequently removed.

Alternate firmware rebuild output:

```text
Using Compiler 'V6.19'
Program Size: Code=111180 RO-data=1680 RW-data=5096 ZI-data=306264
"dm_mcV610\dm_mcV610.axf" - 0 Error(s), 0 Warning(s).
```

## Physical commissioning checklist, not yet performed

1. Remove projectiles, isolate the mechanism, provide an independent power stop,
   and support Pitch before testing release behavior.
2. Confirm the dial is physically on the CAN3 transceiver connected to
   PD12/PD13. Check transceiver FD rating, common ground, termination and motor
   FD+BRS firmware configuration.
3. With an FD-capable analyzer, confirm `0x108` is an eight-byte FD+BRS frame at
   1/5 Mbps, and `0x18` feedback reaches the dial counter. Confirm no dial
   commands remain on CAN2 and CAN1/CAN2 frames remain classic.
4. Confirm normal LOAD/PUSH behavior at restricted energy with the mechanism
   unloaded. Validate current polarity and bounded friction braking in both
   directions before running at normal speed.
5. Safely inject each supported fault or use a controlled test harness, observing
   Safety fault detail, state and actual output. Verify shooter-only faults
   retain Pitch support; support Pitch before vehicle-domain release tests.
6. Test B held before STOP, B held on entry, STOP without B, active-fault reset
   rejection and feedback/CAN-loss rejection. After clearing the condition,
   release B in STOP and press it again. Confirm LOCKED and no automatic motion.
7. Test each CAN bus disconnect/reconnect and remote disconnect/reconnect.
   Confirm bus recovery cannot replay old commands or clear the Safety latch.
8. Repeat the original arming sequence only after a successful manual reset.
   Confirm a second fault relatches and measure actual fault-stop latency.

Do not treat host tests or the alternate firmware build as physical safety
certification.
