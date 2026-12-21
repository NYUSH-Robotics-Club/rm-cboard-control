# Repository guidance

This is STM32F407 RoboMaster firmware. Read the relevant current document in
`docs/README.md` for the task at hand. `docs/project/PROJECT_MEMO.md` holds a
short list of durable constraints and open questions; consult it for control,
hardware, architecture, and release work. Do not load historical Git revisions
as current requirements.

- The current startup initializes hardware, then starts the static FreeRTOS control
  task in `runtime/rtos/`. Supported configurations are `infantry_standard` and
  `sentry_swerve`.
- Keep the dependency direction in `docs/architecture/overview.md`. Unknown CAN
  IDs, payloads, motor limits, geometry, and Jetson protocol details must stay
  explicitly unsupported until specified and validated.
- Keep actuator wire polarity, controller direction, encoder geometry, and
  coordinate-frame signs independent. For DJI, correct a verified reversed
  command polarity only through `protocol.dji.invert_command`.
- Preserve physical units across control paths. `PID_Calculate` integrates
  using elapsed seconds; verify the actual loop cadence and output units
  before transferring gains between controllers.
- The low-level baseline is frozen: `Inc/`, `Src/`, `Drivers/`, `Middlewares/`,
  `NYUSH_Infantry.ioc`, startup assembly, linker script, and
  `cmake/stm32cubemx/CMakeLists.txt`. Change these only when the user explicitly
  authorizes that scope. Earlier one-time exceptions do not carry forward.
- For behavior changes, run relevant host checks and build every affected
  configuration. Shared control, protocol, adapter, and timing changes require
  both `infantry_standard` and `sentry_swerve` builds. Never flash or move
  motors as an automatic check. Report host tests, compilation, board-image
  verification, and observed behavior separately.
- Before any authorized motion experiment, verify the intended board and
  matching ELF, independent stop authority, and live recording with advancing
  timestamps and valid feedback. Preserve the raw capture with image identity.
- Update a maintained document only when its current instructions or facts
  change. Keep dated logs and experiment narratives out of current guides; Git
  history preserves old investigations. Do not append a task diary to the memo.
- In changed upper-layer code, explain non-obvious units, ownership, and failure
  behavior. Avoid comments that merely restate the code.
