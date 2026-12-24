# Drive the simulator and read logs from the command line

Two free outside tools (both MIT licensed) that let a person or an AI agent check robot code without
AdvantageScope or a window. Dan approved keeping both on December 24, 2026, after the trial in
[issue 104](https://github.com/MRT3216/MRT3216-2027-Testy/issues/104). The robot program does not use
them, and CI does not need them. Use the versions below; read what changed before moving to a newer one.

## wpilog2json 0.14.0: read a log

[wpilog2json](https://github.com/tervay/wpilog2json) prints a `.wpilog` file as JSON. It works now.

Install it with [Rust](https://rustup.rs/), from the exact version we tried:

```sh
cargo install --locked --git https://github.com/tervay/wpilog2json --rev 730a036637b1b7024921b496ef22ddb3f3dee1a5
```

Don't use its install script or `wpilog2json update`: both fetch the newest version instead of this one.

```sh
wpilog2json info match.wpilog                                        # every entry in the log
wpilog2json read match.wpilog -e '/DriverStation/Enabled'            # when it was enabled
wpilog2json read match.wpilog -e '*/SimTruePose' --every 1           # where the simulated robot went
wpilog2json stats match.wpilog -e '*Current*'                        # smallest, largest and average
```

- Checked on two Testy simulation logs and one short 2026 match log. Not tried on a full-size match
  log or on Windows.
- Testy writes no log file in simulation, only on the robot. The scratch branch
  `claude/project-thread-rkvw7a` shows the small change that adds one.
- Never commit a log to this repository. It is public.

## wpilib-simulator 1.0.1: drive the simulated robot

[wpilib-simulator](https://github.com/jonahsnider/wpilib-simulator) enables the simulated robot and moves
the sticks. It needs Node 22 or newer.

> **Wait for the WPILib beta.** On WPILib 2027 alpha 7, which `main` uses, every command hangs with no
> message: the tool waits for a `>autonomous` value that alpha 7 never sends. The same version worked
> unchanged on our 2027.1-1.0-beta branch.

Start the simulation with its WebSocket server on (`AW_SIM_SMOKE` turns it on; leave it unset for
AdvantageKit replay):

```sh
AW_SIM_SMOKE=1 ./gradlew run
```

Then, in a second terminal:

```sh
npx wpilib-simulator@1.0.1 status
npx wpilib-simulator@1.0.1 enable --mode teleoperated
npx wpilib-simulator@1.0.1 joystick 0 --axes 0,-0.5,0,0,0,0 --buttons 0,0,0,0,0,0,0,0,0,0 --povs centered
npx wpilib-simulator@1.0.1 joystick 0 --axes 0,0,0,0,0,0 --buttons 0,0,0,0,0,0,0,0,0,0 --povs centered
npx wpilib-simulator@1.0.1 disable
```

- The first `joystick` line pushes the left stick half forward and the second lets go. The robot stays
  enabled, and the stick stays where you put it, until you send another command.
- Only one program can connect at a time.
- Not tried: its MCP server, OpModes, Windows.
