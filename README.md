# feetech-cli

![PyPI](https://img.shields.io/pypi/v/feetech-cli.svg)
![Python Versions](https://img.shields.io/pypi/pyversions/feetech-cli.svg)
[![Build Status](https://github.com/iory/feetech-cli/actions/workflows/test.yml/badge.svg?branch=main)](https://github.com/iory/feetech-cli/actions)

Command line tool to inspect and configure FEETECH STS/SMS/SCS serial bus
servos (STS3215 and friends) — change servo ids, bus speeds, modes and limits,
or watch a live status screen.

## Install

With [uv](https://docs.astral.sh/uv/), which installs the `feetech` command in its
own environment and on your path:

```console
$ uv tool install feetech-cli
```

or with pip:

```console
$ pip install feetech-cli
```

The package is also a Python library: `from feetech_cli import FeetechServoController`.

## Quick start

Plug in a USB servo adapter, give the servo its own power supply, then:

```console
$ feetech ports                    # which serial ports look like a servo bus
$ feetech scan                     # which servos answer (ids 1-16 by default)
$ feetech scan --all-baudrates     # ...when you do not know the bus speed
$ feetech                          # interactive status screen
```

The port and the bus speed are auto detected. Pass `--port` and `--baudrate`
to pin them.

No hardware handy? `--simulate` runs the whole interface against an in-process
servo bus (ids 1, 2 and 3), which is useful for trying the key bindings out:

```console
$ feetech --simulate
```

It only ever engages when you ask for it. A missing adapter or a silent bus
reports itself as such; it never quietly falls back to the simulator. The
screen header reads `--- SIMULATED SERVOS, NO HARDWARE ---` for as long as it
is running, so a simulation is never mistaken for a real bus.

## Supported servos

Servos are told apart by the `model_number` register, which `feetech scan`
prints. These models have been run against real hardware:

| Model number | Servo | Control table |
| --- | --- | --- |
| 777 | STS3215 | STS |
| 4618 | HLS3950M, HLS3960M | [HLS](#hls-series) |
| 5130 | HLS3915 | [HLS](#hls-series) |

Any other model is still read, through the STS table, but `scan` marks it
`(unverified)` and `scan` and `info` print a warning. A servo of another series
can answer with values that look plausible and mean something else. The
HLS3915 read through the STS table showed a "goal time" of 500 that was really
its current cap. The older SCS servos need `--scs` (see [SCS series](#scs-series)).

### Adding a servo

If your servo is not in the table, a pull request is welcome. Where to change:

- `VERIFIED_MODELS` in [`feetech_cli/registers.py`](feetech_cli/registers.py):
  the model number and the servo's name. This is all a servo that uses the STS
  table needs.
- `HLS_MODEL_NUMBERS` in the same file, when the servo is an HLS series one.
- `CURRENT_MA_PER_COUNT` in the same file, when you have a document that gives
  the scale of `present_current`, and says whether it is phase or supply
  current (see [Reading present_current](#reading-present_current)). Without
  one the raw count is shown.
- A series with a control table of its own: build the table next to
  `HLS_CONTROL_TABLE`, add a profile next to `HLS_SERVO` in
  [`feetech_cli/devices.py`](feetech_cli/devices.py), and pick it in
  `servo_profile_for_model` there.

Please put in the pull request what the servo printed for:

```console
$ feetech scan
$ feetech info <id> --all
$ feetech selftest <id>        # the servo will move
```

and a link to the source for any register meaning or scale you add.

## Changing a servo id

New STS3215 servos all leave the factory as **id 1 at 1 Mbps**. Every servo on
a bus needs its own id, so a robot with several servos starts with giving each
one a different id — **one servo at a time**.

### Walkthrough: numbering a batch of new servos

1. **Connect exactly one servo** to the USB adapter, and power the adapter
   from its own supply. USB alone does not power a servo.

2. Check that it answers, and at which id:

   ```console
   $ feetech scan
   Found 1 servo(s) on /dev/ttyUSB0 at 1.00Mbps:
     id   1  model   777  position  2048 (+0.0 deg)  12.1V  35C
   ```

3. Give it its new id. Numbering three servos 1, 2 and 3, the first one can
   keep id 1; the second becomes 2:

   ```console
   $ feetech set-id 1 2
   Change servo 1 to id 2? This writes the servo EEPROM. [y/N] y
   Servo 1 is now id 2.
   ```

   The id is stored in EEPROM, so it survives a power cycle.

4. **Label the servo** with its new id (a piece of masking tape is enough).
   Once they are mixed up, the only way to tell them apart again is to connect
   them one by one.

5. Unplug it, connect the next new servo, and repeat from step 2 with the
   next id (`feetech set-id 1 3` for the third).

6. With every servo numbered, daisy-chain them all and check the whole set
   answers:

   ```console
   $ feetech scan
   Found 3 servo(s) on /dev/ttyUSB0 at 1.00Mbps:
     id   1  model   777  position  2048 (+0.0 deg)  12.1V  35C
     id   2  model   777  position  2048 (+0.0 deg)  12.1V  35C
     id   3  model   777  position  2048 (+0.0 deg)  12.1V  35C
   ```

**Why one at a time.** Two new servos on the same bus both answer to id 1.
Their replies collide, and a write addressed to id 1 reaches both of them:
`set-id 1 2` would renumber both servos to 2, and the check that follows
would find "a servo at id 2" and report success. `set-id` cannot tell one
servo at an id from two, so keeping a single unnumbered servo on the bus is
up to you.

If that has already happened, or the servos cannot be reached to connect them
one by one, see [the next section](#servos-that-are-already-wired-up-with-the-same-id).

If `scan` finds nothing, the servo may have been set to another bus speed
before. `feetech scan --all-baudrates` tries every speed. Servos with an id
above 16 need `--max-id 253` to be found by `scan`.

Commands that name an id (`info 19`, `read 19 ...`, `set-id 19 3`, ...) also
probe that id while they look for the bus speed, so they work without
`--baudrate` or `--max-id` even when the id is outside 1-16.

### Servos that are already wired up with the same id

When the servos cannot be unplugged — they are inside an assembled robot, or
nobody is there to do it — `separate-ids` tells them apart over the bus:

```console
$ feetech separate-ids --count 3
Separate the servos that share id 1? This switches their torque off, moves them to another bus speed and back, and writes their EEPROM. [y/N] y
Servos at id 1 answer at 1.00Mbps.
ids set aside: 1, 2, 3
round 4: 15.6 us pulse, id 1 -> 2: shared: 2
round 5: 15.2 us pulse, id 2 -> 1: 1 single (1), shared: 2
round 6: 15.2 us pulse, id 2 -> 3: 3 single (1, 2, 3)
done after 6 rounds
3 servos now have their own ids: 1, 2, 3.
Which servo got which id was left to chance; `feetech scan` lists them.
```

`feetech separate-ids 5` names another shared id, `--ids 11 12 13` the ids
to hand out. Ids another device already answers to are left alone.

**Say how many servos there are.** With `--count` the command goes on until
that many ids hold one servo each. Without it, it stops when no id looks
shared any more, tells apart at most 31 servos, and takes longer, because it
then has to test every id for a second servo it cannot see (below).

**How it works.** Servos at one id receive the same packets, so no ordinary
instruction reaches one of them alone. What differs is the moment each servo
samples the line. The header byte `0xFF` is nothing but a start bit, one bit
time of low. `separate-ids` moves the servos to 38400 baud, where a bit lasts
26 µs, and sends an id change whose first `0xFF` is a shorter low pulse,
drawn by one byte at a faster speed. A servo that takes the pulse as a byte
sees a complete packet and changes its id; one that does not sees half a
header and drops it. The rest of the packet goes out as ordinary bytes, which
works because the servo's parser does not time out between bytes.

Whether a servo takes the pulse is chance, and the same chance for every
servo. Measured one servo at a time, 50 pulses per width, on three HLS3950M:

| pulse | id 1 | id 2 | id 3 |
| --- | --- | --- | --- |
| 14.0 µs | 0 % | 0 % | 0 % |
| 15.2 µs | 22 % | 28 % | 28 % |
| 15.6 µs | 60 % | 50 % | 52 % |
| 16.0 µs | 78 % | 70 % | 72 % |
| 17.4 µs | 100 % | 100 % | 100 % |

So a group of servos parts because each one decides for itself, not because
they differ. After every such packet the servos at the two ids involved are
counted, by reading a block of live registers: one servo answers every read
intact, several answer with a collision. The width is searched for rather
than assumed — longer when nobody moved, shorter when everybody did — and a
round in which everybody moved is not lost, the group is merely at another
id. The bus speed is put back at the end, also when the attempt fails.

Every packet can fill one new id at most, so n servos take at least n − 1
rounds; with each servo following half of the time the expectation is about
1.4 n. A round took 0.16 s on the hardware above, and three servos 2.7 s in
all.

**Servos that answer alike.** Counting relies on two servos not answering
byte for byte the same. Two that stand at the same position, at the same
voltage and temperature, would pass for one. With `--count` the command
notices that servos are missing and puts the ids that look single through
the same marginal id change until the missing ones come apart. Without
`--count` it does that six times for every id, which finds such a pair about
63 times in 64. A lone servo that follows the pulse is sent back to its id.

**What to know before relying on it.**

- It has been run on three HLS3950M (firmware 3.43) behind a CH343 adapter.
  No other servo model, no other adapter and no larger number of servos has
  been tried: what 22 servos answering at once do to the bus is not known.
- Which servo ends up with which id is chance. Move them one at a time
  afterwards to find out.
- The adapter has to transmit at the speeds the pulse is drawn at. The command
  checks each one first; the CH343 silently sent nothing at 576000 baud.
- It needs a real bus, so `--simulate` refuses it, and the SCS series is
  refused because it has not been tried there.

### What set-id does

`set-id` refuses an id that another servo on the bus already answers to,
switches torque off first, unlocks the EEPROM, writes, locks it again, and
then pings the new id to confirm the change actually took. Add `-y` to skip
the prompt in scripts.

The same thing in the interactive screen: put the cursor on `Servo ID`, pick
the new id with the left/right arrows, press Enter. The chosen id is the one
shown in green.

| key | action |
|---|---|
| Up / Down | move between `Servo ID`, `Goal Position`, `Goal Velocity`, `Acceleration` |
| Left / Right | change **the selected row only** — see below |
| Enter | on `Servo ID`, write the highlighted id to the servo |
| `n` / `p` | switch to the next / previous servo on the bus |
| `r` | rescan the bus |
| `t` | toggle torque |
| `z` | move to 0 degrees |
| `0` | call the pose the servo is in **right now** 0 degrees (asks first, writes EEPROM) |
| `m` | cycle position / wheel / PWM / step mode |
| `q` | quit |

```
--- FEETECH Servo Status ---
Bus: /dev/ttyUSB0 @ 1.00Mbps   Servos: 1 4

>> Servo ID: 1  ->  new id: [1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16]
   Goal Position: 2048 (+0.0 deg)
   Goal Velocity: 0
   Acceleration: 0

    Present Position: 2048 (+0.0 deg)
    Voltage: 12.1 V
    Temperature: 35 C
    Torque: Disabled
    Operating Mode: position (0)
    Baud Rate: 1.00Mbps
    EEPROM: locked
```

The arrows do something different on every row, so the screen names the
selected row and what they will do to it:

```
>> Servo ID: 1  ->  new id: [1 2 3 4 5 ...]
   Goal Position: 614 (-126.0 deg)
   ...
Now on Servo ID: Left/Right pick the id, Enter writes it to the servo
```

The cursor starts on `Servo ID`, where the arrows pick an id rather than move
the horn. Press Down to reach `Goal Position` before expecting the servo to
move.

## Swapping servos while it runs

The interactive screen does not need restarting when you change servos. When
the bus goes quiet it switches to a waiting screen and keeps looking:

```
--- FEETECH Servo Status ---

No servo is answering.

Plug a servo in and it will be picked up automatically.
Retrying once a second. Also worth checking:
  - the USB adapter is still connected
  - the servo has its own power supply, USB alone is not enough
  - the servo id is between 1 and 16 (widen with --min-id / --max-id)

'r' retry now, 'q' quit
```

The id range is rescanned each time, so the replacement is found even when it
answers to a different id. Unplugging the USB adapter itself is handled too:
the port is closed and reopened rather than just rescanned.

It also starts this way. `feetech` with nothing on the bus opens the waiting
screen instead of exiting, so you can start the tool first and connect a servo
afterwards. The one shot commands (`scan`, `info`, `set-id`, ...) still fail
straight away, since they have nothing to wait for.

## Torque

**A position command energises the servo by itself.** Measured on an STS3215:
with `torque_enable` explicitly set to 0, writing `goal_position` took it back
to 1 and the horn moved. Writes to `lock`, `homing_offset` and `acceleration`
did not do this, so it is specific to the position command.

So the arrow keys and `feetech move` always move the servo, even from a limp
standstill, and the joint stops being back drivable at that moment:

```
>> Goal Position: 2216 (+14.8 deg)  (arrows will energise the servo)
   Present Position: 2216 (+14.8 deg)
   Torque: Enabled
```

To make a joint free to move by hand, switch torque **off** and leave it off:
press `t`, or run `feetech torque 1 off`. While it is off, `Present Position`
tracks the joint as you move it. Send any position command and it stiffens
again.

Pressing `t` to energise holds the position the horn is actually in, not the
goal last commanded. Otherwise the servo would snap to a stale goal the moment
it came on, which on an assembled robot can break something.

## When a servo will not move

`selftest` is the check to run first. It verifies the settings that keep a
servo still, then commands a short series of moves with torque on and reads
back where the horn actually ended up, so "the tool is not sending anything"
is separated from "the servo is not acting on it":

```console
$ feetech selftest 1
Settings that would stop it moving:
  [ok  ] operating mode is position: 0 (position)
  [ok  ] torque limit above zero: 1000
  ...
Moves, starting from 996:
   target   before  reached   error   secs  result
     1046      996     1044      -2   0.44  moved and reached the target
     ...
PASS: 5 of 5 commanded moves reached their target.
```

Moves stay within `--span` counts of where the servo started (100 by default,
about 9 degrees) and the servo is put back where it was found, with torque
restored to whatever it was.

## Zeroing a joint

Two different things, both available:

**Move the joint to 0 degrees** — the servo travels to encoder count 2048:

```console
$ feetech move 1 --degree 0
```

or press `z` in the interactive screen.

**Call the joint's current pose 0 degrees** — nothing moves, the servo just
starts reporting the pose it is already in as 0. This is how a joint is zeroed
after assembly:

```console
$ feetech set-zero 1
Servo 1 currently reports 311 (-152.7 deg).
Call this pose 2048 (+0.0 deg)? This writes homing_offset to the servo EEPROM.
The servo will not move. [y/N] y
Servo 1 now reports 2048 (+0.0 deg) in the same pose.
homing_offset = -1652
```

It writes the `homing_offset` register, where
`present_position = (raw_encoder - homing_offset) mod 4096` (verified on an
STS3215). Torque is left as it was found, and the goal is re-pointed at the
new reading so re-energising does not make the joint jump.

The wrap matters the second time a joint is zeroed. A servo that already
carries an offset reports a position that has crossed the 0/4095 boundary —
raw 628 with an offset of 904 reads 3820, not -276 — so the reading is
brought back into range before the new offset is worked out. Skipping that
asks the servo for an offset the register cannot hold and refuses a zeroing
that would have fitted.

In the interactive screen this is the `0` key. It asks before writing:

```
Call this pose (2134, +7.6 deg) 0 degrees? This writes homing_offset to the
servo EEPROM. The servo will not move. Press 'y' to confirm, any other key
to cancel.
```

To name the current pose something other than zero:

```console
$ feetech set-zero 1 --degree 90
$ feetech set-zero 1 --position 1024
```

The offset register holds ±2047 counts, so the pose has to be within about
180 degrees of the target; `set-zero` refuses rather than writing a wrapped
value.

## Other commands

```console
$ feetech info 1                   # dump the control table
$ feetech info 1 --all             # ...every register, not just the useful ones
$ feetech set-baud 1 115200        # change the bus speed and reconnect
$ feetech separate-ids --count 3   # give servos that share id 1 ids of their own
$ feetech move 1 --degree 90       # command a position
$ feetech move 1 --position 3072   # ...in encoder counts
$ feetech torque 1 on              # hold where it is (goal set to the present position first)
$ feetech torque 1 off             # let the horn move freely
$ feetech mode 1 wheel             # continuous rotation
$ feetech read 1 present_load
$ feetech write 1 acceleration 20
$ feetech registers                # names and addresses of the control table
$ feetech factory-reset 1
```

## More than one servo on the bus

Everything acts on one servo at a time. `scan` lists them all; every other
command works on the id it is given.

```console
$ feetech scan
Found 3 servo(s) on /dev/ttyUSB0 at 1.00Mbps:
  id   1  model   777  position  2048 (+0.0 deg)  12.1V  35C
  id   2  model   777  position  1024 (-90.0 deg)  12.1V  36C
  id   3  model   777  position  3072 (+90.0 deg)  12.0V  35C
```

`info`, `set-zero` and `selftest` allow the id to be left out, but only when
exactly one servo answers. With several on the bus they name them and stop
rather than picking one:

```console
$ feetech info
several servos answered (1, 2, 3), name the one to use
```

The rest — `move`, `torque`, `mode`, `read`, `write`, `set-baud`,
`factory-reset` — always want the id. `set-id` additionally refuses to create
a collision:

```console
$ feetech set-id 1 2
id 2 is already used by another servo on this bus
```

There is no `--all` flag and no broadcast command. An EEPROM write that lands
on every joint of an assembled robot is not something a mistyped command
should be able to do. `FeetechServoController.sync_write_positions()` does
exist, and commands several servos in one packet, but it is a Python API
rather than a subcommand.

The interactive screen lists every servo found, with the selected one in
cyan:

```
Bus: /dev/ttyUSB0 @ 1.00Mbps   Servos: 1 2 3
```

`n` and `p` move to the next and previous servo, `r` rescans. It opens on the
lowest id. Only the selected servo is read each frame, so the refresh rate
does not drop as servos are added to the bus, and every key — the arrows,
`t`, `z`, `m`, `0` — applies to that servo alone. A rescan keeps you on the
servo you were watching when it is still there, and falls back to the lowest
id when it is not.

## Reading present_current

`present_current` (address 69) is the current in the motor's windings, the
**phase current**, not the current the servo draws from the power supply.
FEETECH's memory tables say "Motor phase current feedback" for both the STS and
the HLS series. One count is 6.5 mA and bit 15 is the direction.

The two differ because the motor is driven by PWM through an H-bridge. The
average voltage across the motor is the duty times the supply voltage, and with
the driver's losses ignored the power in and out are equal:

```
supply current ≈ phase current × duty
```

The duty is `present_load` (address 60), in 0.1 % steps, 1000 being 100 %.
`feetech read` and the live view print this estimate next to the phase
current, for example `-506 (-3289 mA phase, ~987 mA supply est.)`.

A servo holding a load without turning shows the gap most. It has no back EMF,
so a small duty already pushes a large current through the winding resistance:
the phase current, which sets the torque, can be well above the servo's stall
current rating while the supply's ammeter reads little. Once the servo turns
fast, the back EMF raises the duty and the two come closer. The estimate leaves
out the driver's losses and the board's own idle draw, so expect the supply to
read somewhat more.

Sources:

- [FEETECH STS memory table](https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/)
  and [HLS memory table](https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-hls/):
  69 is "Motor phase current feedback", 6.5 mA, bit 15 the direction; 60 is the
  duty of the voltage driving the motor, 0.1 %.
- [STS3215 evaluation sheet (2020)](https://www.mantech.co.za/datasheets/products/sts3215-200620a-1.pdf):
  only "the servo working current, 1 = 6.5mA", which does not say which.
  Older feetech-cli read the STS3215's value as supply current from this sheet.
- [A third party transcript of the HLS table](https://wiki.aifitlab.com/feetech-servo-motor-docs/feetech-hls-servo-memory-table-analysis)
  agrees on phase current.

Not yet checked against a supply's ammeter on this side. A pull request with
`present_current`, `present_load` and the supply's reading taken together is
welcome.

## Servo id range

Ids 1-16 are scanned by default, which covers a typical arm or hand. FEETECH
servos accept ids up to 253; widen the range when you need to:

```console
$ feetech --max-id 253 scan
```

`--min-id` and `--max-id` also set the ids offered by the interactive screen.

## HLS series

HLS servos (model number 4618: HLS3950M, HLS3960M; 5130: HLS3915) are recognised by their
model number and read through their own control table. It differs from the
STS one at a few addresses:

| address | STS | HLS |
|---|---|---|
| 7 | `return_delay` | `secondary_id` |
| 31 | `homing_offset`, sign in bit 11 | `homing_offset`, sign in bit 15 |
| 33 | modes position / wheel / pwm / step | modes position / wheel / **current** / pwm |
| 44 | `goal_time` | `goal_current`, 6.5 mA counts |

Address 44 is the one that matters. On an HLS it caps the motor current, and
a 0 there leaves the servo unable to move (checked on an HLS3950M: with 0 at
44 a position command left it where it was). `sync_write_positions()` used to
write 0 there for every servo; it now leaves the HLS cap alone unless
`goal_current=` is given. In current mode (`feetech mode 2 current`) the same
register is the current the motor drives with, sign included:

```python
controller.sync_write_goal_currents([2], [-80])   # 6.5 mA counts, signed
```

`feetech mode` names the modes of the servo it talks to, and refuses one that
series does not have (`step` on an HLS, `current` on an STS).

Other differences, seen on HLS3950M servos with firmware 3.43:

- **A goal speed of 0 means stop.** On the STS3215 it is the maximum speed; an
  HLS in position mode with `goal_velocity` 0 does not drive towards its goal.
  The servo sets `goal_velocity` to 0 itself whenever `operating_mode`
  changes, so `set_operating_mode()` puts the previous speed back,
  `sync_write_positions(velocity=0)` leaves an HLS's speed as it is, and
  `feetech move` refuses an HLS whose speed is 0 instead of sending a command
  it would ignore.
- **A goal written while torque is off is not used.** After the torque comes
  on the servo holds where it is, whatever `goal_position` reads. Write the
  goal again once the torque is on.
- **There is no usable position-loop I gain.** A value at 52 changed nothing
  in position mode, and values written to 23 (I gain) and 25 (integral limit)
  were 0 again after a power cycle. A joint that sags under load keeps a
  steady-state error; correct it on the host by adding the integrated error to
  the goal.

Source: [FEETECH HLS memory table](https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-hls/),
[HLSCL.h](https://github.com/adityakamath/SCServo_Linux/blob/main/include/scservo/HLSCL.h).

### One joint, two servos

[`examples/dual_servo_joint.py`](examples/dual_servo_joint.py) drives a joint
held from both sides (a shoulder, say):

```console
$ uv run python examples/dual_servo_joint.py --mirror sync --angles 30 -30 0
$ uv run python examples/dual_servo_joint.py --mirror follow --angles 30 -30 0
```

`sync` puts both in position mode and commands them in one packet. `follow`
keeps the leader in position mode and drives the follower in current mode
with the leader's current, so the two never fight over the angle; it switches
both off when they disagree by more than `--max-error`.

Measured on two HLS3950M coupled 1:1 and mirrored, no load beyond the
coupling, +-15 degree sweeps (current in 6.5 mA counts, |mean| / peak):

| | leader | follower | worst disagreement |
|---|---|---|---|
| follower limp, leader alone | 52.8 / 258 | - | 0.53 deg |
| `follow`, ratio 1 | 30.7 / 169 | (commanded) | 0.44 deg |
| `follow` with the sign reversed (ratio -0.5) | 332.1 / 489 | (commanded) | 6.86 deg |
| `sync` | 28.2 / 163 | 35.9 / 208 | 0.26 deg |

The reversed run is there to show the sign is right: a follower pushing the
wrong way nearly saturates the leader. At rest under `sync` the two held
with -7 and 0-20 counts, so there was little fighting with this coupling.

Changing the operating mode drops the turn count of an HLS: a reading of 4585
in position mode came back as 490 after a switch, the shaft unmoved. The
script compares angles modulo one turn for that reason.

## SCS series

The older SCS servos store 16 bit registers big endian. Pass `--scs` to talk
to them.

## Safety notes

- Writing the EEPROM (`set-id`, `set-baud`, `mode`, `factory-reset`) asks for
  confirmation unless `-y` is given, and refuses to run unattended without it.
- `set-id` and `set-baud` verify the change by re-addressing the servo
  afterwards; they raise instead of reporting success if the servo does not
  answer at its new identity.
- If a servo goes missing after a speed change, find it again with
  `feetech scan --all-baudrates`.

## Development

```console
$ uv sync --all-groups
$ uv run pytest
$ uv run ruff check .
```

The test suite runs against the simulated servo bus in
`feetech_cli/simulator.py`, so it needs no hardware. It covers the packet
layer, the EEPROM lock dance, id and baud rate changes, and the CLI.

`tests/test_terminal.py` additionally drives the interactive screen through a
real pty, sending real arrow key and Enter sequences, which is the only way to
cover `readchar` and the escape handling for real.

## Protocol reference

FEETECH servos speak a Dynamixel-1.0 style protocol:

```
instruction : 0xFF 0xFF ID LENGTH INSTRUCTION PARAM... CHECKSUM
status      : 0xFF 0xFF ID LENGTH ERROR       PARAM... CHECKSUM
```

`LENGTH` is `len(params) + 2` and `CHECKSUM` is
`~(ID + LENGTH + INSTRUCTION + sum(params)) & 0xFF`.

Baud rate register values:

| value | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| bps | 1000000 | 500000 | 250000 | 128000 | 115200 | 76800 | 57600 | 38400 |

Note that [LeRobot's table][lerobot] lists values 5-7 as 57600/38400/19200
instead. The table above is the one used here, and matches three independent
implementations.

Sources:

- STS3215 register reference: https://github.com/commanderfun/STS3215/blob/main/REGISTER_REFERENCE.md
- Hello Robot Stretch driver (baud table): https://github.com/hello-robot/stretch4_body/blob/master/stretch4_body/core/feetech/feetech_SM_servo.py
- AkariGroup feetech_setup (baud table): https://github.com/AkariGroup/feetech_setup/blob/main/set_baudrate.py
- LeRobot control table and sign-magnitude encodings: https://github.com/huggingface/lerobot/blob/main/src/lerobot/motors/feetech/tables.py
- FEETECH start tutorial: https://www.feetechrc.com/Data/feetechrc/upload/file/20201127/start%20%20tutorial201015.pdf
- Factory default id 1: https://www.waveshare.com/wiki/ST3215_Servo ; id 1 and 1 Mbps: the STS3215 register reference above
- LeRobot SO-101 assembly, numbering the motors one at a time: https://huggingface.co/docs/lerobot/main/en/assemble_so101

[lerobot]: https://github.com/huggingface/lerobot/blob/main/src/lerobot/motors/feetech/tables.py

## License

MIT

## Other devices on the bus

A FEETECH bus can carry more than servos: any board that speaks the same
framing can sit next to the joints it works with. Its control table is its
own, though, and reading it through the servo table gives nonsense (an id of
48, a 250 kbps speed) while writing through it corrupts the board.

feetech-cli itself only knows FEETECH servos. Any other device is described by
a JSON **device file**, normally shipped by whoever makes the device, and
loaded from

1. `--device-file PATH` (a file or a directory of them, repeatable),
2. `$FEETECH_CLI_DEVICES` (files or directories, separated like `PATH`),
3. `~/.config/feetech-cli/devices/*.json` (or `$XDG_CONFIG_HOME/...`).

With a device file loaded, every id is identified once by reading the bytes its
`match` names; a match gets the file's control table, everything else is a
servo as before. With none loaded nothing extra is sent on the bus.

Two boards that share a model number -- the same firmware on two board
revisions, say -- are told apart by listing more than one place to look:

```json
"match": [{"address": 0, "bytes": "3412455842"}, {"address": 40, "bytes": "03"}]
```

```json
{
  "name": "Example sensor board",
  "match": {"address": 0, "bytes": "3412455842"},
  "settle_time": 1.0,
  "registers": {
    "model_number": {"address": 0, "size": 2},
    "id":        {"address": 7, "size": 1, "writable": true},
    "baud_rate": {"address": 8, "size": 1, "writable": true},
    "mode":      {"address": 20, "size": 1, "writable": true,
                  "values": {"0": "off", "1": "on"}},
    "pressure":  {"address": 24, "size": 2, "signed": true,
                  "scale": 0.01, "unit": "kPa", "digits": 2},
    "acc_range_g": {"address": 12, "size": 2},
    "acc_z":     {"address": 26, "size": 2, "signed": true, "unit": "g",
                  "scale_by": {"register": "acc_range_g", "divisor": 32768}},
    "error":     {"address": 30, "size": 1, "bits": {"0": "imu", "3": "adc"}}
  },
  "info": ["id", "mode", "pressure", "acc_z", "error"],
  "summary": ["mode", "pressure"]
}
```

| key | meaning |
|---|---|
| `name` | what the device is called in messages |
| `match` | `address` and hex `bytes` found there on this device and no other; or a list of such objects, all of which must match (checked in order, so a servo is ruled out by the first READ) |
| `registers` | name to `address`, `size` (1 or 2), `writable`, `signed` (two's complement), and optionally how to show it: `values` (number to label), `bits` (bit number to label), `scale` or `scale_by` (value × another register ÷ `divisor`), `unit`, `digits`; a writable register may add `settle_time`, the seconds the device stays silent after a write to it (while it saves the value to flash, say), and the write waits for it to answer before reading back |
| `settle_time` | seconds the device may stay silent after an id or speed change (default 1) |
| `baudrate_table` | `"sts"` (default) or an object of `baud_rate` value to bits per second |
| `eeprom_lock` | whether EEPROM writes need the servo-style `lock` register (default false) |
| `info`, `summary` | registers `feetech info` and the `scan` line show |
| `description` | free text |

A file with a misspelt key, an unknown register in a list, or bytes that are
not hex is rejected with the file and key named. A broken file is never
skipped: that would identify the device as a servo and write servo registers
into it.

```console
$ feetech --device-file my_board.json --max-id 20 scan
Found 2 device(s) on /dev/ttyUSB0 at 1.00Mbps:
  id   1  model   777  position  2048 (+0.0 deg)  12.1V  35C
  id  10  Example sensor board (model 0x1234, fw 2)  mode 0 (off)  pressure -4210 (-42.10 kPa)
$ feetech --device-file my_board.json info 10
$ feetech --device-file my_board.json registers --device my_board
$ feetech --device-file my_board.json --simulate scan    # try a file without hardware
$ feetech --device-file my_board.json watch 10 acc_z pressure   # live, Ctrl-C to stop
```

`watch ID [REGISTER ...]` redraws the named registers (default: what `info`
shows) every `--interval` seconds, reading neighbouring registers in one READ
so six IMU axes cost one round trip. Off a terminal it prints one line per
refresh, for logging; `--count` stops after that many. It works for servos too.

`set-id` and `set-baud` write the device's own `id` and `baud_rate` registers
directly: no torque, no EEPROM lock, then poll for up to `settle_time` while it
commits them. Servo-only commands (`move`, `torque`, `mode`, `set-zero`,
`selftest`, `factory-reset`) refuse such a device, and the status screen leaves
it out.
