# ms32007-motor

Linux kernel driver for the **MS32006** and **MS32007**, I2C dual stepper and
IR-cut drivers found on pan/tilt cameras built around the Ingenic T23 (for
example the Dekco DC5L, and Ingenic's own T23 reference design). One chip
drives both the pan and tilt steppers (channels A and B) plus a DC channel
that drives the IR-cut coil.

The driver exposes the `/dev/motor` ioctl ABI of the Ingenic SDK motor
modules, so existing userspace (thingino-motors) works unchanged, and a
`/dev/ms32007_ir_cut` node for the IR-cut. The module is named `motor.ko` for
the same reason.

It talks to the I2C adapter directly rather than binding as an I2C client, so
the same source builds on the vendor 3.10 kernel and on 7.x.

The two parts are pin compatible. The MS32007 runs from its internal
oscillator (register 0x0F = 1, the default here); the MS32006 needs a clock on
its FCLK pin, which Ingenic boards feed from PWM2 on PB27 at 24 MHz. Load with
`internal_clk=0` for an MS32006 and set up that clock first.

There is no public datasheet for either part. The register map below comes
from the Ingenic SDK `sample_motor_i2c` driver, the vendor module of a Dekco
DC5L, and the HT7520A and SC7500 datasheets, which document the same register
table.

## Build

```sh
make KDIR=/path/to/kernel ARCH=mips CROSS_COMPILE=mipsel-linux- modules
```

## Module parameters

| Parameter | Default | Meaning |
|---|---|---|
| `i2c_bus` | 2 | SoC I2C adapter |
| `i2c_addr` | 0x10 | 7-bit chip address (0x18 with ADDR0 high) |
| `internal_clk` | 1 | 1: internal oscillator (MS32007), 0: FCLK pin (MS32006) |
| `fclk` | 24000000 | chip clock in Hz, used to turn a speed into a step period |
| `hmaxstep`, `vmaxstep` | 4000, 2000 | pan and tilt travel in steps |
| `invert_x`, `invert_y` | 0 | invert an axis |
| `pan_channel` | 0 | channel that drives pan: 0 A (OUT1/OUT2), 1 B (OUT3/OUT4) |
| `half_step` | 1 | 1: 1-2 phase, one step is a half step (the vendor setting); 0: full step |
| `five_wire` | 0 | 1: four-phase five-wire motors, 0: two-phase four-wire |
| `poll_ms` | 50 | status poll period used to detect the end of a move |
| `ircut_day` | 1 | DC channel direction that puts the filter in: 1 forward, 2 reverse |
| `ircut_pulse_ms` | 200 | IR-cut drive pulse length |

`modinfo motor.ko` lists every parameter.

## Register map

Write is `[reg][val]`; the register pointer steps on each byte. Read is
`[reg]`, repeated start, then bytes. Every register is 0 after reset.

| Reg | Bits | Meaning |
|---|---|---|
| 0x00 | 7 | motor type: 0 two-phase four-wire, 1 four-phase five-wire |
| | 2, 1 | pause channel A, B (holds the position) |
| | 0 | 1 run, 0 reset (every register cleared, outputs HiZ) |
| 0x01, 0x02 | | channel A CYCLE: 14 bits, 0x01 low, 0x02 bits 5:0 high |
| 0x02 | 7:6 | channel A mode: 00 full step, 10 half step, 01 1/32, 11 1/64 |
| 0x03, 0x04 | | channel A PULSE: 12 bits, 0x03 low, 0x04 bits 3:0 high |
| 0x04 | 7 | channel A output enable (0: HiZ, pending pulses dropped) |
| | 6 | channel A direction: 0 CW, 1 CCW |
| 0x05-0x08 | | the same for channel B |
| 0x09 | 7, 6 | start channel A, B (self-clearing) |
| | 3:2 | DC channel (IR-cut): 00 HiZ, 01 forward, 10 reverse, 11 brake |
| 0x0B | 4 | channel A running |
| | 3:0 | channel A pulses done by the current command, high bits |
| 0x0C | | channel A pulses done, low byte |
| 0x0D, 0x0E | | the same for channel B |
| 0x0F | | 1 = internal oscillator (MS32007) |

The step rate is `fclk / (CYCLE * 128)` pulses per second; CYCLE below 8 does
not move. A START while a channel runs queues the command (one deep) after the
current one. A command is at most 4095 pulses; the driver splits longer moves.

As in the SDK GPIO motor driver, one step is one pulse (one phase, so a half
step in the default mode) and the speed is in steps per second, so the step
counts in thingino camera profiles carry over.

## IR-cut

The coil sits on the DC channel (OUT5A/OUT5B). Writing `1` to
`/dev/ms32007_ir_cut` drives it one way for `ircut_pulse_ms` and `0` the other,
then leaves it HiZ. In thingino, `gpio.ircut = 999` makes the `ircut` script
use the node.
