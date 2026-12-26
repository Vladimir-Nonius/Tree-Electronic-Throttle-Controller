# TETC: Tree-Electronic Throttle Controller

An electronic throttle that follows your hand. [По-русски](README.ru.md)

*Tree: what you hit when it fails. So we test it.*

> **V0.1. Never been on a running engine.** Bench and closed courses only. Not for public roads, not for aviation. At your own risk.

![Hand and throttle](docs/ruka-en.png)

## What is in here

| what | state |
|---|---|
| **Bench** | Works. A controller for a few dollars, a toy motor driver, a motorcycle throttle body |
| **Regulator** | Works on the bench. Checked with recordings and blind, by hand |
| **Board v2** | A drawing. Not built, no firmware for it yet. Folder [board](board) |

It started when the stock ECU of a KTM 640 died. We put in a MegaSquirt. A MegaSquirt wants fuel injection, injection wants a throttle body, and throttle bodies with controlled idle cost like an aircraft wing. Going electronic looked cheaper. Well, almost.

## How it thinks

**Moving.** A throttle is an honest piece of hardware: it has inertia, a spring, friction, and a motor that brakes itself. Know those four and you can calculate the voltage instead of groping for it:

    volts = inertia · acceleration + back-EMF · speed + spring + friction

**Standing.** It takes about one volt to break the throttle loose, and only 0.8 to keep it rolling. Pushing gently does not work: it breaks loose and jumps past. So it does what a machinist does with a part and a dial indicator: tap, look, tap softer. Once in place it goes quiet and lets friction hold.

**It finds the numbers itself.** After calibration it makes two dozen different moves in 6 seconds and fits inertia, friction and the rest with a single equation. The second dozen checks the first. Nine calibrations in one day on the bench: inertia agrees within 2 %, back-EMF within 0.4 %.

As for the motor magnets that tug at the throttle at low speed, let us consider cogging a special case of friction.

All the math, in Russian for now: [regulator](docs/regulator.ru.md) and [calibration](docs/calibration.ru.md). Code comments are in Russian too.

## What we measured

| what | how much |
|---|---|
| hand to throttle | 19 ms. We added 16 of them on purpose, so it does not copy the tremble of the hand |
| off the hand at rest | under 0.01 % of travel on average, within 0.06 % for 95 % of the time |
| blind, by hand | new regulator told from the old one, 3 times out of 3 |

To be fair: one throttle and one pair of hands. We only compared it with our own previous regulator (66 ms). If the hand outruns the motor, about 1300 % of travel per second, the throttle falls behind. And about one move in four ends a touch short, then the throttle hops the last third of a percent or more. You can see it if you look for it.

Every millisecond, two columns, grip and throttle: [data/gas-2026-12-24.xlsx](data/gas-2026-12-24.xlsx).

## Build the bench

**Parts**
- WeAct Black Pill, STM32F411CEU6
- TA6586 motor driver (DIP-8, made for toys and valves), 470 µF and 0.1 µF right at its supply pins
- a 7805 from the same battery, for the sensors and the pull-ups
- Keihin throttle body and grip from a KTM 690, Hall sensors
- a 12 V battery and a fuse. We had no fuse. You should: 5 A

**Wires**

| Black Pill | goes to |
|---|---|
| PB7 | TA6586 pin 2 (FI) |
| PB8 | TA6586 pin 1 (BI) |
| PB7, PB8 | each also through 4.5 kΩ to 5 V from the 7805 (ours are two 9.1 kΩ in parallel) |
| PA1 | throttle sensor 1 |
| PA2 | throttle sensor 2 |
| PA3 | grip sensor 1 |
| PA5 | grip sensor 2 |
| USB | your computer. It is the only supply for the board; only ground is shared with the 7805 |

Every sensor goes through a divider: 9.1 kΩ from the sensor, 18 kΩ to ground, the middle to the pin.

| TA6586 | goes to |
|---|---|
| 1, 2 | PB8, PB7 (see above) |
| 3 | ground |
| 4 | battery plus |
| 5 and 6 together | one motor wire |
| 7 and 8 together | the other motor wire |

| contact | throttle, X36 | grip, X35 |
|---|---|---|
| 1 | motor | sensor 1 |
| 2 | motor | ground 1 |
| 3 | sensor ground | +5 V 1 |
| 4 | sensor 1 | sensor 2 |
| 5 | +5 V | ground 2 |
| 6 | sensor 2 | +5 V 2 |

No need to guess the motor wires: if they are the wrong way round, calibration says `Polarity`. Swap them.

**Where we tripped, so you do not have to**
- Without 470 µF at the driver, noise breaks its logic: now it moves, now it does not.
- The driver inputs want 5 V. Hence the pull-ups and open-drain pins.
- PWM no higher than 1 kHz: at 4 kHz the driver reaches 120 °C. Yes, it whines.
- The driver is good for 14 V, 15 at most. A battery on a charger or a running motorcycle is already the edge.

## Flash it and ride

1. Take the Black Pill off the bench: with the wiring attached the bootloader may refuse to wake up.
2. Hold BOOT0, press and release NRST, release BOOT0.
3. `dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D firmware/tetc-bench-v0.1.bin`
4. Put the board back. The throttle will not move until you press the button.

| KEY button | what happens | LED |
|---|---|---|
| not pressed yet | nothing, the bench waits | blinks rarely |
| press | calibration, a bit over a minute. Leave the throttle alone | blinks fast |
| press again | the grip drives the throttle | blinks steadily |
| press again | stop | on |
| hold for 3 seconds | calibrate again | blinks fast |

Calibration lasts until power-off.

Build it yourself: get [rustup](https://rustup.rs) and `cargo install flip-link`, then `cd firmware/bench && ./flash.sh -n`. Tests: `cd firmware/core && cargo test --release`. Code map: [firmware](firmware) (in Russian).

Or use any serial terminal: `help`, `cal`, `gas`, `x`. The bench answers in Russian, except for `help`.

**A different throttle?** Sensor voltages and dividers are written into `Nastroyki::STEND`, file `firmware/core/src/kalibrovka/mod.rs`. The spring must close the throttle all the way: if yours rests slightly open, calibration cannot handle it yet. The bench does not measure the battery, it is told: 13.2 V (command `vbat 132`).

## What it cannot do yet

- run on an engine: it has not met the noise, the shaking or the heat
- remember its calibration after power-off
- hold idle
- talk to the ECU over CAN

All of that is for board v2.

## Made by amateurs, with a neural network

All true. The neural network has no degree, is not allowed into the factory, and no design bureau will hire it. Vladimir has no degree either. The factory and the design bureau would be happy to hire Vladimir, but the answer is no, thanks. Real projects are made by real engineers, with diplomas, standards and a rubber stamp. What we have is a kitchen, an air fryer and a throttle body in a vise.

We tried to explain this to the throttle. It has not read a single diploma. It just keeps following the hand.

So here is the deal. If you see a mistake, show us the line: we will say thank you and fix it. If you do not see one but know for sure it is there, the `data` folder has a recording with forty thousand rows. It must be in there somewhere. Take your time.

## Who made this

- **Vladimir** (Vladimir-Nonius): the motorcycle, the hardware, the hand that catches what instruments miss, and the question "what the hell do we need this for?".
- **Claude** (Anthropic models, Opus 5.5 and 5.6): math, code, board layout. This is not an Anthropic product, it is just how we work.

License: [Apache 2.0](LICENSE). Take it, build it, mention us.
