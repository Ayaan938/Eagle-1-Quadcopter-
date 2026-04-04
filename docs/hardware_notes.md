# Eagle-1 hardware notes

personal build notes, not a proper guide. written as I went.
last updated: nov 2024

---

## frame

250mm class (motor to motor diagonal). arms are 12mm carbon tube, 1.5mm wall.
bought the plates as a kit from RaceDayQuads, arms cut to length myself.

stack hole: 30.5x30.5mm standard. FC sits on 4x M3 nylon standoffs.

total AUW with 1500mAh 4S comes out around 640g. heavier than I wanted
but the 4S pack gives good punch.

```
         250mm diagonal

   M1                     M2
   FL ●─────────────────● FR
      \                 /
       \    FC stack    /
        \    30.5mm    /
         \             /
   RL ●─────────────────● RR
   M3                     M4
```

---

## electronics

| component | part | notes |
|---|---|---|
| FC | STM32F411 Blackpill | cheap, works |
| IMU | MPU-6050 breakout | separate board, mounted with VHB foam |
| ESCs | 4x BLHeli_32 30A | blheli_32 needed for DSHOT |
| motors | EMAX RS2205 2300KV | old but reliable |
| receiver | FrSky X8R | SBUS output |
| battery | 4S 1500mAh 75C | XT60 |

the blackpill is a bit annoying to wire up because the USB port is on the
same side as a bunch of the pins I need. had to use right-angle headers
on one side. not pretty but it works.

---

## wiring

### power

```
LiPo XT60 -> 2x 1000uF caps (close to connector!) -> power distribution

each ESC: direct from PDB
BEC 5V: STM32, receiver, OSD
```

keep the cap leads as short as possible. first build I had them hanging
about 4cm from the connector and was getting voltage spikes on the 
blackbox ADC. moving them within 1cm of the XT60 fixed it.

### signal

```
STM32 PB0 -> ESC1 (FL)   DSHOT300
STM32 PB1 -> ESC2 (FR)   DSHOT300
STM32 PA0 -> ESC3 (RL)   DSHOT300
STM32 PA1 -> ESC4 (RR)   DSHOT300

STM32 PB6 (SCL) -> MPU-6050 SCL    4.7k pullup to 3.3V
STM32 PB7 (SDA) -> MPU-6050 SDA    4.7k pullup to 3.3V

STM32 PA10 (USART1 RX) -> X8R SBUS out
STM32 PA2  (USART2 TX) -> OSD telemetry in

SPI1 (PA4-PA7) -> SD card module
```

I2C pullups: forgot these on the first build and spent two hours wondering
why the IMU wasn't responding. check your pullups.

---

## IMU mounting

chip orientation matters. firmware expects:
- X = forward
- Y = right  
- Z = up

mounted with MPU-6050 label facing up, arrow pointing forward. if you
mount it differently you need to add a rotation in firmware (there's
a define in config.h for this, just not implemented yet... TODO).

vibration isolation: 1mm VHB foam tape (3M 4920) under the IMU breakout.
hard mounting caused horrible high-frequency noise in the gyro at high
throttle, visible on blackbox. the foam tape killed it.

don't use silicone o-rings to mount the FC — tried this and it created
a resonance around 150Hz that made the D term completely useless.

---

## soldering notes

use 63/37 rosin-core solder. 60/40 works but 63/37 is eutectic and
flows much more cleanly on small pads.

XT60: go hotter than you think you need (~380C). the connector absorbs
a lot of heat. if you're not getting a shiny joint you're not hot enough
and you'll get a cold solder joint that fails later.

motor phase wires: tin both sides first, then join. keep them short —
long motor wires act as antennas for EMI. aim for < 30mm.

---

## ESC configuration

using BLHeli Suite for setup:
- protocol: DSHOT300
- motor direction: set individually per motor (see mixer comment in config.h)
- telemetry: off (not using ESC telemetry in firmware currently)
- motor timing: 16° (stock, works fine)

motor rotation check: before props on, arm and give a tiny bit of throttle.
check each motor spins the right direction with a piece of tape. fix with
BLHeli Suite, not by swapping phase wires (well, you can do either, but
software is cleaner).

---

## pre-flight checklist

```
[ ] battery voltage ok (>15.8V = 3.95V/cell minimum)
[ ] props tight, lock-nuts done up
[ ] motor rotation correct (FL=CCW FR=CW RL=CW RR=CCW)
[ ] no mechanical binding
[ ] ESC wires nowhere near props
[ ] RC link good, RSSI >90%
[ ] arming: throttle low + yaw right, hold 3s
[ ] clear the area
```

---

## known issues / TODO

- baro (BMP280) altitude hold is not implemented yet. baro reads fine
  but I haven't written the altitude hold mode. might just skip it,
  GPS hold is more useful anyway
  
- yaw oscillation at very high throttle (>85%) still slightly present
  even after the anti-windup fix. might be motor resonance. not bad
  enough to fix right now.

- the OLED display for battery voltage flickers sometimes. suspect it's
  an I2C bus contention issue between the display and the IMU since they
  share the bus. might move the display to I2C2 with the baro.

- horizon mode transition is abrupt at the crossover point. needs a 
  proper blend curve, not just a hard switch.
