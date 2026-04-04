# Contributing

This is mostly a personal project but I'm happy to take PRs, especially for
anything in the known issues list.

## Building

You need Arduino CLI and the STM32duino core.

```bash
# install arduino CLI
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | sh

# add stm32duino board support
arduino-cli config add board_manager.additional_urls \
  https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json
arduino-cli core update-index
arduino-cli core install STMicroelectronics:stm32

# compile
arduino-cli compile \
  --fqbn "STMicroelectronics:stm32:GenF4:pnum=BLACKPILL_F411CE" \
  firmware/main.ino
```

If you get an error about missing Wire.h, make sure you have the STM32 core
version >= 2.7.0. Earlier versions had issues with the Wire library.

## Code style

- C++17
- 4-space indent
- camelCase for variables, UPPER_CASE for defines/constants
- try to document non-obvious things with a comment. obvious things
  don't need a comment saying what they obviously do.
- no magic numbers — add a #define in config.h

## Branches

- `main` — only flight-tested code goes here
- `develop` — work in progress
- `feature/xxx` — new features, branch from develop
- `hotfix/xxx` — critical fixes, branch from main

## PRs

- open PRs against `develop`, not `main`
- if it's flight-controller firmware, it needs to actually be tested on
  hardware before I'll merge to main. a build passing CI is not enough.
- include a blackbox log if you're changing anything PID/AHRS related

## Reporting issues

Please include:
- firmware version
- hardware setup (FC, ESCs, motors, frame size)
- description of what's wrong
- blackbox log if you have one — it's almost impossible to debug
  flight behaviour without data
