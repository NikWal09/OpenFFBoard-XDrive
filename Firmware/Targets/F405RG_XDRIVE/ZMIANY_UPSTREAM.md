# Zmiany względem upstream OpenFFBoard

Baza: `master` OpenFFBoard (Yannick Richter, MIT), commit „Update arm toolchain to 15.3” (20.08.2026).
Lista do pracy dyplomowej: co jest nasze, a co z upstream. Pełny diff:
`git diff $(git merge-base origin/master HEAD) -- .`

## Nowe pliki (całość nasza)

| Plik | Co robi |
|---|---|
| `Firmware/Targets/F405RG_XDRIVE/` | target MKS XDrive Mini: piny (`main.h`), zegary, TIM1 PWM 20 kHz, ADC, SPI3 DRV8301, USB bez VBUS, przerwania, stałe targetu, README, symulacja `sim/` |
| `Firmware/FFBoard/UserExtensions/Src/MotorXDrive.cpp` + `Inc/MotorXDrive.h` | sterownik FOC: pętla prądowa, kalibracja (R, L, kierunek, offset), środek z indeksu Z, autotest, rezystor hamujący, zabezpieczenia, komendy `xdrive.0.*` |

## Zmiany w plikach upstream

Każda za `#ifdef` z `target_constants.h`, więc inne targety działają jak w upstream.

| Plik | Zmiana | Define |
|---|---|---|
| `FFBoard/Src/Axis.cpp` | `MotorXDrive` na liście `Axis::axis1_drivers` (id 13) | `XDRIVEDRIVER` |
| `FFBoard/Src/Axis.cpp` | `drvtype` None/nieznany z flasha → sterownik płytki | `FORCE_DEFAULT_DRVTYPE` |
| `FFBoard/Inc/Axis.h` | domyślny `drvtype`, wzmocnienie blokady | `DEFAULT_DRVTYPE`, `ENDSTOP_GAIN` |
| `FFBoard/Src/Axis.cpp` | blokada końca zakresu z pełnym limitem prądu (niezależnie od `axis.power`) i z tłumieniem | `ENDSTOP_FULL_TORQUE`, `ENDSTOP_DAMPING` |
| `FFBoard/Src/flash_helpers.cpp`, `Inc/flash_helpers.h` | słabe hooki `Flash_WriteBegin/End` – mostek wyłączony na czas zapisu do flash (CPU stoi) | – (hooki puste w upstream) |
| `FFBoard/Src/MotorDriver.cpp`, `UserExtensions/Inc/ClassIDs.h` | `MotorXDrive` na liście `MotorDriver::all_drivers` (id 13), `CLSID_MOT_XDRIVE` = 0x8D | `XDRIVEDRIVER` |
| `scripts/memory_map.csv`, `eeprom_addresses.h/.c` | adresy flash `0x420+` ustawień XDrive (generowane `generate_memory.py`) | – |
| `UserExtensions/Src/FFBHIDMain.cpp`, `FFBHIDMain_commmands.cpp`, `Inc/FFBHIDMain.h` | zatrzymanie awaryjne: zadziałanie bez opóźnienia, brak samoczynnego powrotu po zwolnieniu, kasowanie tylko `main.estop=0` przy zwolnionym przycisku | `ESTOP_MANUAL_RESET` |
| `Firmware/Makefile` | target `F405RG_XDRIVE` | – |
| `.github/workflows/build-firmware.yml` | CI buduje tylko `F405RG_XDRIVE`, sprawdza rejestrację w `axis1_drivers` | – |
| `CLAUDE.md` | opis repo dla narzędzi | – |
