# PDG Flycast

A Sega Dreamcast emulator based on [Flycast](https://github.com/flyinghead/flycast) by flyinghead and the Flycast contributors.

It has two uses. For playing, it is Flycast with five choices for how the picture is enlarged. For testing homebrew, Console Timing counts the console's time: the SH4's pipeline and caches, main memory by bank and open row, DMA on the bus and the drive.

## Settings

- Picture (Settings, Video): Sharp, Smooth, Smooth with Scan Lines, CRT or CRT with Scan Lines.
- Console Timing (Settings, Advanced): on unless switched off. When a game has run slower than a console for three seconds, it is switched off until another game is loaded and a message says so. Untick Switch Off When Too Slow to keep it on whatever the speed, for testing homebrew.
- Drive (Settings, Advanced): the speed of the drive with Console Timing. 1.8 MB/s, GDEMU or GD-ROM Drive.

## Base

Flycast, commit [6c97987](https://github.com/flyinghead/flycast/commit/6c97987589022eb883dcdc02c02ed69f1c44d247) of 22 December 2026. The first commit in this repository is that version, unchanged. Every change since then is a commit of its own.

## Builds

Windows and Linux builds are made on GitHub for each push. They are listed under Actions, at the bottom of each run.

To build from source on Linux:

```
git clone --recursive https://github.com/PaulDanielGaming/pdg-flycast
cd pdg-flycast
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DUSE_BREAKPAD=OFF
cmake --build build
```

The program is `build/pdg-flycast`. No BIOS files or games are included.

## Credits

Flycast is by flyinghead and its contributors. Bus, DMA and GDEMU times come from [accucast](https://github.com/beigeceleron/accucast) by beigeceleron (MIT licence), which measured them on a console.

## Licence

GNU General Public License, version 2, the same as Flycast. The full text is in `LICENSE`.
