# PDG Flycast

A Sega Dreamcast emulator based on [Flycast](https://github.com/flyinghead/flycast) by flyinghead and the Flycast contributors.

It has two uses. For playing, it is Flycast. For testing homebrew, a second mode counts the console's time: the SH4's pipeline and caches, main memory by bank and open row, and the bus.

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

## Licence

GNU General Public License, version 2, the same as Flycast. The full text is in `LICENSE`.
