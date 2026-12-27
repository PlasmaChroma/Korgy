# Korgy Model 20 for VCV Rack 2

Model 20 is an independent, circuit-modelled synthesizer inspired by the
Korg MS-20 and MS-20M. Korgy is not affiliated with Korg Inc. Korg Inc.
does not sponsor or endorse this project.

Rack identifies Model 20 as `Korgy/MS20`. Patches saved with `Korg/MS20` or
`403-Repro/MS20` still require the corresponding original plugin.

## Build on Windows

Use an MSYS2 MINGW64 shell with MinGW g++, make, jq, tar and zstd. Place the
Windows Rack 2 SDK at `../Rack-SDK` or export RACK_DIR with its absolute MSYS path.
From this repository run

```sh
export MSYSTEM=MINGW64
export PATH=/mingw64/bin:/usr/bin
hash -r
make -j10 plugin.dll
make test-ms20 RACK_RUNTIME_DIR="/c/Program Files/VCV/Rack2Pro"
make -j10 dist
```

Set RACK_RUNTIME_DIR to the installed Rack folder containing libRack.dll.
The installable package is in `dist/`. Building requires no 403-Repro checkout.

## First sound

Route SIGNAL OUT to an audio interface and hold TRIG SW. For keyboard control,
connect MIDI-CV V/OCT to VCO 1+2 CV IN (V/OCT) and GATE to TRIG IN.

## License and artwork

The source code is licensed under [GPL-3.0-or-later](LICENSE.txt).

The SVG panel artwork in `res/MS20/` is a vector reconstruction based on
the MS-20M Kit. The code license does not cover the artwork or grant rights
to third-party trademarks. No permission to redistribute the replica artwork
is asserted here.

The panel retains the hardware control layout. Under the
[VCV Plugin Ethics Guidelines](https://vcvrack.com/manual/PluginLicensing),
distribution through the VCV Library requires permission from the design owner.
