# Rackstack

A stereo guitar amp, speaker cabinet and room for the Hermetic Modular
**Alchemy Lab (V2)**: three amps, three cabs each, three room sizes, with
the tuner from Athanor.

```
J1 / J2 in ──> input gain ──> AMP ──> CAB ──> ROOM ──> level ──> J9 / J10
```

## Panel

```
          LEFT          BUTTON           RIGHT        CV
Row 1     [P1] Drive    B1  amp          [P2] Level   J3 > Drive    J4 > Level
Row 2     [P3] Bass     B2  cab          [P4] Middle  J5 > Bass     J6 > Middle
Row 3     [P5] Treble   B3  room size    [P6] Room    J7 > Treble   J8 > Room
```

| Do this                  | To                                                         |
|--------------------------|------------------------------------------------------------|
| Tap B1                   | Next amp: Round, Chime, Punch                              |
| Tap B2                   | Next cab (A, B, C) for that amp                            |
| Tap B3                   | Next room size: small, medium, large                       |
| Hold B1, press B2        | Bypass on / off (buttons go dim; any tap also turns it off)|
| Hold B2 for 2 s          | Tuner on / off                                             |
| Hold B2 + B3 for 2 s     | Settings menu                                              |

The buttons wear their selection's colour, and after a tap that row's two
rings show which of the three is on for a moment.

**Drive ring:** the white pip shows your input level after the input gain;
it flashes red at the far end if the converter itself is clipping.


**Level ring:** the pip shows the output level, red near full scale. The
output has a soft limiter, so a hot setting bends rather than clips hard.

### Amps

| Amp   | Inspired by                        | Character                                                             |
|-------|------------------------------------|-----------------------------------------------------------------------|
| Round | American 2x12 combo, blackface era | Clean with lots of headroom; scooped mids; breaks up late and softly  |
| Chime | British 2x12 class A, top boost    | Bright and open, mids forward; the power stage gives early            |
| Punch | British 100 W plexi head           | Tight lows, loud mids, lots of gain                                   |

Each amp is a chain of valve-like stages built around that family's own
passive tone stack, so Bass, Middle and Treble interact the way they do on
the real circuits. The amps run at twice the sample rate with anti-aliased 
clipping.

### Cabs

Each amp has three cabs. The built-in ones are synthesised speaker
responses (a low resonance, a mid scoop, a cone break-up peak and the
roll-off), not recordings:

| Amp   | Cab A        | Cab B        | Cab C        |
|-------|--------------|--------------|--------------|
| Round | 1x12 open    | 2x10 open    | 2x12 open    |
| Chime | 2x12 alnico  | 1x12 alnico  | 4x12 closed  |
| Punch | 4x12 vintage | 4x12 modern  | 2x12 open    |

**Your own IRs.** Put WAV files on the SD card in a `RACKSTACK` folder,
named after the amp and slot:

```
RACKSTACK/ROUND1.WAV  ROUND2.WAV  ROUND3.WAV
          CHIME1.WAV  CHIME2.WAV  CHIME3.WAV
          PUNCH1.WAV  PUNCH2.WAV  PUNCH3.WAV
```

Any you leave out keep the built-in cab.

### Room

Early reflections and a short diffuse tail, stereo even from a mono
input. Room (P6) is the level; B3 picks the size (decay about 0.3 s, 0.5 s
and 1.1 s).

## Tuner

Hold B2 on its own for two seconds. The amp keeps playing; the rings show
the tuner:

- **Guitar:** one ring per string, E A D down the left, G B E down the right.
- **Chromatic:** top left shows the note, top right flat / sharp, middle
  left the octave.
- **C octaves:** one ring per octave of C.


**B1** next mode (remembered)
**B2** mute / unmute the output,
**B3** (or holding B2 again) leaves.

## CV

J3..J8 each move one knob, through its own depth. Depths are in
*Settings › CV depth* (and the web editor): noon is off, right is
positive, left inverted. They start at full, where 0 to +5 V sweeps the
knob's whole travel up from wherever it is set (−5 V sweeps it down).

## Settings (hold B2 + B3)

| Page     | Pot | Setting      | Choices                                              |
|----------|-----|--------------|------------------------------------------------------|
| Setup    | P1  | Brightness   |                                                      |
|          | P2  | Tuner mode   | C octaves, Chromatic, **Guitar**                     |
|          | P3/P4 | Presets    | slot / save, load                                    |
|          | P5  | Input        | **Stereo**, Mono (L), Sum L+R                        |
|          | P6  | Stages       | **Amp + Cab**, Amp only, Cab only                    |
| Input    | P1  | Input gain   | 0, **+6**, +12, +18, +24, +30 dB                     |
|          | P2  | Cabs         | Built-in, **SD card**                                |
| CV depth | P1–P6 | J3..J8 depths | −1..+1, default +1                                |

**Input:** *Stereo* runs two complete amps, one per side (true stereo,
twice the CPU). *Mono (L)* runs one amp from J1 and sends it to both
outputs; *Sum* runs one amp from J1 + J2. The room is stereo in every mode.

**Stages:** *Amp only* for a real cab or your own IR loader downstream;
*Cab only* to put an amp or preamp you already have through the cabs and
room.

## Getting a guitar in

The amps expect about a tenth to a third of full scale on your hardest
playing. A passive guitar straight into J1 is far too quiet, so it needs a
preamp first, then *Input gain* to finish the job: raise it until the Drive
ring's pip reaches about a third of the way round on hard strums, and back
off if it flashes red.

A preamp with a proper high-impedance instrument input sounds best. Passive
pickups lose their top end and their response to picking when they drive a
low-impedance input, which no amount of gain afterwards brings back.

## Presets and power-up

The amp, cab, room size, all six knobs and the settings are saved in
presets (16 slots, shared with other Alchemy firmwares). Rackstack keeps
its live state in **slot 3**, written a few seconds after you stop
changing things, so it powers up as you left it. Blas uses slot 1 and
Athanor slot 2. If slot 3 holds another firmware's preset Rackstack leaves
it alone; saving a Rackstack preset there from the Settings menu adopts it.

## Building

```sh
./setup.sh      # fetch the Alchemy SDK + libDaisy into lib/, build libDaisy
make            # build/rackstack.bin
make test       # host-side engine tests (no hardware)
make program-dfu    # flash (module in DFU mode: hold B3 at power-on)
```

Sources: `src/rackstack.cpp` (panel, settings, LEDs, SD card),
`src/rack_dsp.{h,cpp}` (amps, cabs, room; no SDK dependency),
`src/tuner.{h,cpp}` (from Athanor, unchanged), `src/crashlog.{h,cpp}`
(crash record and safe mode, adapted from Athanor), `tests/host_test.cpp`.
`rackstack.lds` is the SDK's linker script plus an `.axi_bss` section for
the presets and the SD card buffers.

Releases are made by release-please from Conventional Commit messages
(`feat:`, `fix:`); merging its release PR tags the version and attaches
`rackstack-vX.Y.Z.bin`.

> **This repo has been made with the help of an LLM**