# INSERT RAT

FRACTURE adds a tenth INSERT type, **RAT**: the ProCo RAT distortion pedal, modelled stage by stage from its circuit.
It is an INSERT type, so it is per track, after DIST, with the INSERT's MIX. The existing DIST effect is unchanged,
so every preset and saved project sounds as before.

| Knob | Pedal | Range |
|------|-------|-------|
| A: DIST | DISTORTION (100k audio taper) | clean … ~2300x gain in the highs |
| B: FILTR | FILTER (darker clockwise, as on the pedal) | ~32 kHz … 475 Hz |
| C: VOL | VOLUME (dB, as LEVEL) | 112 = 0 dB |

## The circuit, and the model

A voice's full scale (32768) is taken as 0.25 V, about a hot guitar pickup's level.

1. **LM308 gain stage** (non-inverting). The gain is 1 + Rf × (Y1 + Y2). Rf is the DISTORTION pot. The two legs to
   ground are 560 Ω + 4.7 µF and 47 Ω + 2.2 µF. Each leg is (1/R) times a one-pole high-pass, at 60 Hz and 1.54 kHz.
   So the bass is hardly amplified, the mids up to 180x and the highs up to 2300x. That treble-heavy gain is why the
   RAT cuts through a mix.
2. **The op-amp's bandwidth**: one pole, at the lower of two limits. One is the 100 pF across Rf. The other is the
   LM308's ~1 MHz gain-bandwidth divided by the gain. The pole is 20 kHz at DIST 0, 3.4 kHz at 64 and about 430 Hz at
   127. This is why a fully driven RAT sounds smooth rather than fizzy.
3. **The op-amp's rails** (±4.5 V on 9 V): a hard clip.
4. **The 1N914 diode pair** after 1 kΩ: a hard clip at about 0.6 V, with a tanh curve for the diodes' knee.
5. **FILTER**: 1.5 kΩ + the 100 kΩ FILTER pot into 3.3 nF, a one-pole low-pass.
6. **VOLUME**: 112 = 0 dB puts the diodes' 0.6 V at 80 % of a voice's full scale. The headroom is for the clipped
   wave, which swings past its flat tops on one side once its DC is blocked.
7. **The output's coupling capacitor**: a DC blocker at about 3.4 Hz. The treble-heavy gain clips lopsided waves
   (a saw, a kick's attack) lopsided, which leaves DC; the pedal's output capacitor blocks it.

The model is fixed-point, with no 64-bit arithmetic in the loop, as the rest of the audio code. It uses no RAM
beyond the INSERT's existing state, so the Bluetooth build's tight INSERT region is unchanged.

The model leaves out the LM308's slew-rate limit. At 44.1 kHz it would barely act on signals inside the rails.

## Tests

`tests/rat_test.c` checks the fixed-point model against a floating-point model of the same circuit:

- the coefficient tables equal the component formulas
- small signals within 0.05 dB of the circuit model from 100 Hz to 8 kHz, with the RAT's rising gain shape
- a loud 110 Hz at DIST 100: clipped flat (crest factor 1.05), 66 dB SNR against the model
- FILTER darker clockwise; corners at 32 kHz and 475 Hz
- silence stays silence; bounded at every corner even when fed 6x full scale; DIST 0 nearly clean
- no DC left on lopsided input

`tests/insert_test.c` puts RAT through the same checks as every INSERT type: MIX 0 bit for bit, MIX 50 % linear,
bounded, no DC.

`tests/target_budget.py` measures `ins_rat`'s cost on the target from the build's disassembly.
