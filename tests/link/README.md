# Link proofs

Scenarios for RetroArch's link harness (`samples/link/harness`, see its
README for `make proof`). No game, patch or program is in this folder: bind
each name a scenario uses on the command line.

- `vb_comm_idle.scn`: Mario Clash (Japan, USA), which only drives COMCNT.
- `marios_tennis_mp.scn`: Mario's Tennis (Japan, USA), SHA-1
  5162f7fa9e3eae4338c53ccba641ba080c768754, patched with M.K.'s Mario's
  Tennis Multiplayer Patch v1, `multiplayer_v1.bspatch`
  (https://files.virtual-boy.com/multiplayer_v1.bspatch, SHA-1
  5bc8e9e9db2b2af87a2068dfd74a38e5e3d2fe04; thread:
  https://www.virtual-boy.com/forums/t/mario-s-tennis-multiplayer-patch/).
  Apply it with bspatch: `bspatch tennis.vb tennis_mp.vb
  multiplayer_v1.bspatch`. The patched ROM, 2 MiB, has the SHA-1
  6bf2484b981e0c134c22b00eb464b5c19d2121c8.
- `dogp_linktest.scn`: DogP's Virtual Boy Link Cable Test v1.0,
  `linktest.VB` (SHA-1 0c7eec3a0834a304d0d1c4b7623353b8e0f32e02) from
  https://files.virtual-boy.com/linktest-1.zip (posted at
  https://virtual-boy.com/?p=990893).

```sh
make -C samples/link/harness proof PROOF=/abs/tests/link/marios_tennis_mp.scn \
   BIND='vb=/abs/mednafen_vb_libretro.so tennis=/abs/tennis_mp.vb'
make -C samples/link/harness proof PROOF=/abs/tests/link/dogp_linktest.scn \
   BIND='vb=/abs/mednafen_vb_libretro.so linktest=/abs/linktest.VB'
```
