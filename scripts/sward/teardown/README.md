# Sward exploded view

The "Take it apart" section of `sward-site/` is an interactive page built with the
[teardown](https://github.com/elvarofficial/teardown) skill kit (MIT). Installed at `~/.claude/skills/teardown`.

| File | Job |
|---|---|
| `export_glb.py` | Decimates the parts of `mower_assembly.blend` and writes `sward-teardown/sward.glb` (Draco). |
| `sward-teardown/kin.js` | The exploded layout: one input `e` (0..1), every part's travel in mm. |
| `sward-teardown/mower.js` | Loads the GLB, paints it Slate Blue, measures each part, poses it from `kin.js`. |
| `sward-teardown/stage.js` | Light studio, shadow floor, camera. |
| `sward-teardown/film.js` | The auto tour as a pure function of time. |
| `sward-teardown/live.js` | Buttons, slider, part chips, drag-to-turn, labels; plays the tour when left alone. |

Rebuild:

```
DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/$(id -u)/bus systemd-run --user --scope -p MemoryMax=24G \
  ~/blender-4.2.3-linux-x64/blender -b mower_assembly.blend --python scripts/sward/teardown/export_glb.py -- scripts/sward/teardown/sward-teardown/sward.glb
node ~/.claude/skills/teardown/sims/build.mjs scripts/sward/teardown/sward-teardown
cp teardown-out/dist/sward-teardown.html teardown-out/dist/sward.glb teardown-out/dist/draco_* sward-site/teardown/
```
