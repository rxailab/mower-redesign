# Sward site images

The Sward site (`sward-site/`) shows the ORIGINAL, unmodified mower (`mower_assembly.blend`) in the Slate Blue scheme
(`scripts/airaj/palettes_extra.json`: slate-blue satin shell, dark graphite body, cyan wheel light). The page layout follows a
minimal, light product-page style: a very large name behind the product, floating renders, a dark band, a "closer look" panel.

1. Renders (Blender 4.2, Cycles), from the repo root; one job at a time:

   ```bash
   B=~/blender-4.2.3-linux-x64/blender; R=/path/to/renders
   CV='low34=1.75:-1.15:0.42:0:0:0.12:50;rear34=-1.35:-1.15:0.85:0:0:0.11:60;top3=0.6:-0.9:2.2:0:0:0.1:60;headon=2.4:0:0.42:0:0:0.12:70;sidelow=0.05:-2.3:0.28:0:0:0.13:70;wheel3=0.75:-1.1:0.32:0.1:-0.2:0.12:70;sensor2=0.95:-0.35:0.42:0.29:0.0:0.2:75;panel2=-0.55:-0.35:0.85:-0.06:0.0:0.24:70;stopr=-0.30:-0.20:0.52:0.0:0.0:0.25:95;topdown=0.0:0.0:2.6:0:0:0.1:60'
   PALETTE=slate RING_E=3 CUSTOM_VIEWS="$CV" $B -b mower_assembly.blend -P scripts/airaj/render_r1.py -- $R/s hero,low34,side,front,rear34,top3,headon,sidelow,wheel3,sensor2,panel2,stopr,topdown 2200 64
   PALETTE=slate RING_E=3 DOCK=1 $B -b mower_assembly.blend -P scripts/airaj/render_r1.py -- $R/d dockhero 2200 64
   ```

   `RING_E=3` makes the wheel light brighter than the blend's 1.4; much higher goes white under AgX.

2. Bake to WebP: `python scripts/sward/bake.py $R sward-site/assets/img`
   (cut-outs keep only the contact shadow; the spec side view has no shadow so the dimension lines in the CSS line up with the body.)

3. Garden photos: `src/garden_refs.jpg` is the 2 x 2 sheet of concept photos supplied with the brief (each panel about 600 x 400,
   baked at 2x). `src/studio_refs.jpg` is the matching studio sheet, kept as the colour reference. Replace them with generated
   photos (HAI image API, see `scripts/airaj/README.md` for the reference-image approach) once the API quota is available again.
