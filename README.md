# FloatingBottle Sand + Water (M5StickS3) Version 2.2.0

## Included
- Standalone M5StickS3 Arduino/PlatformIO project. No PC link and no serial control.
- Two modes. Button A switches between them; Button B hides or shows the ship (water mode only).
  - **WATER** (default): a "Liquid Wave Paperweight" with two liquids and a ship.
  - **SAND**: golden dry sand in a dune.
- WATER fills **39% of the screen** and SAND fills 56%; each mode keeps its amount at all times (volume is conserved every physics tick). The scene starts level for the current tilt: a flat water surface or a full dune, at rest.
- The screen shows only the simulation: pure black background in sand mode; in water mode the dark royal blue oil layer fills the space above the water (as in the ocean picture). No top bar and no text.
- Tilt control: the gyroscope and accelerometer follow gravity. The sand and the liquids flow to the low side of the screen at any angle.

## Controls
- **Button A**: switch between WATER and SAND. Each switch starts a fresh, full scene for the new mode.
- **Button B**: hide or show the ship. This works in WATER mode only. The ship never shows in SAND mode.
- **Tilt**: rotate the device to move the sand or the liquids.

## WATER mode: Liquid Wave Paperweight ("Unsinkable" Ship)
- **Closed, full container:** a closed, incompressible, two-layer immiscible fluid: dyed water on the bottom (39% of the screen) and clear mineral oil on top. There are no air pockets. When you tilt the device, water flows down one side and pushes oil up the other side: a closed loop.
- **Density stratification:** water (about 1.00) under mineral oil (about 0.80 to 0.85). The ship sits between them (about 0.90 to 0.95). The walls act oleophilic, so water does not cling to the sides.
- **Water that feels like water:** the surface is a height field with 120 columns, stepped 64 times per 16 ms frame. A tall crest forms a near-vertical face piled against one wall, sheds a thin lip of spray droplets, then collapses into a deep trough with heavy foam and sloshes left and right. The solver does this: crest speed grows with depth, so the crest outruns the trough and the face steepens; breaking (extra drag and mixing where the front is too steep) rolls the face over and makes foam energy; small droplets are thrown off a fast steep lip and disappear as they fall back in. Waves run up the walls, reflect, and level out in a few seconds.
- **Viscosity and damping:** the mineral oil is thick. Short ripples die out quickly, while long waves roll on smoothly. A very small idle swell keeps the surface alive at rest.
- **Ship:** the ship floats on the water (oil < ship < water in density) and is carried by the flow. It follows the water surface under its hull with smoothed, damped motion: it lifts over a wave, leans with the surface slope, and does not jump or bounce. A gap limit keeps the hull on the water. It stays upright against gravity, even when the device is upside down.
- **Look:** deep royal blue oil; glowing, shimmering cyan water under a white-to-cyan foam band on the wave crests and along the surface. Every surface edge is softly blended. The ship is a small golden-hull sailing ship with white sails and a red flag.

## SAND mode
- Dry sand is a frictional (yield-stress) granular flow in the gravity frame: sand rests where the surface slope is below the **angle of repose (about 33 degrees)**; steeper slopes flow downhill, the steeper the slope the faster the flow, and the flow stops again at repose. That gives quick, smooth avalanches at any tilt angle, without a fixed grid direction. After a flip of more than 90 degrees the heap is loosened for about one second so it spreads into a fresh, flat pile instead of holding its old shape.
- Starts with a dune that fills 56% of the screen. The amount of sand never changes.
- **Look:** golden sand with a fine grain texture. The surface is lit from the upper left using its slope, the crest edge is bright, and the sand darkens with depth. Black background.

## Speed and memory
- One 240 x 135 frame buffer; the full frame goes to the display in one push. The water loop runs at 60 FPS (16 ms) with 64 physics ticks per frame; per-column slopes/foam are precomputed once per frame so the pixel loop is multiply-only.
- Sand mode only redraws and pushes a frame when the sand shape changed, and the sand freezes exactly at rest (no idle redraws).
- Water drawing uses one small pre-built noise table instead of per-pixel random numbers.
- Measured on a PC test build (same code, same compiler flags): sand step + draw is about 20% faster than version 2.0.0, and the sand stops redrawing as soon as it rests (version 2.0.0 kept moving and redrawing for hundreds of frames after a tilt). Water draw time is about the same as 2.0.0. Memory in the firmware: RAM 40.4% (132,424 bytes), flash 17.5% (584,533 bytes); slightly more than version 2.0.0 (38.2% / 17.4%).

## Build and flash
- Build with PlatformIO: `pio run` (environment `m5stick-s3`).
- `FloatingBottle_Sand_Water_0x0.bin` (project root) is the complete image to write at offset `0x0`:

```
esptool.py --chip esp32s3 write_flash 0x0 FloatingBottle_Sand_Water_0x0.bin
```

- The merged image holds the bootloader (`0x0`), the partition table (`0x8000`), the OTA data (`0xE000`) and the application firmware (`0x10000`).
