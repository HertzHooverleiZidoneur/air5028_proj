# Locally generated surface textures

All four PNGs were procedurally authored for this repository, not downloaded.
Regenerate byte-identical images with `python tools/make_surface_textures.py`
using the simulation environment (NumPy + Pillow). The fixed generator seed is 5028.

- `oak.png`: low-contrast periodic wood grain for the worktop.
- `brushed.png`: subtle neutral machining lines, tinted by each metal material.
- `rubber.png`: fine rubber grain without changing the tyre collision surface.
- `paint.png`: fine powder-coat grain for fixtures.

These are **albedo textures**, not displacement, normal maps, measured BRDFs or
changes to friction. Render properties live in `lab/servo/appearance.py`.
