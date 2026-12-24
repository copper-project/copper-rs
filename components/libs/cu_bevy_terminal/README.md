# cu-bevy-terminal

Render a Ratatui frame into a Bevy image on desktop or WebAssembly.
The crate provides a terminal, [CopperMono fonts](assets/), split panels,
focus borders and pointer mapping. Applications own their widgets and key bindings.

Create a `terminal::CuBevyMonTerminal` with `from_options`. On layout changes,
call `resize` with the physical panel size, minimum grid in cells and font height
in pixels. Call `draw` with the application’s Ratatui drawing function, then
`update_image` on the image displayed by the panel. Use `cell_at` for clicks
and scroll events so the same margins and scaling apply in both directions.

[BevyMon](../../monitors/cu_bevymon/) provides the Copper monitor plugin.
The [drone show](../../../examples/cu_drone_show/) draws
its own console directly.

## Attribution

The TrueType rasterizer in `src/backend.rs` adapts
[soft_ratatui 0.2.0](https://github.com/gold-silver-copper/soft_ratatui)
by gold-silver-copper under Apache-2.0. Copper uses a fullscreen RGBA backend
with pixel-aligned cells, OpenType color glyphs and Bevy image upload.
