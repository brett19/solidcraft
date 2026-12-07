# solidcraft-values

SolidCraft's plain value types. Every SolidCraft crate takes them from here, never from
`cad_values` or a kernel crate, so moving to scx-num's types is a change to this crate and the
code that uses it, not to imports ([docs/scx-value-types.md](../../docs/scx-value-types.md)).
Today the types are `cad_values`'s, re-exported.

## API

| Item | What it is |
|---|---|
| `Vec2`, `Vec3` (and `vec`) | Points and vectors |
| `Plane` (and `plane`) | A sketch plane: origin and axes |
| `Seg2`, `Loop2`, `Region2` (and `profile`) | Planar profiles: segments, closed loops, a region with its holes |
| `Mesh`, `MeshBufferLimits` (`mesh`) | The display mesh from the kernel's tessellation to the viewport, and the counts a consumer of its buffers accepts |
| `wire::Arr` | SolidCraft's saved form of scx-num's points, vectors and unit vectors: the array of their coordinates, as `cad_values` saves them |
