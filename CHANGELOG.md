# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]

## [0.0.5](https://github.com/OxideAV/oxideav-vrml/compare/v0.0.4...v0.0.5) - 2026-12-27

### Other

- Require oxideav-core 0.3

## [0.0.4](https://github.com/OxideAV/oxideav-vrml/compare/v0.0.3...v0.0.4) - 2026-12-13

### Other

- Use iterator-based loops for strict Clippy on Rust 1.100

## [0.0.3](https://github.com/OxideAV/oxideav-vrml/compare/v0.0.2...v0.0.3) - 2026-11-07

### Other

- API hygiene: non_exhaustive option records, Document and growable enums

### Changed

- `#[non_exhaustive]`: the enums `Error`, `ast::NodeOrigin`, `TextureEmbedding`, `syntax::Dialect` and `syntax::TokenKind`; the records `EncodeOptions`, `ExpandLimits`, `ConvertOptions`, `Tessellation`, `ast::Document`, `ast::ProtoInstance` and `syntax::Token`. Code outside the crate builds the option records with `Default` plus the `with_*` setters (and `Document` with `Document::new`) and needs a `_ =>` arm when matching the enums. `ParseOptions`, `ParseLimits`, `WriteOptions`, `FieldData`, `FieldBinding` and the AST declaration records stay exhaustive for now because a sibling crate still builds / matches them directly; `AccessType`, `Scalar` and `BodyElement` (fixed by the grammar) and the `Image` value type are unchanged.

### Added

- `with_*` setters for every field of `EncodeOptions`, `ExpandLimits`, `ConvertOptions`, `Tessellation`, `ParseOptions`, `ParseLimits` and `WriteOptions`.

## [0.0.2](https://github.com/OxideAV/oxideav-vrml/compare/v0.0.1...v0.0.2) - 2026-10-24

### Fixed

- write/parse fixed point for interleaved node bodies; non-finite extras re-encode

### Other

- edition 2024, MSRV 1.95

### Fixed

- `write(parse(text))` was not a fixed point when a node body
  interleaved field statements with Script-style interface declarations
  or nested `PROTO` statements: the writer emitted declarations first,
  so a field the parser had typed by shape (`J 2` before
  `eventIn MFVec2d J`) re-parsed under the declared type and failed
  (scheduled Fuzz, `syntax_roundtrip`, 2026-10-18 .. 2026-10-24). The
  AST now records the body interleaving (`Node::body_order`,
  `ast::BodyElement`), the parser fills it, PROTO expansion carries it,
  and the writer follows it (ISO/IEC 14772-1 Annex A
  `scriptBodyElement`, §4.8.4). Regression tests in `tests/hostile.rs`.
- Encoder output did not re-decode when a preserved environment node
  (Fog / Background / NavigationInfo / WorldInfo) carried a non-finite
  component (`1e999` → +inf): the extras JSON rendered it as `null`,
  the encoder dropped it and wrote an incomplete `color`. Non-finite
  numbers are now exported as `0` (the writer's convention), JSON
  re-import keeps component positions and lets a short single value
  fall back to the schema default, and the writer pads / truncates
  single-valued fields so programmatically built values always parse.

### Changed

- edition 2024, MSRV 1.95
- `ast::Node` is `#[non_exhaustive]` (construct it with `Node::new`).

## [0.0.1](https://github.com/OxideAV/oxideav-vrml/compare/v0.0.0...v0.0.1) - 2026-10-04

### Fixed

- compile when mesh3d/registry is enabled by another crate but ours is off

### Other

- EXTERNPROTO instantiation through a resolver
- decode + syntax_roundtrip harnesses, hostile-input tests, two fuzz fixes
- VRML97 <-> Scene3D decoder and encoder
- VRML97 lexer, typed parser, writer, PROTO expansion + generic AST

### Added

- Crate scaffold.
- `syntax` + `ast`: format-generic VRML97 (ISO/IEC 14772-1 Annex A)
  lexer, typed recursive-descent parser, writer and PROTO expander.
  All SF/MF field types, `DEF` / `USE` (arena ids, sharing preserved),
  `PROTO` / `EXTERNPROTO` with `IS` mapping, `ROUTE` (resolved to node
  ids), Script-style body interface declarations, MF values with or
  without brackets, comments, unknown node types preserved with
  inferred field types. Pluggable `NodeCatalog` (the 54 standard VRML97
  node interfaces built in) and an `X3dClassic` dialect (X3D access
  keywords, field types, `PROFILE` / `COMPONENT` / `META` / `UNIT` /
  `IMPORT` / `EXPORT`) for reuse by an X3D ClassicVRML reader.
  Hostile-input caps (`ParseLimits`, `ExpandLimits`): nesting depth,
  node / PROTO counts, field sizes, SFImage dimensions, exponential
  PROTO expansion.
- `convert` + `VrmlDecoder`: VRML97 → `Scene3D` (Y-up, metres).
  Grouping nodes (Transform incl. center / scaleOrientation, Group,
  Anchor, Billboard, Collision, Switch, LOD, Inline via `UrlResolver`),
  IndexedFaceSet (crease-angle normals with vertex splitting, concave
  ear clipping, ccw / solid / convex hints, per-vertex / per-face colour
  and normal bindings, default texture mapping), IndexedLineSet,
  PointSet, ElevationGrid, Extrusion (§6.18 SCP algorithm), tessellated
  Box / Sphere / Cone / Cylinder with spec texture layout, Material →
  metallic-roughness (originals in extras), ImageTexture / PixelTexture
  (→ PNG) / MovieTexture / TextureTransform, Viewpoint, lights,
  Background / Fog / NavigationInfo / WorldInfo extras, TimeSensor +
  Position / Orientation / CoordinateInterpolator ROUTEs → animation
  channels and morph targets; gzip input; Latin-1 fallback.
- `VrmlEncoder`: `Scene3D` → VRML97 text (or gzip) with DEF / USE for
  shared meshes and appearances, IndexedFaceSet / IndexedLineSet /
  PointSet, Viewpoint, lights, PixelTexture / `data:` URI textures and
  TimeSensor + interpolator + ROUTE animations; `register()` for the
  mesh3d registry (`vrml`, `wrz`).
- cargo-fuzz harness (`fuzz/`: `decode`, `syntax_roundtrip`) with the
  fixtures as seeds and the daily org fuzz workflow; configurable
  per-geometry generation cap (`ConvertOptions::max_generated`).
- `expand_protos_resolving`: EXTERNPROTO instantiation from fetched
  implementation files (`#name` fragment or first PROTO, §4.9.3); the
  decoder uses its `UrlResolver` for it.

### Fixed

- Header comment split after the third header word (fuzz finding).
- Inferred float fields of unknown nodes keep a float spelling on
  output so they re-infer with the same type (fuzz finding).
