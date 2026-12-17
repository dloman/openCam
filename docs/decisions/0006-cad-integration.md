# 0006 CAD integration: a standalone app fed by "Send to openCam" plugins for every CAD

Status: direction accepted by the founder 2026-12-15 (task H4); plugin licensing accepted
2026-12-16; the exchange bundle and plugin order below are proposed. Date: 2026-12-15.

## Problem

openCam does not model parts (build-plan/01: "import from CAD instead"). Users design in
SolidCraft, FreeCAD, Fusion, Onshape, SolidWorks, and others, and change their parts after
programming them. Plain STEP import works with every CAD but has two gaps:

1. **Friction.** Export, find the file, import, every time the part changes.
2. **Lost face identity.** A re-exported STEP file renumbers faces, so operations lose the faces
   they were attached to. RFC 0005 lets the kernel read face names from STEP, but most CAD
   systems do not write persistent names into STEP; only some (SolidCraft) do.

A single deep integration (for example a CAM workspace inside SolidCraft) would tie the project
to one CAD, and SolidCraft's plugins cannot reach exact geometry or run our C++ engine.

## Decision

1. **openCam is a standalone desktop app.** It owns projects, operations, simulation, and posts.
   It reads models only from STEP (exact B-rep through the GeometryKernel port), plain or inside
   an exchange bundle.
2. **Every CAD gets a thin "Send to openCam" plugin.** The plugin exports the active part and
   hands it to openCam. It contains no CAM code and no engine code; it can be written in
   whatever the CAD requires (Python, C#, TypeScript, Rust).
3. **One CAD-neutral exchange bundle** carries the part, so openCam has one import path for
   all plugins (below).
4. **Re-sending updates the project.** openCam recognises a bundle from the same source document,
   replaces the model, and moves every operation to its faces again by face name. Faces it cannot
   find are reported and the affected operations are marked as needing attention; they are never
   dropped or reattached silently (safety: a wrong face means a wrong toolpath).
5. **Plain STEP stays first class.** Without a plugin, users import STEP; re-import then falls
   back to matching faces by geometry (future work, build-plan/08 R1).

## The exchange bundle (proposed)

A zip file `<name>.ocpart` (or the same layout as a folder):

| File | Content |
| --- | --- |
| `manifest.json` | `format: "opencam-part/1"`, source CAD name and version, document and part identifiers, revision or timestamp from the CAD, units, plugin name and version |
| `model.step` | STEP AP242 (AP214/AP203 accepted) exported by the CAD, exact B-rep |
| `faces.json` (optional) | for CADs that cannot write face names into STEP: one entry per face with the CAD's persistent face ID, a point strictly inside the face, its normal there, and the surface type |
| `params.json` (optional) | named CAD parameters and their values, for setup sheets and later templates |

How faces get names, in order:
- **Names in STEP** (SolidCraft's `persistent_face_names`): used as is (RFC 0005).
- **`faces.json`**: openCam assigns each STEP face the ID of the entry whose point lies on it,
  using the port's tessellation with face IDs (no further port change). The plugin knows the
  CAD's persistent face IDs; the point ties them to the exported geometry without needing the
  CAD's STEP writer to cooperate.
- **Neither**: faces are unnamed; re-import falls back to geometric matching.

**Delivery.** The plugin writes the bundle to openCam's inbox folder (works inside sandboxes that
only grant folder access, such as SolidCraft's plugin runtime) and, where the CAD allows it,
starts or signals openCam (`opencam open <bundle>`). A live link (loopback socket, "re-send on
save") can come later on top of the same bundle.

## Plugin licensing (accepted 2026-12-16)

Plugins run inside other programs, several of them proprietary (Fusion, SolidWorks). Loading
AGPL code into a proprietary host's process is a licensing grey area, and SolidCraft's
maintainers do not accept copyleft code. Proposal: **plugins are Apache-2.0**, kept under
`plugins/<cad>/`, with no engine code, talking to openCam only through bundle files. The engine
and app stay AGPL-3.0-or-later. CLAUDE.md and `check_license_headers.py` carry the exception:
files under `plugins/` must be Apache-2.0, every other file we own AGPL-3.0-or-later. The lawyer
review (H2, LIC1) should still confirm it.

## Plugin order (proposed)

1. **SolidCraft:** writes persistent face names into STEP already and has a plugin runtime and a
   CLI; the founder's main CAD. Proves the whole loop.
2. **FreeCAD:** open source, Python, large community, and our post processors come from it
   (decision 0004). Needs `faces.json` (FreeCAD's element map gives face names that survive
   many edits).
3. **Fusion:** the commercial reference in build-plan/01. Python add-in; faces.json from the
   API's entity tokens.
4. **Onshape, SolidWorks:** later. Onshape through its REST API (deterministic face IDs),
   SolidWorks through its add-in API (persistent references).

The API details for 2 to 4 are from the vendors' documentation and must be confirmed in each
plugin's task.

## Consequences

- **App work comes first:** a model import with the bundle, inbox, and re-send remapping needs
  the project file (A1) and a viewer (A3). Task X1 builds the import side against plain files.
- **SolidCraft facts** (from its repository, 2026-12-15; it is pre-1.0 and changes daily): Rust,
  MIT OR Apache-2.0; own B-rep kernel (not OCCT); `.sc` files store history only, so geometry
  always comes through its STEP export; plugins are WebAssembly components with no network,
  granted folders only, and mesh-only geometry access; its roadmap plans another CAM project
  (CamCraft) as an in-app workspace. A send plugin needs none of the missing plugin features.
- **No port change** beyond RFC 0005: faces.json matching uses `tessellate()` with face IDs.

## Alternatives considered

- **CAM inside one CAD (SolidCraft workspace or plugin):** deepest integration for one CAD, but
  plugins there cannot reach exact geometry or run the engine, the plugin API is unstable, and
  every other CAD's users are left out.
- **STEP only, no plugins:** works everywhere, but keeps the friction and loses face identity on
  every change.
- **Native CAD file readers:** history-based formats (`.sc`, `.FCStd`, `.f3d`, `.sldprt`) need
  their own CAD to rebuild geometry; commercial translators are proprietary and costly.
- **Live geometry streaming (no files):** best interactivity, but a different protocol per CAD;
  the bundle can gain a live link later without changing the import path.
