# `opencam-part/1`: the CAD exchange bundle

Status: version 1, written for task X1 (decision 0006). Reader: `app/cad_import/bundle.h`.
Example bundles: `fixtures/bundles/`.

A "Send to openCam" CAD plugin exports the active part as a bundle and hands it to openCam.
openCam reads parts only from bundles or plain STEP files, so one reader serves every CAD.

## Layout

A bundle is a folder. The zipped form `<name>.ocpart` holds the same files at the root of the
archive; openCam does not read zipped bundles yet (task X1 follow-up), so plugins write folders
for now.

| File | Required | Content |
| --- | --- | --- |
| `manifest.json` | yes | what the bundle is and where it came from |
| `model.step` | yes | the part as exact B-rep: STEP AP242, AP214 or AP203; one solid |
| `faces.json` | when `faceNames` is `"faces"` | a point on each named face |
| `params.json` | no | named CAD parameters, for setup sheets |

Other files are ignored. All JSON files are UTF-8, RFC 8259; duplicate keys are an error.

## `manifest.json`

```json
{
  "format": "opencam-part/1",
  "source": {
    "cad": "SolidCraft",
    "cadVersion": "0.4.1",
    "document": "3f2c…",
    "part": "body-1",
    "revision": "2026-12-16T10:31:07Z"
  },
  "plugin": {"name": "opencam-send-solidcraft", "version": "1.0.0"},
  "units": "mm",
  "faceNames": "step"
}
```

| Key | Required | Meaning |
| --- | --- | --- |
| `format` | yes | exactly `"opencam-part/1"` |
| `source.cad` | yes | CAD product name |
| `source.cadVersion` | no | CAD version string |
| `source.document` | yes | the CAD's persistent ID for the document; must not change when the document is renamed or moved |
| `source.part` | yes | the part, body or component within the document; persistent like `document` |
| `source.revision` | no | the CAD's revision or save time, shown to the user; not compared |
| `plugin.name`, `plugin.version` | yes | the plugin that wrote the bundle, for bug reports |
| `units` | yes | the CAD document's display units: `"mm"`, `"cm"`, `"m"` or `"in"`. For display only: geometry units come from `model.step`'s own unit declaration, and `faces.json` is always in mm |
| `faceNames` | yes | where face names come from: `"step"`, `"faces"` or `"none"` (below) |

Two bundles are **the same source** when `source.cad`, `source.document` and `source.part`
are equal. A bundle from the same source as a part already in a project is a re-send: it
replaces the model and moves operations to their faces by name.

## Face names

Operations refer to faces. When the part changes in the CAD and is sent again, openCam needs
to find the same faces in the new model. It does that only through names that the CAD keeps
stable across edits; it never guesses from geometry in this format.

- `"step"`: the CAD writes its persistent face names into `model.step` as the name of each
  `ADVANCED_FACE` (RFC 0005; SolidCraft's `persistent_face_names` does this).
- `"faces"`: the CAD cannot write names into STEP, so the plugin lists faces in `faces.json`
  and openCam finds each one in the model.
- `"none"`: no names. The part imports, but operations cannot follow a re-send; openCam marks
  them as needing attention instead.

A name should be on one face only. Names on several faces (for example CATIA's body name on
every face) import with a warning, and faces carrying them cannot follow a re-send.

### `faces.json`

```json
{"faces": [
  {"id": "Face7", "point": [50, 30, 12], "normal": [0, 0, 1], "surface": "plane"},
  {"id": "Face9", "point": [31.4644660941, 21.4644660941, 16], "normal": [0.7071067812, 0.7071067812, 0], "surface": "cylinder"}
]}
```

| Key | Required | Meaning |
| --- | --- | --- |
| `id` | yes | the CAD's persistent face ID; unique within the file; non-empty |
| `point` | yes | a point on the face, in mm, in `model.step`'s coordinate frame, at least 0.1 mm from the face's boundary |
| `normal` | yes | the outward normal of the solid at `point` (pointing out of the material), unit length within 1e-6 |
| `surface` | no | `"plane"`, `"cylinder"`, `"cone"`, `"sphere"`, `"torus"`, `"bspline"` or `"other"` |

Faces without an entry are unnamed. openCam tessellates the model and assigns an entry to the
face whose triangles lie within the tessellation's chordal tolerance plus 0.01 mm of `point`
with a normal within its angular tolerance plus 0.1 rad of `normal`. The import fails, listing
every problem, when an entry matches no face, matches several faces, or two entries match the
same face. A `surface` that differs from the kernel's reading of the face is a warning only.

## `params.json`

```json
{"parameters": [
  {"name": "PocketDepth", "value": 8, "unit": "mm"},
  {"name": "Material", "value": "6061-T6"}
]}
```

`name` (required), `value` (required, number or string), `unit` (optional). Kept in file order.

## Versioning

- `format` carries the major version. A reader rejects any other major version
  (`kUnsupported`), so a breaking change means `opencam-part/2`.
- Within version 1, later revisions of this document may only add optional keys and optional
  files. Readers ignore unknown keys and report them as warnings; writers must not rely on
  them being read.

## Errors

The reader reports every problem it finds in one message, one per line, each starting with the
file and JSON path (`manifest.json.source.document: missing`). Codes: `kNotFound` (folder,
`model.step`, `manifest.json`, or a `faces.json` the manifest asks for is missing),
`kUnsupported` (other format version), `kParse` (malformed JSON, missing keys, wrong types),
`kInvalidArgument` (bad values: unknown units or `faceNames`, duplicate face IDs, non-unit
normals, points that match no face or several).

## Delivery: the inbox (contract; the app side waits for task A3)

Plugins that cannot start programs (SolidCraft's sandbox only grants folders) deliver through
an inbox folder:

| OS | Inbox |
| --- | --- |
| Linux | `$XDG_DATA_HOME/opencam/inbox` (default `~/.local/share/opencam/inbox`) |
| macOS | `~/Library/Application Support/openCam/inbox` |
| Windows | `%LOCALAPPDATA%\openCam\inbox` |

1. The plugin writes the bundle to `<inbox>/<name>.partial/` and renames it to
   `<inbox>/<name>/` when complete; the rename makes it appear in one step. `<name>` should be
   unique, for example the part name plus a timestamp.
2. openCam ignores entries ending in `.partial` and names starting with `.`. It imports the
   others in name order, whether it was running or starts later.
3. After importing, openCam moves the bundle to `<inbox>/imported/`; when the import fails, to
   `<inbox>/failed/` with the error message written beside it as `<name>.error.txt`.

Where the CAD allows running programs, a plugin may instead start `opencam open <bundle>`.
