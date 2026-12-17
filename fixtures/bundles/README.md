# Exchange bundle fixtures

Hand-written `opencam-part/1` bundles (spec: `docs/formats/opencam-part.md`) for task X1.
Each `model.step` is a byte-for-byte copy of a part in `fixtures/step`. The test
`//app/cad_import:cad_import_occt_test` checks that the copies match, so regenerate both together.

| Bundle | Model | Face names | Purpose |
| --- | --- | --- | --- |
| `box_v1` | `box.step` | STEP | revision 1 of document `fixture-block` |
| `pocket_block_v2` | `pocket_block.step` | STEP | revision 2 of the same document: a pocket was added |
| `pocket_block_faces` | `pocket_block.step` | `faces.json` (9 of 15 faces) | a CAD that cannot write names into STEP; has `params.json` |

`faces.json` points come from the fixture geometry in `engine/adapters/occt/make_step_fixtures.cc`:
block 100 x 60 x 20 mm, pocket x 30..70, y 20..40, floor z 12, corner radius 5. `Face9` lies on
the pocket's corner cylinder at (30, 20), halfway round the arc.
