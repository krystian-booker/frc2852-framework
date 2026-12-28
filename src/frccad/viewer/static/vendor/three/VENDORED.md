# three.js 0.188.0

Copied without changes, so the viewer needs no internet access, no npm and no build step.

- Source: <https://registry.npmjs.org/three/-/three-0.188.0.tgz>
- sha256 of that archive: `6a831e501974e52888e996ef7f02dd6e4d964e469717f3171249a14049d8b8d9`
- Licence: MIT, in `LICENSE`

| File here | File in the archive | sha256 |
| --- | --- | --- |
| `three.module.js` | `package/build/three.module.js` | `39285d39d35cc2200d6f702a4ecdd72289ee905fdc47efee823b3b254221e25d` |
| `three.core.js` | `package/build/three.core.js` | `d1b39908842386771ba74ea324af1e0e9778f9c3667a95fb2e4bef07038519a7` |
| `OrbitControls.js` | `package/examples/jsm/controls/OrbitControls.js` | `8801a6fbfe0775849c8f2abb0708c102517168520a777ee91c7770d8fa03de01` |
| `LICENSE` | `package/LICENSE` | `8b378ebe60e2fe500158cb0ac71cb5e8b7d92953c2abcc63a0eb90499653b5bc` |

To update: download the archive for the new version, replace the four files, update this page, then run
`uv run pytest tests/test_viewer.py`. The tests compare the files with this table.
