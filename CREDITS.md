# Credits

## Hand model in `hero.gif` / `hero.mp4` (v3)

- **Asset:** `generic-hand` (right hand, `right.glb`): a rigged, skinned human hand mesh (1,360 vertices, 25 WebXR hand joints)
- **Source:** WebXR Input Profiles, Immersive Web Community Group,
  https://github.com/immersive-web/webxr-input-profiles (`packages/assets/profiles/generic-hand/`),
  fetched from the npm package `@webxr-input-profiles/assets@1.0.20`
  (https://cdn.jsdelivr.net/npm/@webxr-input-profiles/assets@1.0.20/dist/profiles/generic-hand/right.glb)
- **sha256:** `291790c14f7f88a7f9bd35330c47392ed8e8d395ae6728f4bb7089f1bc1f2b96` (right.glb)
- **License:** MIT License, Copyright (c) 2019 Amazon (the assets package's own `LICENSE.md`; its README says
  "Assets are available under MIT license"). The full license text is reproduced below, as MIT requires.
- **What was changed:** the mesh was re-posed only (bone hierarchy rebuilt, a modified pen grasp set with inverse
  kinematics, the pinky animated), smoothed with subdivision, and given a nitrile-glove material. A sleeve cuff, the
  instrument, the pinky cue band and pad were added in Blender. The hand's shape was not changed.
- **Not used:** MANO (non-commercial licence) and the `oculus-hand` profile (it depicts a vendor's trademarked product).

Rendered with Blender 4.2 LTS (Cycles). Blender is GPL, but rendered output is not covered by the GPL.

### MIT License (generic-hand asset)

```
MIT License

Copyright (c) 2019 Amazon

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is furnished
to do so, subject to the following conditions:

The above copyright notice and this permission notice (including the next
paragraph) shall be included in all copies or substantial portions of the
Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS
OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY,
WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
```
