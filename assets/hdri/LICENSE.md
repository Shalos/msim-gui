# Environments

High dynamic range panoramas (Radiance `.hdr`, equirectangular) that light a scene: `Environment.hdri` names one by
its path relative to the model file.

| File | Source | Authors | License |
|---|---|---|---|
| `kloofendal_48d_partly_cloudy_puresky_1k.hdr` | [Kloofendal 48d Partly Cloudy (Pure Sky)](https://polyhaven.com/a/kloofendal_48d_partly_cloudy_puresky) from Poly Haven, the 1k (1024x512) `.hdr` file, unchanged (1435119 bytes, SHA-256 `fd94c84997b8a3c353b62c2125a9b44e19509956986a126e472684432a02d798`) | Greg Zaal, Jarod Guest | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) (public domain; https://polyhaven.com/license) |

The sun of this panorama stands 48 degrees above the horizon, in the direction (0.553, 0.743, 0.377) of a scene
whose environment is not rotated (texel 609, 119: the brightest of the file).

More environments: `python3 tools/fetch_hdri.py <Poly Haven asset id> [--resolution 1k]` downloads one into this
directory and prints the row for this table. Every Poly Haven asset is CC0. The build and the tests never download
anything: they use what is committed here.
