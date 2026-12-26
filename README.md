# vpcc
This filter decodes point clouds compressed with V-PCC, MPEG's video-based point cloud coding (ISO/IEC 23090-5), and gives them as PLY files that the mesh3d filter draws.

## How to use it

Name both filters: `with="vpcc_1;mesh3d_1"`. In an image the cloud is drawn from a
fixed point of view; in an interactive canvas it is a scene that is turned by hand,
which takes a full solver and mesh3d 1.5.2 or later, and shows 80,000 of its points at
most.

## What is read

V-PCC cuts a cloud into patches, projects them onto planes, and codes what they give
as videos: which pixels are occupied, how deep the points are, their colours. The file
is what MPEG's test model, [TMC2](https://github.com/MPEGGroup/mpeg-pcc-tmc2), writes:
the units of the V3C stream one after the other (annex C of the standard). There is no
usual extension for it; `.vpcc` is the one taken here, and a file is also recognised by
its first bytes.

| | Read | Not read |
|---|---|---|
| Videos | HEVC, 4:2:0 and 4:4:4, 8 bits and more | AVC and VVC; the screen content tools of HEVC; several videos packed into one |
| Geometry | one or two maps in one video or in two, relative or not, interleaved pixels, planes at 45 degrees, tiles | more than two maps |
| Points out of the patches | raw points, points between two maps, in the main or in auxiliary videos | |
| After the decoding | local reconstruction, smoothing of the positions and of the colours, synthesis of the occupancy | |
| Attributes | colours | other attributes: reflectance, normals, transparency... |
| Sequences | the first cloud | the following ones |
| Container | none | V-PCC in ISO base media files (ISO/IEC 23090-10); MPEG immersive video, which has the same envelope |

## Checks

- 28 encodings that cover the tools above were compared with what the test model
  itself decodes: the same points, in the same order, and the same colours. Three of
  them differ, those that carry raw points in auxiliary videos: there the points and
  the colours given here are exactly those of the source, which was coded without
  loss, and those of the test model (release 28.0) are not.
- 31 000 damaged files, run natively with the address and undefined behaviour
  sanitizers of clang: none crashes or runs forever.
- 250 000 points decode in about one second.

## Licence and patents

The module joins filter sources under LGPL-2.1-or-later, libde265 under
LGPL-3.0-or-later and algorithms of the test model, under BSD-3-Clause: see `LICENCE`.
None of these licences grants patent rights. V-PCC is a recent standard, its videos are
coded in HEVC, and using it may take licences from the holders of patents on both.

## Building the library

`lib/libde265.a` is libde265, unmodified, built with WebAssembly exceptions and on the
module's own copy of the C++ library; `build_thirdparties.sh`, in the third-party
libraries of the player, builds it.

## Requirements

[CMake](https://cmake.org/) is used as a build system. To install it, follow
[Debian build instructions](developing_in_debian.md).

[Emscripten SDK](https://emscripten.org/) is required for building
WebAssembly artifacts. To install it, follow the
[Download and Install](https://emscripten.org/docs/getting_started/downloads.html)
guide:

```bash
cd $OPT

# Get the emsdk repo.
git clone https://github.com/emscripten-core/emsdk.git

# Enter that directory.
cd emsdk

# Download and install the latest SDK tools.
./emsdk install latest

# Make the "latest" SDK "active" for the current user. (writes ~/.emscripten file)
./emsdk activate latest
```

## Building the accessor

```bash
# Setup EMSDK and other environment variables. In practice EMSDK is set to be
# $OPT/emsdk.
source $OPT/emsdk/emsdk_env.sh

# Assuming you are in the root level of the cloned repo :
emcmake cmake .
emmake make
```

Once built, you can use and distribute vpcc_1.wasm with your universal tags.

## Documentation

For more details, please visit our documentation at https://bevara.com/documentation/develop/.
