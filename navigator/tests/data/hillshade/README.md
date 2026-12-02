# Hillshade tile fixture

`hillshade-z5-x23-y13.webp` is one tile (z5, x23, y13: the Himalaya around
Everest) read unchanged from the project's hillshade archive
`https://maps.navrobotec.in/terrain/hillshade-20261130.pmtiles`
(PMTiles v3, WebP tiles, 8-bit grayscale hillshade, azimuth 315, altitude 45,
tile size 512 + 3 px edge on each side, 518 x 518 pixels).

It is data for `tst_webp_decode`, which decodes it through `QImageReader` and
so proves the Qt WebP plugin (`qt6-image-formats-plugins`; on Windows
`mingw-w64-ucrt-x86_64-qt6-imageformats`) is installed on the CI runner. Its
SHA-256 is `9e22f3175db51be648a4f8afa23aa125c588e1037468162b2087446372b65bd3`.

## Credit

The hillshade is derived from the Copernicus DEM GLO-30:

> Copernicus DEM GLO-30 (c) DLR e.V. 2010-2014 and (c) Airbus Defence and
> Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA;
> all rights reserved.

(That is the `attribution` field of the archive's own metadata.)
