# The world map

`world-50m.bin` is the map the ADS-B panel draws: coastlines, land borders
and lakes of the whole world, built into `bin/tuiradio` by `make` (through
`tools/embed.cpp`), so the program never downloads anything.

| | |
|---|---|
| Source | [Natural Earth](https://www.naturalearthdata.com) 1:50m vector data, the GeoJSON copies in [nvkelso/natural-earth-vector](https://github.com/nvkelso/natural-earth-vector/tree/master/geojson) (master, `VERSION` 5.2.0-pre), fetched 2026-12-02 |
| Files | `ne_50m_coastline.geojson` (sha256 `271f1c4c…`), `ne_50m_admin_0_boundary_lines_land.geojson` (`2faac4f6…`), `ne_50m_lakes.geojson` (`d350b759…`) |
| License | Public domain ("No permission is needed to use Natural Earth"). Made with Natural Earth. |
| Content | 3 layers: coast 1,429 lines / 60,416 points, border 393 / 19,758, water 465 / 18,614 |
| Size | 280,817 bytes (sha256 `63b17716…`) |
| Resolution | 1/1000 degree (about 110 m); points closer than that to the previous one dropped |

## Making it again

```bash
make bin/mapgen
bin/mapgen data/maps/world-50m.bin \
    coast:ne_50m_coastline.geojson \
    border:ne_50m_admin_0_boundary_lines_land.geojson \
    water:ne_50m_lakes.geojson
```

The format (`TRWMAP01`, layers of polylines as zigzag varint steps) is
described in `tools/mapgen.cpp` and read by `src/app/WorldMap.cpp`.
