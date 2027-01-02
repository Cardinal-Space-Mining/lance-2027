# link

Design and numbers: [docs/design/radio.md](../../docs/design/radio.md). The list of what is sent: [`channels.hpp`](channels.hpp).

The same `link_node` runs on both sides. It takes the topics of its direction, packs what is due into one frame every 50 ms, and publishes what
arrives under the same names. No other program knows that there is a radio.

## The scans

They are four fifths of what is sent. [`scan_codec`](scan_codec/scan_codec.hpp) sends one in about 3.7 kB, right to 1 mm, with the reflectors. Ghosts and dust stay behind: mission control gets
no return there. zstd alone needs 6.6 kB.

It rests on tables of how often which value comes, counted in recordings of spring 2026. Did the sensor's place or settings change? Ask whether new ones are worth it, last recording as
the test:

```sh
pixi run tools/in_workspace ros2 run lance train_scan_codec A.mcap B.mcap
B.mcap: 4780 scans, 3685 bytes each now, 3657 with new tables from 4765 scans
```

KSC's recordings would save 1 %, so they weren't changed. With `--write src/link/scan_codec/scan_codec_tables.hpp 3` they are, and then both sides need the new build: a scan from another one is
refused, and the log says so.
