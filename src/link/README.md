# link

Design and numbers: [docs/design/radio.md](../../docs/design/radio.md). The list of what is sent: [`channels.hpp`](channels.hpp).

The same `link_node` runs on both sides. It takes the topics of its direction, packs what is due into one frame every 50 ms, and publishes what
arrives under the same names. No other program knows that there is a radio.

## To port

`ms136_codec` from lance-2026's net-adapter, as it is, with its tests and training tool: 3.3 to 3.5 kB a scan, right to 1 mm. The placeholder in
[`encoders.cpp`](encoders.cpp) is about as small but only right to 2 mm.
