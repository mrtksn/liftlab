# The drone link: any radio

LiftLab and the drone talk over one link, whatever carries it. The link program (`runner/link/dfb_link.c`) runs at both ends and takes any of these:

| Link | Ground | Drone's Pi | Notes |
|---|---|---|---|
| Wi-Fi | this computer | the Pi's Wi-Fi | fastest; alone, the page reaches the Pi directly |
| ExpressLRS 2.4 GHz | transmitter module on USB or a serial adapter | receiver on a serial port | furthest, slowest (a few hundred bytes a second) |
| ESP-NOW | ESP32 on USB | ESP32 on USB | Computers → Ground → ESP32 radio… installs it |
| Bluetooth LE | ESP32 on USB | ESP32 on USB | the same |
| nRF24L01+ | ESP32 on USB | on the Pi's SPI | the same; a 10 µF capacitor at the module |
| Serial line | serial port | serial port | a cable, fibre, laser, infrared, radio modem |
| MQTT | a broker | the same broker | no login: a private network only |

## Using it

1. **Ground → Links:** turn links on and put them in order. The first that works carries everything; the next takes over when it stops, and the first comes back when it works again. The controls also go over the second link all along.
2. **Upload** (Computers) the radio links once, over a link that works already (Wi-Fi). It puts `links.txt` on the Pi, where the `link` service (`liftlab status`) reads it.
3. **Connect to drone.** The list says how each link is.

The **phrase** must be the same at both ends. Every packet is signed with it; a recording played back is refused.

## Leaving things out on a slow link

Each link has its own:
- **Telemetry:** readings a second.
- **Log lines**, and **programs and flight logs**: on or off.

What's sent goes in this order, whatever the link: commands, then the page's short messages (Run, Stop, settings), the controls, telemetry, log lines, and last the bulk: programs, a program's note and flight logs. So a program on its way over a slow radio doesn't hold up Stop. The controls are never queued: only the newest counts, and it's sent again until it has come. When they stop for half a second (Wi-Fi off, the page closed), the drone's program does what it does without a pilot.

On ExpressLRS the first four sticks go as the radio's own channels, so they arrive even when nothing else fits. The link program also sets the module's packet rate, telemetry ratio and power, and says so when the module doesn't have one. A serial line that goes one way only needs another link beside it.

## How it fits together

```
page ─ws─ wifi_bridge.py ─udp─ dfb_link ground ═ any link ═ dfb_link air ─udp─ dfb_pi ─uart─ ESP32
```

With only Wi-Fi on, the bridge talks to `dfb_pi` directly and `dfb_link` isn't used.

- `dlink.c`: the protocol: signing, meeting, acknowledging, order, rates, taking over.
- `dfb_link.c`: the carriers. `link_cfg.h` reads the settings (`js/link.js` `linksText`).
- `esp32/`: the firmware of an ESP32 as a radio. Pins for the nRF24L01+ (SCK, MOSI, MISO, CSN, CE): ESP32 18, 23, 19, 5, 4; S3 12, 11, 13, 10, 9; C3 4, 6, 5, 7, 3.

Tests: `python3 tools/test.py link` (the protocol under loss, the radios, and the whole way from the bridge to a stand-in `dfb_pi`). They stand in for the radios; ranges and real modules haven't been measured.
