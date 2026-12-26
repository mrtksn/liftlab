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

Each radio is a type with its behaviour in code: how much it has room for with its settings, and how late a message comes
([types.md, "Radios"](types.md#radios)). **Edit its type…** on its row makes one of your own, on the same carrier: another module, a
better antenna. The link program at both ends keeps to that room.

The **phrase** must be the same at both ends. Every packet is signed with it; a recording played back is refused.

## Leaving things out on a slow link

Each link has its own:
- **Telemetry:** readings a second.
- **Log lines**, **programs and flight logs**, and **camera pictures**: on or off.

What's sent goes in this order, whatever the link:

1. Run and Stop
2. commands (where to go is one)
3. the page's other short messages (settings, questions)
4. the controls
5. telemetry
6. Navigation's light map
7. log lines
8. the cameras' pictures
9. programs, a program's note and flight logs

So nothing that is big or comes often holds up Stop. Of some things only the newest counts: the controls, the goal, each layer of the light map, each camera's picture. A newer one takes the place of the one that waits; one that has begun to go is let finish, else nothing would ever arrive over a slow radio. The controls are sent again until they have come. When they stop for half a second (Wi-Fi off, the page closed), the drone's program does what it does without a pilot.

### Navigation over a radio

Its light map asks for 14 KB a second, two cameras' pictures (160 × 120, 4 a second each) for 32 KB more. What a radio has no room for comes later, not never:

| | map lines a second (of 52) | Stop, beside it |
|---|---|---|
| ESP-NOW | 52 | 0.05 s |
| ESP-NOW, long range | 33 | 0.12 s |
| Bluetooth LE | 32 | 0.19 s |
| nRF24L01+, 1 Mbit/s | 11 | 0.13 s |
| nRF24L01+, 250 kbit/s | 3 | 0.19 s |

(The protocol on simulated radios that lose 8 % of the packets: `runner/link/test_dlink.c`. Not measured on real ones.) Over the last two a layer is one to four seconds old: fly slowly there. Pictures from the drone's own cameras need Wi-Fi, ESP-NOW or MQTT.

On ExpressLRS the first four sticks go as the radio's own channels, so they arrive even when nothing else fits. The link program also sets the module's packet rate, telemetry ratio and power, and says so when the module doesn't have one. A serial line that goes one way only needs another link beside it.

## How it fits together

```
page ─ws /lab─┐
              ├ wifi_bridge.py ─udp─ dfb_link ground ═ any link ═ dfb_link air ─udp─ dfb_pi ─uart─ ESP32
map  ─ws /map─┘
```

Two may be on the line: LiftLab's page, and with Navigation on Room Survey, which makes the map (`survey/live_drone.py`). Both hear the drone. Room Survey may only send the map and ask for pictures; it says which readings it
needs, and they come even if the page leaves them out. The page gone, the controls stop as ever.

Jobs of your own ([jobs](jobs.md)) use the same line. Each of their messages says who it is for, and the bridge and `dfb_pi` pass it on to the jobs program at their end. Of their
values only the newest waits, one of each group, and they take turns with the telemetry; their code goes as a file, after everything else.

With only Wi-Fi on, the bridge talks to `dfb_pi` directly and `dfb_link` isn't used.

- `dlink.c`: the protocol: signing, meeting, acknowledging, order, rates, taking over. The order is the sender's alone, so the two ends needn't be of the same day.
- `dfb_link.c`: the carriers, and which place in the order each message has. `link_cfg.h` reads the settings (`js/link.js` `linksText`):
  a `link=` line each, and `#room=KIND,BYTES` where a radio of yours has another room than LiftLab's own. An older link program
  takes that line for a comment and keeps to its own figure.
- `esp32/`: the firmware of an ESP32 as a radio. Pins for the nRF24L01+ (SCK, MOSI, MISO, CSN, CE): ESP32 18, 23, 19, 5, 4; S3 12, 11, 13, 10, 9; C3 4, 6, 5, 7, 3.

Tests: `python3 tools/test.py link` (the protocol under loss, the radios, and the whole way from the bridge to a stand-in `dfb_pi`). They stand in for the radios; ranges and real modules haven't been measured.
