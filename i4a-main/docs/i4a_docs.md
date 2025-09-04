# i4a documentation

## Main components

```
i4a
├─ extra
│   ├─ callback
│   ├─ config
│   ├─ control
│   ├─ event
│ 
├─ internal
│   ├─ config
│   ├─ heartbeat
│   ├─ lwip_custom_hooks
│   ├─ physim
│   ├─ ring_link
│   ├─ ring_link_internal
│   ├─ ring_link_lowlevel
│   ├─ ring_link_netif
│   ├─ route
│   ├─ spi
│   ├─ utils
│   ├─ wifi
│ 
├─ routing
│   ├─ os
│   ├─ ring_share
│   ├─ routing
│   ├─ routing_config
│   ├─ shared_state
│   ├─ siblings
│   ├─ sync
│   ├─ wireless
│ 
├─ wireless
    ├─ access_point
    ├─ client
    ├─ device
    ├─ server
    ├─ shared_memory
    ├─ station
```

## Internal

Contains SPI communication and routing modules for inter-node communication.

### Config

Chip setup and config options, includes:

- Orientation(N, S, E, W, none)
- Mode(peer link, access point, root, none)
- ID(N, S, E, W, C, none, any, all)
- RX IP
- TX IP

### Heartbeat

Heartbeat payload module, the payload is broadcast periodically by each board, if  a board fails to transmit the heartbeat it will be considered as "out".

### Ring link

SPI communication setup, has 3 main queues for each chip depending on the payload type:
- Internal
- Network interface
- Low level

The main loop checks the lowlevel queue and forwards the payload to the other two if necessary.

#### Internal

Transmits and recieves payloads between nodes, 
if it recieves a payload for another station or the AP it will foward it into the ring.

#### Network interface

Transmits and recieves payloads via the network, only the AP will need to use this queue.

#### Low level

Transmits and recieves payloads via the SPI ring. Used by netif and internal.

## SPI

### RX 

The ring has a set amount of buffers in circulation, stored in two queues, one with the ones with rx data and one with the unsused ones. If is has a free buffer in the queue, then it will wait for transmission from master and fill that buffer.

It polls its master until it recieves something.

### TX

It just acts as a master, can freely transmit data to its slave when it wants to.

# New star topology implmentation

For now, the AP will not support async transmissions, only blocking. 
The async system was dropped due to the manual CS setup, meaning that the state in which the async transmission start is undefined.

The codebase is currently divided in two main areas, the AP code and the station code. Although they both share a large amount of code, it's easier to manage.

## Max speed

The mas clock speed was 12MHz with no payload corruption, with 13MHz some payloads start to corrupt. 
Therefore, the current max speed is around 12 Mbps.

## Differences between AP and station

SPI files.

### SPI implementation

#### AP

Being the master, it will transmit to the stations as it pleases, with each transmission the rx buffer is also passed. For each interrupt only the rx buffer is passed, no tx buffer.

#### Station

Being the slave, it will follow the original i4a implementation and poll the master for rx. For transmission it will use interrupts and pass both rx and tx buffers.
