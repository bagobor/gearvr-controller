# Architecture

How the library is put together, and how the controller's data gets from its radio to
whatever a program does with it. For the bytes themselves, see
[How the controller talks](protocol.md).

Everything that uses the library is called a **client** here. This repository has three:
the terminal demo, the graphical demo, and the graphical demo's web page. They differ in
what they draw, not in how they use the library, so the diagrams show one.

The diagrams use one colour per kind of thing:

```mermaid
flowchart LR
    H(["Hardware"]):::hardware ~~~ L["The library"]:::library ~~~ C["A client"]:::client ~~~ X["Other people's code<br/>and services"]:::external ~~~ S[/"What comes out"/]:::output

    classDef hardware fill:#f5c95f,stroke:#a8790a,color:#1b1f27,stroke-width:2px
    classDef library fill:#3b68b5,stroke:#24457f,color:#ffffff,stroke-width:2px
    classDef client fill:#2f8558,stroke:#1d5a3a,color:#ffffff,stroke-width:2px
    classDef external fill:#5b6472,stroke:#3b424d,color:#ffffff,stroke-width:2px
    classDef output fill:#b8455f,stroke:#7f2a3e,color:#ffffff,stroke-width:2px
```

## The whole picture

A client can get the controller's data in three ways. All of them end in the same place:
a `Packet`, which the client feeds to an `Orientation`.

Arrows show which way data moves. Between the controller and a computer it is Bluetooth
LE: packets one way, commands the other.

```mermaid
flowchart LR
    C(["Gear VR<br/>Controller"]):::hardware
    BT["The system's<br/>Bluetooth,<br/>through btleplug"]:::external
    OWN["The client's own<br/>Bluetooth code"]:::client

    subgraph LIB["gearvr-controller"]
        direction TB
        BLE["<b>ble</b><br/>finds, connects,<br/>reconnects"]:::library
        PRO["<b>protocol</b><br/>bytes to Packet"]:::library
        SIM["<b>sim</b><br/>a controller<br/>that is not there"]:::library
    end

    CLIENT["Client"]:::client
    ORI["<b>orientation</b><br/>also gearvr-controller:<br/>where it points"]:::library
    OUT[/"A picture, a game,<br/>anything"/]:::output

    C <--> BT <--> BLE
    C <--> OWN
    OWN -->|"2. bytes"| PRO
    BLE -->|"1. Event"| CLIENT
    PRO -->|"2. Packet"| CLIENT
    SIM -->|"3. Packet"| CLIENT
    CLIENT <-->|"samples in,<br/>direction out"| ORI
    CLIENT --> OUT

    classDef hardware fill:#f5c95f,stroke:#a8790a,color:#1b1f27,stroke-width:2px
    classDef library fill:#3b68b5,stroke:#24457f,color:#ffffff,stroke-width:2px
    classDef client fill:#2f8558,stroke:#1d5a3a,color:#ffffff,stroke-width:2px
    classDef external fill:#5b6472,stroke:#3b424d,color:#ffffff,stroke-width:2px
    classDef output fill:#b8455f,stroke:#7f2a3e,color:#ffffff,stroke-width:2px
    style LIB fill:#3b68b518,stroke:#3b68b5,stroke-width:1px
```

1. **The library's own connection.** `ble` talks to the system's Bluetooth and hands the
   client a stream of `Event`s. This is the usual way on a desktop.
2. **The client's own connection.** Where the library's Bluetooth cannot run, the client
   connects by itself and passes each notification's bytes to `Packet::parse`. A web page
   does this, because Web Bluetooth is the only way a page can reach the controller.
3. **No controller at all.** `sim` produces the packets a controller would send, for
   building and testing without the hardware.

## Inside the library

The library is three layers and a simulator. Only the Bluetooth layer has dependencies,
and it sits behind the `ble` feature, which is on by default. With the feature off, the
rest builds anywhere, including WebAssembly.

An arrow means "uses".

```mermaid
flowchart TB
    subgraph CORE["Always built, no dependencies"]
        direction TB
        SIM["<b>sim</b><br/>Simulator: makes the bytes<br/>a controller would send"]:::library
        ORI["<b>orientation</b><br/>Orientation, Quat, Euler:<br/>which way the controller points"]:::library
        EVT["<b>Event</b><br/>Searching, Connected, Packet,<br/>Disconnected, Error"]:::library
        PRO["<b>protocol</b><br/>Packet, ImuSample, Buttons, Touch,<br/>Command, the Bluetooth addresses"]:::library
    end

    subgraph FEATURE["Feature ble, on by default"]
        direction TB
        BLE["<b>ble</b><br/>Controller, PacketStream, events()"]:::library
        DEPS["btleplug, tokio,<br/>futures, uuid"]:::external
    end

    SIM --> ORI
    SIM --> PRO
    ORI --> PRO
    EVT --> PRO
    BLE --> EVT
    BLE --> PRO
    BLE --> DEPS

    classDef library fill:#3b68b5,stroke:#24457f,color:#ffffff,stroke-width:2px
    classDef external fill:#5b6472,stroke:#3b424d,color:#ffffff,stroke-width:2px
    style CORE fill:#3b68b518,stroke:#3b68b5,stroke-width:1px
    style FEATURE fill:#5b647226,stroke:#5b6472,stroke-width:1px,stroke-dasharray:4 3
```

- **`protocol`** turns 60 bytes into a `Packet` and back, and knows the commands. It does
  no input or output.
- **`orientation`** is a Madgwick filter. It takes the gyroscope and accelerometer
  readings and keeps a quaternion for where the controller points.
- **`sim`** produces the same bytes a controller sends, so everything above it can be
  built and tested without the hardware.
- **`Event`** is what a connection reports. It is outside the `ble` feature on purpose: a
  client with its own connection can report with the same type.
- **`ble`** finds the controller, connects, and keeps the connection alive. `Controller`
  gives direct control; `events()` runs the whole thing in a background task and
  reconnects by itself.

## What happens to a packet

The controller sends about 69 packets a second. Each carries three motion samples, taken
4.85 ms apart, plus the magnetometer, the touchpad and the buttons.

```mermaid
flowchart TB
    RADIO(["Controller"]):::hardware
    BYTES["60 bytes"]:::external
    PARSE["Packet::parse"]:::library

    subgraph PACKET["Packet"]
        direction LR
        SAMPLES["3 samples<br/>gyroscope and accelerometer"]:::library
        INPUT["buttons and touchpad"]:::library
        MAG["magnetometer,<br/>temperature"]:::library
    end

    FILTER["Orientation::update<br/>one filter step per sample"]:::library
    QUAT["Quat<br/>where it points"]:::library

    subgraph CLIENT["Client"]
        STATE["Its own state<br/>what the readings mean to it"]:::client
        DRAW["Its own output,<br/>at its own pace"]:::client
    end

    OUT[/"A picture, a game,<br/>anything"/]:::output

    RADIO -->|"notification"| BYTES --> PARSE --> PACKET
    SAMPLES --> FILTER --> QUAT
    QUAT --> STATE
    INPUT --> STATE
    MAG --> STATE
    STATE --> DRAW --> OUT

    classDef hardware fill:#f5c95f,stroke:#a8790a,color:#1b1f27,stroke-width:2px
    classDef library fill:#3b68b5,stroke:#24457f,color:#ffffff,stroke-width:2px
    classDef client fill:#2f8558,stroke:#1d5a3a,color:#ffffff,stroke-width:2px
    classDef external fill:#5b6472,stroke:#3b424d,color:#ffffff,stroke-width:2px
    classDef output fill:#b8455f,stroke:#7f2a3e,color:#ffffff,stroke-width:2px
    style PACKET fill:#3b68b518,stroke:#3b68b5,stroke-width:1px
    style CLIENT fill:#2f855818,stroke:#2f8558,stroke-width:1px
```

Things worth knowing about this path:

- The client owns the `Orientation`. The library's connection only delivers packets; it
  does not track orientation for you.
- The filter uses the samples' own timestamps for the time between steps, so a late or
  bunched delivery does not disturb it.
- The magnetometer is decoded and handed over, but the filter does not use it, which is
  why the heading drifts.
- Packets arrive faster than most clients draw. A client that draws in frames should
  take every packet that is waiting before each frame, so the filter sees every sample.

## A client using the library's connection

`ble::events()` starts a background task and returns the receiving end of a queue. The
client never waits on Bluetooth: it takes what is in the queue whenever it is ready.

```mermaid
sequenceDiagram
    autonumber
    box rgba(47, 133, 88, 0.16) Your program
        participant App as Client
    end
    box rgba(59, 104, 181, 0.16) gearvr-controller
        participant Task as Background task
    end
    box rgba(245, 201, 95, 0.22) Hardware
        participant Ctl as Controller
    end

    App->>Task: ble::events()
    Task-->>App: Event::Searching

    rect rgba(245, 201, 95, 0.14)
        Note over Task,Ctl: Find and connect
        Task->>Ctl: Already connected to this computer?<br/>Otherwise scan for a name starting "Gear VR", up to 20 s
        Task->>Ctl: Connect, find the data and command characteristics, subscribe
        Task->>Ctl: Command 01 00, start sending sensor data
        Task->>Ctl: Read the battery level
        Task-->>App: Event::Connected, with name and battery
    end

    rect rgba(59, 104, 181, 0.14)
        Note over Task,Ctl: Streaming
        loop About 69 times a second
            Ctl-->>Task: Notification, 60 bytes
            Task-->>App: Event::Packet
        end
        loop Every 10 s
            Task->>Ctl: Command 04 00, keep-alive
        end
        loop Every second
            Task->>Task: Still connected? Data in the last 3 s?
            Task->>Ctl: If data stopped, command 01 00 again
        end
    end

    rect rgba(184, 69, 95, 0.14)
        Note over Task,Ctl: The controller sleeps after about a minute left still
        Ctl--xTask: Connection lost
        Task-->>App: Event::Disconnected
        Task-->>App: Event::Searching
        Note over Task: Back to the top. A failed search is retried after 3 s.
    end
```

- The queue holds 256 events. If the client stops reading, new packets are dropped
  instead of piling up.
- A short packet means the controller left sensor mode. The task sends `01 00` again, at
  most once every 5 seconds.
- A problem that repeats, such as Bluetooth being switched off, is reported once as
  `Event::Error`, not on every retry.
- Dropping the receiver stops the task, which disconnects on its way out.
- Names and messages that come from the device are stripped of control characters and
  cut to a fixed length before they reach the client, so a hostile device name cannot
  send commands to a terminal.

## A client with its own connection

With the `ble` feature off, the client does what the background task does above. The
library still supplies the commands' bytes, the decoder and the filter.

```mermaid
sequenceDiagram
    autonumber
    box rgba(47, 133, 88, 0.16) Your program
        participant App as Client
    end
    box rgba(59, 104, 181, 0.16) gearvr-controller
        participant Lib as protocol and orientation
    end
    box rgba(245, 201, 95, 0.22) Hardware
        participant Ctl as Controller
    end

    rect rgba(245, 201, 95, 0.14)
        App->>Ctl: Connect and subscribe, by its own means
        App->>Lib: Command::Sensor.bytes()
        Lib-->>App: 01 00
        App->>Ctl: Write 01 00
    end

    rect rgba(59, 104, 181, 0.14)
        loop Each notification
            Ctl-->>App: 60 bytes
            App->>Lib: Packet::parse(bytes)
            Lib-->>App: Packet
            App->>Lib: orientation.update(&packet)
            Lib-->>App: orientation.quaternion()
        end
    end

    rect rgba(184, 69, 95, 0.14)
        Note over App,Ctl: The keep-alive, noticing a lost connection<br/>and reconnecting are the client's job here.
    end
```

The graphical demo's web page works this way. Its JavaScript holds the Web Bluetooth
connection and passes each packet's bytes to the Rust code, which is the same code the
desktop window runs.

## How it gets published

Two things are published from this repository, each from a different trigger.

```mermaid
flowchart LR
    DEV(["A push to main"]):::trigger
    TAG(["cargo publish,<br/>run by hand"]):::trigger

    ACTIONS["GitHub Actions<br/>builds the web demo"]:::external
    PAGES[/"GitHub Pages<br/>the demo pages"/]:::output
    CRATES["crates.io<br/>gearvr-controller"]:::library
    DOCS[/"docs.rs<br/>the library's reference"/]:::output

    DEV --> ACTIONS --> PAGES
    TAG -->|"the library only"| CRATES
    CRATES -->|"builds by itself"| DOCS

    classDef trigger fill:#f5c95f,stroke:#a8790a,color:#1b1f27,stroke-width:2px
    classDef library fill:#3b68b5,stroke:#24457f,color:#ffffff,stroke-width:2px
    classDef external fill:#5b6472,stroke:#3b424d,color:#ffffff,stroke-width:2px
    classDef output fill:#b8455f,stroke:#7f2a3e,color:#ffffff,stroke-width:2px
```

- **The library** goes to crates.io when someone runs `cargo publish -p gearvr-controller`.
  The demos are marked `publish = false`. The reference documentation on docs.rs is built
  from each version on crates.io, with no step here.
- **The demo pages** are rebuilt and published on every push to `main`. See
  [.github/workflows/pages.yml](../.github/workflows/pages.yml).
