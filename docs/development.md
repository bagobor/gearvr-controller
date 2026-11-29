# Development

How to check a change, run the web pages from your own copy, redraw the README's pictures,
and how the library and the demo pages get published. For how the code is put together, see
[Architecture](architecture.md).

You need [Rust](https://rustup.rs). On Linux the Bluetooth code talks to BlueZ, which needs
`libdbus-1-dev` and `pkg-config` to build.

## Check a change

```bash
cargo test --workspace
```

```bash
cargo clippy --workspace --all-targets -- -D warnings
```

The graphical demo has code that only the browser build compiles. Check that too:

```bash
cargo clippy -p gearvr-viewer --lib --target wasm32-unknown-unknown -- -D warnings
```

None of this needs a controller. Both demos take `--simulate`, which runs them on the
library's simulated controller.

## Run the web pages from your own copy

The `web` folder holds two pages: the sensor readout (`index.html`) and the graphical demo
(`viewer.html`). The sensor readout is a single file and needs no build. The graphical demo
is the `gearvr-viewer` crate built for WebAssembly. Build it once, and again after changing
the code:

```bash
./web/build.sh
```

The script needs the `wasm32-unknown-unknown` target (`rustup target add
wasm32-unknown-unknown`). It installs the matching `wasm-bindgen` tool into `target/` if
you do not have it, and writes the result to `web/pkg`.

Then serve the folder:

```bash
python3 -m http.server 8712 --bind 127.0.0.1 --directory web
```

Open <http://localhost:8712> for the sensor readout and
<http://localhost:8712/viewer.html> for the graphical demo. Use Chrome or Edge to connect a
real controller: Web Bluetooth only works in those browsers, and only on `localhost` or
HTTPS.

## Redraw the README's pictures

Both pictures in the README are generated. After changing the terminal view or the
graphical demo, redraw them:

```bash
cargo run -p gearvr-demo --example screenshot -- docs/terminal-demo.svg
```

```bash
cargo run --release -p gearvr-viewer -- --screenshot docs/viewer.png
```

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
- **The demo pages** are rebuilt and published on every push to `main`: GitHub Actions
  builds the browser version and publishes the `web` folder to GitHub Pages. The steps are
  in [.github/workflows/pages.yml](../.github/workflows/pages.yml).
- **The README is also the crate's page on crates.io**, which shows it from the library's
  folder. A relative link or picture breaks there, so the README writes pictures and links
  to files in this repository as full addresses. The pages in `docs` are only read on
  GitHub and can use relative links.
