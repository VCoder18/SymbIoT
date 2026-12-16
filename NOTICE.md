# NOTICE

SymbIoT — an offline circuit and embedded-system simulator.
Copyright (C) 2026 SymbIoT contributors.

SymbIoT is dual-licensed under either of

- Apache License, Version 2.0 (`LICENSE-APACHE`)
- MIT License (`LICENSE-MIT`)

at your option. Contributions are accepted under the same terms.

## Runtime dependencies

Rust crates and npm packages keep their own licences. The resolved list is in
`Cargo.lock` and `apps/symbiot-tauri/package-lock.json`; the npm side is
enumerated in `apps/symbiot-tauri/package.json`.

Direct Rust dependencies at the time of writing:

- `serde` — MIT OR Apache-2.0
- `tauri` — MIT OR Apache-2.0
- `tauri-plugin-opener` — MIT OR Apache-2.0

## Reference-derived code

`crates/symbiot-avr` is a behavioral port of the AVR core in an MIT-licensed
reference implementation, and its instruction fixture is generated from that
reference.

The MIT License (MIT)

Copyright (c) 2019-2025 Uri Shaked

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.

## Re-checking this list

```powershell
cargo install cargo-license   # once
cargo license
```

```powershell
cd apps/symbiot-tauri
npx license-checker --summary
```

Run both when a dependency is added. A dependency under GPL-2.0-only, AGPL, or a
proprietary licence does not belong in this tree.
