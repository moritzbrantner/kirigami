# kirigami

Kirigami geometry and folding in Rust, shown in a browser demo through WebAssembly.

## Boundaries

- `crates/kirigami-core` is the authority for paper: topology, cuts, creases, folding, self-intersection. `PlanarTopology` is the only 2D geometry authority. A geometric twin does not mean the paper is still connected; cut or crease is decided above the topology.
- `crates/kirigami-targets` reads and normalizes target meshes and skeletons. File formats belong to `3d-lab`.
- `crates/kirigami-export` turns flat-pattern snapshots into PDF, SVG and FOLD. It never infers what a line means.
- `crates/kirigami-wasm` and `web/` pass data and present it. They own no geometry.
- `3d-lab` and `rust-kernels` crates are pinned to exact commits. Do not copy their code here.

## Checks

`cargo fmt --all -- --check`, `cargo clippy --locked --workspace --all-targets -- -D warnings`, `cargo test --locked --workspace --all-targets`, `cargo build --locked -p kirigami-wasm --target wasm32-unknown-unknown --release`.

`ROADMAP.md` lists what comes next and in which order.
