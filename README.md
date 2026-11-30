# Steel NC1 Converter for SolidCraft

This source snapshot corresponds to the v0.3.8 desktop plugin. The plugin converts supported SolidCraft solids and STEP or DXF files to DSTV NC1. It also reconstructs supported NC1 files as editable SolidCraft parts. [Public binary release and supported geometry](https://github.com/DCB-ENG/solidcraft-nc1-plugin/releases/tag/v0.3.8)

## Build on Windows

Use Rust 1.99.1 with the `wasm32-unknown-unknown` target, Binaryen 133 (`wasm-metadce`), `wasm-tools` 1.263.0, the Windows .NET Framework C# compiler, and a SolidCraft CLI with the v0.2 plugin host. Add the executable tools to `PATH` or pass their locations explicitly.

```powershell
rustup target add wasm32-unknown-unknown
.\BUILD.ps1 -SolidCraftCli "C:\Program Files\SolidCraft\solidcraft-cli.exe"
```

The build uses Cargo's locked dependency set, compiles the Windows file picker, packages the plugin, and runs `plugin check` followed by the bundled host cases. The ZIP appears in `dist` after the checks pass. Use `-OutputDirectory` for another destination and `-Offline` with an already populated Cargo cache.

The plugin build consumes the checked-in analytic command templates. The broader development workspace contains the original generator and regression data used during development.

## Source and notices

The snapshot includes the Rust plugin, the standalone NC1 reader it embeds, the Rust conversion library, the C# file picker, and the test fixtures shipped in v0.3.8. It includes the needed geometry crates and vendored dependency source with their notices under `native/solidcraft`.

DCB-ENG's original code and documentation use the [MIT licence](LICENSE). SolidCraft, its vendored dependencies, and the SteelInfo section data retain their own terms. See [source provenance and third-party notices](SOURCE-NOTICE.md).
