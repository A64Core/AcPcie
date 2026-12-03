# AcPcie

Generic ARM64 ECAM PCIe host bridge kernel extension for [A64Core](https://github.com/A64Core/A64CorePkg).

> [!WARNING]
> `AcPcie` is in early alpha development and is not yet finalized.

## Build & Test

Requires macOS with Xcode / Command Line Tools and `make`.

```bash
make            # Build build/AcPcie.kext
make test       # Run host unit tests
make fmt-check  # Check code formatting
make clean      # Remove build/
```

## License

BSD 3-Clause License. See [LICENSE](LICENSE).
