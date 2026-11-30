# AcQcomSpmi

Qualcomm SPMI PMIC Arbiter bus kernel extension for [A64Core](https://github.com/A64Core/A64CorePkg).

> [!WARNING]
> `AcQcomSpmi` is in early alpha development and is not yet finalized.

## Build

Requires macOS with Xcode / Command Line Tools and `make`.

```bash
make            # Build build/AcQcomSpmi.kext
make fmt-check  # Check code formatting
make clean      # Remove build/
```

## Credits

- [Linux](https://github.com/torvalds/linux) -- Qualcomm SPMI PMIC Arbiter register definitions (`drivers/spmi/spmi-pmic-arb.c`, `GPL-2.0-only`).

## License

GNU General Public License v2.0 only (`GPL-2.0-only`). See [LICENSE](LICENSE).
