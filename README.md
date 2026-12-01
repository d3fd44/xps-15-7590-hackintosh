# OpenCore EFI directory tree for XPS 15 7590 Hackintosh

Tested on macOS Tahoe 26.7.1

## not working
- fingerprint
- discrete GPU
- camera

nothing else... not that i know of.

## working
- pretty much everything else

## post-install
After installing/reinstalling macOS (with `alcid=16` and `alcverbs=1` in `config.plist`), run once to enable automatic Realtek ALC298 combo-jack switching and headset mic support:

```bash
./Tools/ALC298PlugFix/install.sh
```
