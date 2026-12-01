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
1. After installing/reinstalling macOS (with `alcid=16` and `alcverbs=1` in `config.plist`), run once to enable event-driven (zero-polling) Realtek ALC298 combo-jack switching and headset mic support:

```bash
./Tools/ALC298PlugFix/install.sh
```

2. Disable Hackintosh sleep/wake battery drains (`tcpkeepalive`, hibernation image writes, standby, Power Nap):

```bash
sudo pmset -a hibernatemode 0 standby 0 autopoweroff 0 tcpkeepalive 0 powernap 0 proximitywake 0 womp 0
```
