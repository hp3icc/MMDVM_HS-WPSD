# MMDVM_HS for WPSD

WPSD's MMDVM_HS firmware is built from two upstreams:

| Remote | URL | Role |
|---|---|---|
| `g4klx` | https://github.com/g4klx/MMDVM_HS | base: carries WPSD's contributions (EuroNode, lights, per-mode offsets) |
| `juribeparada` | https://github.com/juribeparada/MMDVM_HS | merged in: the original project's fixes |

On top of both, WPSD keeps a small patch set:

- `version.h`: `VERSION_DATE` ends in `_WPSD`; the description credits CA6JAU, G4KLX, W0CHP and N1ADJ
- `Makefile`: `make clean` keeps renamed `.hex` images (the ZUMspot USB build needs this);
  GitID truncated to 10 characters
- `README.md`: M17 and WPSD flashing commands
- `scripts/wpsd-build-fw.sh`: builds every WPSD board image

## Updating from upstream

```
git remote add g4klx https://github.com/g4klx/MMDVM_HS.git              # once
git remote add juribeparada https://github.com/juribeparada/MMDVM_HS.git  # once
git fetch g4klx juribeparada
git merge g4klx/master
git merge juribeparada/master
```

Check that new serial commands from the two upstreams don't share a code
(`grep "const uint8_t MMDVM_" SerialPort.cpp`).

## Releasing a version

1. In `version.h`, set `VER_MAJOR`/`VER_MINOR`/`VER_REV` and
   `VERSION_DATE "YYYYMMDD_WPSD"`. Commit.
2. Build every image and install it into WPSD-Binaries:
   ```
   scripts/wpsd-build-fw.sh --install ../WPSD-Binaries/firmware
   ```
   This also sets `mmdvm_hs=` in `firmware/versions.txt`.
3. Commit the binaries in WPSD-Binaries.
