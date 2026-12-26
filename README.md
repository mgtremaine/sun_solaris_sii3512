# sii3512

Solaris 9 SPARC (sparcv9) disk driver for Silicon Image SiI3512 SATA cards.
Tested on an Ultra 5 with a PNY CS900 500GB SSD on port 0.

DMA reads and writes, 48-bit LBA, and a drive cache flush at shutdown.
Raw `dd` throughput is about 62 MB/s reading and 38 MB/s writing.

## Install

I used TGCware gcc 4.9 and gmake. First make a backup, in case the driver
panics at boot:

    # cp /etc/system /etc/system.nosata
    # echo 'exclude: drv/sii3512' >> /etc/system.nosata

Then build and, as root, install:

    $ gmake
    # gmake install

To recover: `ok boot -a`, and answer `etc/system.nosata` for the system file.

Label the disk with `fmthard`. `newfs` needed `-f 4096` here.

## Booting from SATA

Needs the FCode driver:
https://github.com/mgtremaine/sun_openboot_sii3512

- Root slice must start at cylinder 0.
- `installboot` the root slice.
- Add `forceload: drv/sii3512` to its `/etc/system`.
- Boot the controller node (`.../sii3512@2:a`), not `disk@0,0`.

## Tunables

In `/etc/system`, as `set sii3512:<name>=0`. All default to 1.

| Name                | Setting 0 does                          |
|---------------------|-----------------------------------------|
| `sii_use_dma`       | PIO reads                               |
| `sii_use_dma_write` | PIO writes                              |
| `sii_use_intr`      | Polls for DMA completion, no interrupt  |
| `sii_wcache`        | Turns the drive's write cache off       |

## Limits

- Up to about 539 GB per disk (Sun label geometry).
- Disks only, no ATAPI.
- Port 1 is untested.
- Use at your own risk - obviously.
