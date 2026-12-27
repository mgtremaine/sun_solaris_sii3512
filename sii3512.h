/*
 * sii3512.h - Silicon Image SiI3512 SATA block driver for Solaris 9 SPARC
 *
 * PCI IDs: Vendor 0x1095 (Silicon Image), Device 0x3512 (SiI3512)
 * Targets: Sun Ultra 5/10, Solaris 9 SPARC, sparcv9 kernel
 *
 * SATA controller with 2 ports, no master/slave.  Uses legacy I/O BARs
 * (BAR0-3) for ATA taskfile access and BAR4 for Bus Master DMA.  SATA PHY
 * registers (SStatus, SControl) are accessed via BA5 indirect mechanism
 * through PCI config space registers 0xC0/0xC4.
 */

#ifndef _SII3512_H
#define _SII3512_H

#include <sys/types.h>
#include <sys/ddi.h>
#include <sys/sunddi.h>
#include <sys/buf.h>
#include <sys/ksynch.h>

#ifndef MIN
#define MIN(a, b)   ((a) < (b) ? (a) : (b))
#endif

/* ------------------------------------------------------------------ */
/* ATA task-file register offsets (from command-block BAR base)        */
/* ------------------------------------------------------------------ */
#define ATA_DATA            0x00    /* 16-bit data port                */
#define ATA_ERROR           0x01    /* read: error register            */
#define ATA_FEATURES        0x01    /* write: features                 */
#define ATA_SECTOR_COUNT    0x02
#define ATA_LBA_LOW         0x03
#define ATA_LBA_MID         0x04
#define ATA_LBA_HIGH        0x05
#define ATA_DEVICE          0x06    /* device/head register            */
#define ATA_STATUS          0x07    /* read: status                    */
#define ATA_COMMAND         0x07    /* write: command                  */

/* ATA control-block register offsets (from control-block BAR base)    */
#define ATA_DEV_CTRL        0x02    /* device control / alt-status     */

/* ------------------------------------------------------------------ */
/* Bus Master IDE register offsets from BAR4                           */
/* Port 0 at base+0x00, Port 1 at base+0x08                           */
/* ------------------------------------------------------------------ */
#define BM_COMMAND          0x00    /* 8-bit: start/stop, direction    */
#define BM_STATUS           0x02    /* 8-bit: active, error, capable   */
#define BM_PRDT_ADDR        0x04    /* 32-bit: physical PRDT address   */

/* ------------------------------------------------------------------ */
/* ATA commands                                                        */
/* ------------------------------------------------------------------ */
#define ATA_CMD_READ_DMA        0xC8
#define ATA_CMD_READ_SECTORS    0x20    /* PIO single-sector read     */
#define ATA_CMD_READ_MULTIPLE   0xC4    /* PIO multi-sector read      */
#define ATA_CMD_WRITE_SECTORS   0x30    /* PIO single-sector write    */
#define ATA_CMD_WRITE_MULTIPLE  0xC5    /* PIO multi-sector write     */
#define ATA_CMD_SET_MULTIPLE    0xC6    /* set multi-sector count     */
#define ATA_CMD_WRITE_DMA       0xCA

/* The 48-bit forms of the transfer commands above. */
#define ATA_CMD_READ_SECTORS_EXT    0x24
#define ATA_CMD_READ_DMA_EXT        0x25
#define ATA_CMD_READ_MULTIPLE_EXT   0x29
#define ATA_CMD_WRITE_SECTORS_EXT   0x34
#define ATA_CMD_WRITE_DMA_EXT       0x35
#define ATA_CMD_WRITE_MULTIPLE_EXT  0x39
#define ATA_CMD_SET_FEATURES    0xEF    /* ATA SET FEATURES            */
#define ATA_CMD_IDENTIFY        0xEC
#define ATA_CMD_FLUSH_CACHE     0xE7    /* flush write cache to media  */
#define ATA_CMD_FLUSH_CACHE_EXT 0xEA    /* same, 48-bit drives         */
#define SII_FLUSH_TIMEOUT_MS    30000   /* ATA allows this long        */

/* SET FEATURES subcommands (written to Features register)             */
#define ATA_FEAT_EN_WCACHE      0x02    /* enable write cache          */
#define ATA_FEAT_DIS_WCACHE     0x82    /* disable write cache         */
#define ATA_FEAT_DIS_SATA       0x90    /* disable SATA feature; the   */
                                        /* feature # goes in the       */
                                        /* sector-count register       */
#define ATA_SATA_FEAT_DIPM      0x03    /* device-initiated link PM    */

/* ------------------------------------------------------------------ */
/* ATA status register bits                                            */
/* ------------------------------------------------------------------ */
#define ATA_STATUS_BSY      0x80
#define ATA_STATUS_DRDY     0x40
#define ATA_STATUS_DRQ      0x08
#define ATA_STATUS_ERR      0x01

/* ATA device register bits                                            */
#define ATA_DEV_LBA         0x40

/* ------------------------------------------------------------------ */
/* Bus Master DMA command/status bits                                  */
/* ------------------------------------------------------------------ */
#define BM_CMD_READ         0x08    /* 1 = device->memory (read op)   */
#define BM_CMD_START        0x01
/*
 * BM status bits per SFF-8038i: bit 0 = engine active, bit 1 = error
 * (PCI master/target abort during the transfer), bit 2 = IDE interrupt
 * latched.  Error and Interrupt are write-1-to-clear.
 */
#define BM_STATUS_ACTIVE    0x01
#define BM_STATUS_ERROR     0x02
#define BM_STATUS_INTR      0x04

/* ------------------------------------------------------------------ */
/* SiI3512 SATA-specific: BA5 indirect access                          */
/*                                                                     */
/* The SiI3512 has a BAR5 memory region for SATA PHY registers, but    */
/* direct mapping is unreliable on some platforms.  Instead, enable     */
/* BA5 indirect access mode: write the BAR5 offset to PCI config       */
/* register 0xC0, then read/write data at PCI config register 0xC4.    */
/*                                                                     */
/* Note: BAR5 offsets 0x00-0x1C and 0x80-0x8C cannot be accessed       */
/* indirectly; use BAR0-3 for those (standard ATA taskfile).           */
/* ------------------------------------------------------------------ */
#define SII_BA5_IND_ADDR    0xC0    /* PCI config: BA5 indirect addr   */
#define SII_BA5_IND_DATA    0xC4    /* PCI config: BA5 indirect data   */
#define SII_BA5_ENABLE      0x40    /* PCI config: bit 1 enables BA5   */

/*
 * System Configuration Status-Command register (PCI config 0x88, also
 * mirrored at BA5 0x48).  Holds the per-channel interrupt-block bits
 * and the module-reset bits used for in-band recovery of a wedged chip.
 * Config-space access keeps working even when the chip has stopped
 * answering PCI I/O cycles (taskfile reads return 0xff).
 */
#define SII_TRACE           8       /* commands kept for diagnostics */
#define SII_CFG_SYSCFG      0x88
#define SII_SYSCFG_IDE1_INT_BLOCK   (1U << 23)  /* block ch1 INT to PCI */
#define SII_SYSCFG_IDE0_INT_BLOCK   (1U << 22)  /* block ch0 INT to PCI */
#define SII_SYSCFG_IDE0_RST         (1U << 7)   /* ch0 interface logic  */
#define SII_SYSCFG_IDE1_RST         (1U << 6)   /* ch1 interface logic  */
#define SII_SYSCFG_FF0_RST          (1U << 5)   /* ch0 FIFO logic       */
#define SII_SYSCFG_FF1_RST          (1U << 4)   /* ch1 FIFO logic       */
#define SII_SYSCFG_ARB_RST          (1U << 1)   /* PCI-IDE arbiter      */
#define SII_SYSCFG_PBM_RST          (1U << 0)   /* PCI bus-master FSM   */

/*
 * SFISCfg (BA5 0x14C ch0 / 0x1CC ch1): FIS-reception configuration.
 * Datasheet "Recommended Initialization Sequence": to work around a
 * bug that makes the 3512 REJECT A DMA ACTIVATE FIS under certain
 * circumstances, program 0x10401554 (power-on default is 0x10401555).
 * Without this, DMA reads sporadically hang with the drive BSY
 * (status 0xd0) and the BM engine active forever.
 */
#define SII_SFISCFG0        0x14C
#define SII_SFISCFG1        0x1CC
#define SII_SFISCFG_FIX     0x10401554

/* BA5 per-port registers that bus-master DMA depends on (as in Linux). */
#define SII_FIFOCFG0        0x040   /* FIFO control, low 16 bits       */
#define SII_FIFOCFG1        0x044
#define SII_XFERMODE0       0x0B4   /* bits 1:0, device 0 xfer mode    */
#define SII_XFERMODE1       0x0F4
#define SII_XFERMODE_MASK   0x03
#define SII_XFERMODE_UDMA   0x03

/* SError (BA5 0x108 ch0 / 0x188 ch1): latched link errors, W1C.       */
#define SII_SERROR0         0x108
#define SII_SERROR1         0x188

/*
 * Task File Configuration + Status (PCI config 0xA0 ch0 / 0xB0 ch1,
 * mirrored at BA5 0xA0/0xE0).  Bit 2 asserts the channel's RST signal
 * -- a per-channel hardware reset, used as stage-2 recovery when a
 * COMRESET alone does not bring the taskfile back.
 */
#define SII_CFG_TFCFG0      0xA0
#define SII_CFG_TFCFG1      0xB0
#define SII_TFCFG_CH_RST    (1U << 2)

/* SATA PHY register offsets within BAR5 address space                 */
#define SII_SCONTROL0       0x100   /* Port 0 SControl                 */
#define SII_SSTATUS0        0x104   /* Port 0 SStatus                  */
#define SII_SCONTROL1       0x180   /* Port 1 SControl                 */
#define SII_SSTATUS1        0x184   /* Port 1 SStatus                  */

/* SStatus DET field (bits[3:0]): 3 = device present + PHY online      */
#define SII_SSTATUS_DET_MASK    0x0F
#define SII_SSTATUS_DET_ONLINE  0x03

/* SControl DET field values                                           */
#define SII_SCTL_DET_COMRESET   0x01    /* Initiate COMRESET           */
#define SII_SCTL_SPD_GEN1       0x10    /* Limit speed to Gen1 (1.5G)  */

/*
 * SControl IPM field (bits 11:8).  The SiI3512 powers up with IPM=0
 * ("no interface power management restrictions": the device may drop
 * the link into Partial/Slumber).  This bridge mishandles the wake
 * sequence -- after ~minutes of idle a modern SSD parks the link, and
 * the next DMA command hangs with the drive BSY (status 0xd0) because
 * the bridge loses the DMA-activate FIS coming out of the power state.
 * IPM=3 disables both Partial and Slumber transitions at the PHY.
 */
#define SII_SCTL_IPM_NONE       0x300   /* disable Partial + Slumber   */

/* ------------------------------------------------------------------ */
/* Physical Region Descriptor Table entry                              */
/* Must sit at a 4-byte-aligned physical address.                      */
/* ------------------------------------------------------------------ */
#pragma pack(1)
typedef struct sii_prdt {
    uint32_t    phys_addr;      /* bus-physical address of data buffer */
    uint16_t    byte_count;     /* bytes to transfer (0 means 65536)   */
    uint16_t    eot;            /* end-of-table: must have bit 15 set  */
} sii_prdt_t;
#pragma pack()

/* ------------------------------------------------------------------ */
/* Driver constants                                                    */
/* ------------------------------------------------------------------ */
#define SII_VENDOR_ID       0x1095
#define SII_DEVICE_ID       0x3512

#define SII_SECTOR_SIZE     512
#define SII_MAX_XFER        (128 * 1024)        /* 128 KB per DMA op  */
#define SII_MAX_SECTORS     (SII_MAX_XFER / SII_SECTOR_SIZE)
#define SII_DMA_BUF_SIZE    (128 * 1024)        /* bounce buffer      */
#define SII_PRDT_ENTRIES    4                    /* 4 x 32KB = 128 KB  */

#define SII_NUM_PORTS       2       /* 2 SATA ports, no master/slave   */

/*
 * Disk-label geometry (LBA-translation geometry, matches DKIOCGGEOM).
 * The Sun disk label and format(1M) align all partitions to cylinder
 * boundaries using these values, so the on-disk label, the geometry
 * ioctls, and the vtoc<->dk_label conversion must all agree.
 *   sectors-per-cylinder (spc) = nhead * nsect = 255 * 63 = 16065
 */
#define SII_LBL_NHEAD       255
#define SII_LBL_NSECT       63
#define SII_LBL_SPC         (SII_LBL_NHEAD * SII_LBL_NSECT)  /* 16065 */

/*
 * Largest capacity used: the label's cylinder count is 16 bits and two
 * cylinders are reserved as alternates (about 539 GB).
 */
#define SII_MAX_DISK_SECTS  (65533U * SII_LBL_SPC)

/*
 * Polling timeouts.
 * Ready/DRQ waits poll finely (20 us) for the first millisecond, then
 * back off to delay() ticks -- see sii_wait_ready/sii_wait_drq.
 * DMA: tight poll (500 x 10 us) then delay() fallback.
 * On timeout the I/O paths attempt one COMRESET recovery and retry the
 * failed chunk (see sii_recover).
 */
#define SII_READY_TIMEOUT   12000   /* ms */
#define SII_DRQ_TIMEOUT     12000   /* ms */
#define SII_DMA_TIMEOUT     500     /* 5 s  (delay()-based, ~10 ms/iter) */

/*
 * Minor number encoding (simplified -- no master/slave):
 *   port  = 0 or 1
 *   minor = instance * SII_INST_SHIFT + port * SII_NSLICES + slice
 *
 * With 2 ports x 8 slices = 16 minors per instance.
 */
#define SII_NSLICES             8
#define SII_DEVS_PER_INST       (SII_NUM_PORTS * SII_NSLICES) /* 16 */
#define SII_INST_SHIFT          SII_DEVS_PER_INST

#define SII_MINOR(inst, port, s) \
    ((inst) * SII_INST_SHIFT + (port) * SII_NSLICES + (s))
#define SII_MINOR_INST(m)       ((m) / SII_INST_SHIFT)
#define SII_MINOR_PORT(m)       (((m) % SII_INST_SHIFT) / SII_NSLICES)
#define SII_MINOR_SLICE(m)      ((m) % SII_NSLICES)

/* ------------------------------------------------------------------ */
/* Per-instance soft state                                             */
/* ------------------------------------------------------------------ */
typedef struct sii3512_softstate {
    dev_info_t          *dip;

    ddi_acc_handle_t    pci_conf_handle;

    /* BAR register mappings: bar_handle[i] / bar_addr[i], i = 0..4   */
    /* BAR0 = port 0 cmd, BAR1 = port 0 ctl, BAR2 = port 1 cmd,      */
    /* BAR3 = port 1 ctl, BAR4 = Bus Master DMA                       */
    /* (BAR5 not mapped -- use BA5 indirect access instead)            */
    ddi_acc_handle_t    bar_handle[5];
    caddr_t             bar_addr[5];

    /*
     * Second mapping of the command-block BARs (index 0 and 2) created
     * with DDI_NEVERSWAP_ACC.  Used ONLY for the 16-bit data port so
     * that opaque disk payload is transferred byte-for-byte (matching
     * the DMA/bcopy read path).  The LE-swapping bar_handle[] above is
     * used for the 8-bit task-file registers (8-bit access never swaps)
     * and the 32-bit Bus-Master PRDT address (which must be LE).
     */
    ddi_acc_handle_t    bar_ns_handle[5];
    caddr_t             bar_ns_addr[5];

    /* PRDT (one entry, 8 bytes) -- consistent DMA memory              */
    ddi_dma_handle_t    prdt_dma_handle;
    ddi_acc_handle_t    prdt_acc_handle;
    sii_prdt_t         *prdt_virt;
    uint32_t            prdt_phys;
    ddi_dma_cookie_t    prdt_cookie;
    uint_t              prdt_ncookies;

    /* DMA bounce buffer -- for DMA reads (device → memory)             */
    ddi_dma_handle_t    buf_dma_handle;
    ddi_acc_handle_t    buf_acc_handle;
    caddr_t             buf_virt;
    uint32_t            buf_phys;
    ddi_dma_cookie_t    buf_cookie;
    uint_t              buf_ncookies;

    /* Recent PIO commands, dumped when something times out.            */
    struct {
        hrtime_t    at;         /* when it was issued; 0 = unused       */
        uint32_t    lba;
        uint16_t    count;
        uint8_t     cmd;
        uint8_t     port;
        uint8_t     st_data;    /* write: status right after the data   */
        uint8_t     st_done;    /* write: status when judged complete   */
        uint32_t    done_us;    /* write: issue to "complete"           */
    } trace[SII_TRACE];
    uint_t              trace_next;

    /* The port has been reset since the system panicked.               */
    boolean_t           panic_ready[SII_NUM_PORTS];

    /* DMA completion interrupt                                        */
    ddi_iblock_cookie_t iblock;
    kmutex_t            intr_mutex;     /* dma_armed, dma_done, gate   */
    kcondvar_t          intr_cv;
    boolean_t           intr_added;
    boolean_t           dma_armed;      /* gate open, awaiting it      */
    boolean_t           dma_done;
    uint_t              intr_strays;    /* calls with nothing for us   */

    /* I/O serialisation mutex                                         */
    kmutex_t            mutex;
    boolean_t           mutex_init;

    /* Current target port (set before each I/O): 0 or 1               */
    int                 current_port;

    /* Per-port state (2 ports, no master/slave)                       */
    boolean_t           dev_present[SII_NUM_PORTS];
    int                 open_cnt[SII_NUM_PORTS];

    /* Geometry from ATA IDENTIFY DEVICE (words 1, 3, 6, 60-61)       */
    uint16_t            ncyl[SII_NUM_PORTS];
    uint16_t            nhead[SII_NUM_PORTS];
    uint16_t            nsect[SII_NUM_PORTS];
    uint32_t            total_sects[SII_NUM_PORTS];
    boolean_t           lba48[SII_NUM_PORTS];   /* 48-bit addressing   */
    uint8_t             flush_cmd[SII_NUM_PORTS];   /* 0 = none        */

    /* Multi-sector PIO: sectors per DRQ (from IDENTIFY word 47)     */
    int                 multi_count[SII_NUM_PORTS];

    /* VTOC slice table -- loaded from disk sector 1 at attach         */
    boolean_t           vtoc_valid[SII_NUM_PORTS];
    uint32_t            slice_start[SII_NUM_PORTS][SII_NSLICES];
    uint32_t            slice_size[SII_NUM_PORTS][SII_NSLICES];
} sii3512_t;

/* ------------------------------------------------------------------ */
/* Register accessor helpers (used throughout sii3512.c)              */
/* ------------------------------------------------------------------ */

/* Command-block BAR: BAR0 for port 0, BAR2 for port 1                */
#define SII_CMD_HANDLE(sc) \
    ((sc)->bar_handle[(sc)->current_port == 0 ? 0 : 2])
#define SII_CMD_BASE(sc) \
    ((sc)->bar_addr[(sc)->current_port == 0 ? 0 : 2])

/* Control-block BAR: BAR1 for port 0, BAR3 for port 1                */
#define SII_CTL_HANDLE(sc) \
    ((sc)->bar_handle[(sc)->current_port == 0 ? 1 : 3])
#define SII_CTL_BASE(sc) \
    ((sc)->bar_addr[(sc)->current_port == 0 ? 1 : 3])

/* Bus Master BAR: BAR4, offset 8 per port                            */
#define SII_BM_HANDLE(sc)   ((sc)->bar_handle[4])
#define SII_BM_BASE(sc)     ((sc)->bar_addr[4] + ((sc)->current_port * 8))

/* 8-bit ATA task-file read/write                                      */
#define ATA_RD8(sc, off) \
    ddi_get8(SII_CMD_HANDLE(sc), \
             (uint8_t *)(SII_CMD_BASE(sc) + (off)))
#define ATA_WR8(sc, off, v) \
    ddi_put8(SII_CMD_HANDLE(sc), \
             (uint8_t *)(SII_CMD_BASE(sc) + (off)), (uint8_t)(v))

/* 8-bit ATA control-block register read/write (dev-ctrl, alt-status) */
#define ATA_CTL_RD8(sc, off) \
    ddi_get8(SII_CTL_HANDLE(sc), \
             (uint8_t *)(SII_CTL_BASE(sc) + (off)))
#define ATA_CTL_WR8(sc, off, v) \
    ddi_put8(SII_CTL_HANDLE(sc), \
             (uint8_t *)(SII_CTL_BASE(sc) + (off)), (uint8_t)(v))

/*
 * 16-bit ATA data port read/write.
 *
 * These use the NO-SWAP (DDI_NEVERSWAP_ACC) handle so that disk payload
 * is an opaque byte stream, consistent with the DMA read path (which
 * uses bcopy and never swaps).  Using the LE-swapping handle here would
 * byte-swap every 16-bit word and corrupt data written via PIO relative
 * to data read back via DMA.
 *
 * Consequence: IDENTIFY DEVICE words read through ATA_RD16 arrive in
 * little-endian (device) order, so any IDENTIFY word interpreted as a
 * number must be passed through SII_SWAB16() in software.
 */
#define SII_DATA_HANDLE(sc) \
    ((sc)->bar_ns_handle[(sc)->current_port == 0 ? 0 : 2])
#define SII_DATA_BASE(sc) \
    ((sc)->bar_ns_addr[(sc)->current_port == 0 ? 0 : 2])

#define ATA_RD16(sc, off) \
    ddi_get16(SII_DATA_HANDLE(sc), \
              (uint16_t *)(SII_DATA_BASE(sc) + (off)))
#define ATA_WR16(sc, off, v) \
    ddi_put16(SII_DATA_HANDLE(sc), \
              (uint16_t *)(SII_DATA_BASE(sc) + (off)), (uint16_t)(v))

/*
 * Block (FIFO) transfers to/from the 16-bit data port.  The device
 * address is fixed (DDI_DEV_NO_AUTOINCR); the host buffer auto-advances.
 * `words` is the number of 16-bit words.  No-swap handle (see above).
 */
#define ATA_REP_RD16(sc, hostp, words) \
    ddi_rep_get16(SII_DATA_HANDLE(sc), (uint16_t *)(hostp), \
        (uint16_t *)(SII_DATA_BASE(sc) + ATA_DATA), \
        (size_t)(words), DDI_DEV_NO_AUTOINCR)
#define ATA_REP_WR16(sc, hostp, words) \
    ddi_rep_put16(SII_DATA_HANDLE(sc), (uint16_t *)(hostp), \
        (uint16_t *)(SII_DATA_BASE(sc) + ATA_DATA), \
        (size_t)(words), DDI_DEV_NO_AUTOINCR)

/* Byte-swap a 16-bit IDENTIFY word read through the no-swap data port. */
#define SII_SWAB16(x) ((uint16_t)((((uint16_t)(x) & 0x00FF) << 8) | \
                                  (((uint16_t)(x) & 0xFF00) >> 8)))

/* 8-bit Bus Master register read/write                               */
#define BM_RD8(sc, off) \
    ddi_get8(SII_BM_HANDLE(sc), \
             (uint8_t *)(SII_BM_BASE(sc) + (off)))
#define BM_WR8(sc, off, v) \
    ddi_put8(SII_BM_HANDLE(sc), \
             (uint8_t *)(SII_BM_BASE(sc) + (off)), (uint8_t)(v))

/* 32-bit Bus Master PRDT address write (little-endian on PCI)        */
#define BM_WR32(sc, off, v) \
    ddi_put32(SII_BM_HANDLE(sc), \
              (uint32_t *)(SII_BM_BASE(sc) + (off)), (uint32_t)(v))

#endif /* _SII3512_H */
