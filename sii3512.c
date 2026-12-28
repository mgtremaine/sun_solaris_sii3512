/*
 * sii3512.c -- Solaris 9 SPARC block driver for Silicon Image SiI3512 SATA
 *
 * Binding: PCI alias "pci1095,3512"
 * Targets: Sun Ultra 5/10, OpenBoot 3.31, Solaris 9 SPARC (sparcv9 kernel)
 *
 * Architecture:
 *   - PCI leaf driver; binds via add_drv alias "pci1095,3512"
 *   - Maps BARs 0-4 via ddi_regs_map_setup (rnumber 1-5)
 *   - BAR5 (SATA PHY) accessed indirectly via PCI config regs 0xC0/0xC4
 *   - Bus-master DMA reads and writes through a 128 KB bounce buffer
 *     (see sii_use_dma); polled PIO remains as the fallback
 *   - Synchronous strategy(9E); DMA completion by interrupt
 *   - dump(9E) for crash dumps, by polled PIO
 *   - 48-bit LBA where the drive has it; capacity up to about 539 GB
 *   - Exposes up to 2 block/raw minor nodes (2 SATA ports, no master/slave)
 *   - Uses physio(9F) for character-device read/write paths
 *   - SATA link detection via SStatus; COMRESET via SControl
 *
 * Adapted from the working pdc20269.c (Promise PDC20269 PATA driver).
 * Key differences: 2 ports instead of 4 devices, SATA PHY management,
 * COMRESET instead of ATA SRST, always device 0 (0xE0, no master/slave).
 */

#include <sys/types.h>
#include <sys/cmn_err.h>
#include <sys/conf.h>
#include <sys/ddi.h>
#include <sys/devops.h>
#include <sys/errno.h>
#include <sys/file.h>
#include <sys/kmem.h>
#include <sys/ksynch.h>
#include <sys/modctl.h>
#include <sys/open.h>
#include <sys/pci.h>
#include <sys/stat.h>
#include <sys/sunddi.h>
#include <sys/promif.h>
#include <sys/buf.h>
#include <sys/uio.h>
#include <sys/dkio.h>
#include <sys/vtoc.h>
#include <sys/dklabel.h>
#include <sys/dktp/dadkio.h>

#include "sii3512.h"

/* ================================================================== */
/* Module globals                                                       */
/* ================================================================== */

/* Drive write cache: 1 = enable it (default), 0 = turn it off. */
volatile int sii_wcache = 1;

static void *sii3512_state;   /* soft-state anchor */

/*
 * Transfer mode.  Bus-master DMA is the default for both directions; set
 * either variable to 0 (/etc/system, or mdb -kw on a running kernel) to
 * fall back to polled PIO.
 *
 * Three rules make DMA work on this chip (datasheet SiI-DS-0102):
 *   - FIFO request thresholds stay at zero (sii_dma_config);
 *   - the drive's interrupt is on during DMA, and a transfer is over only
 *     when the engine is idle AND the completion bit is set.  An idle
 *     engine alone does not mean a write has reached the drive, and
 *     stopping the engine early throws data away;
 *   - the task file is not touched while the engine is enabled: the chip
 *     answers with a target abort.
 */
volatile int sii_use_dma = 1;          /* reads  */
volatile int sii_use_dma_write = 1;    /* writes */

/* 1: sleep until the DMA completion interrupt.  0: poll for it. */
volatile int sii_use_intr = 1;
uint_t sii_intr_count;                 /* completion interrupts taken   */
uint_t sii_intr_missed;                /* finished without one          */
uint_t sii_premapped;                  /* buffers the caller had mapped */

/* ================================================================== */
/* DMA attributes                                                       */
static int sii_rw_sectors_dma(sii3512_t *sc, caddr_t buf, uint32_t lba,
    int count, boolean_t write);

/* ================================================================== */

/*
 * DMA attributes for the 128 KB bounce buffer (consistent DMA).
 * SiI3512 bus-master DMA is 32-bit; PRDT entries split into 32 KB chunks.
 * Note: dma_attr_count_max must be (2^n - 1) per DDI spec.
 */
static ddi_dma_attr_t sii_buf_dma_attr = {
    DMA_ATTR_V0,            /* version                                 */
    0x00000000ULL,          /* dma_attr_addr_lo                        */
    0xFFFFFFFFULL,          /* dma_attr_addr_hi -- 32-bit DMA          */
    0x0001FFFFULL,          /* dma_attr_count_max -- (2^17 - 1)        */
    0x00020000ULL,          /* dma_attr_align -- 128 KB aligned        */
    0x00000FFF,             /* dma_attr_burstsizes                     */
    0x00000001,             /* dma_attr_minxfer                        */
    0x0001FFFFULL,          /* dma_attr_maxxfer -- (2^17 - 1)          */
    0xFFFFFFFFULL,          /* dma_attr_seg -- no segment limit        */
    1,                      /* dma_attr_sgllen -- single contiguous    */
    SII_SECTOR_SIZE,        /* dma_attr_granular                       */
    0                       /* dma_attr_flags                          */
};

/*
 * DMA attributes for the PRDT (SII_PRDT_ENTRIES * 8 bytes, 4-byte aligned).
 */
static ddi_dma_attr_t sii_prdt_dma_attr = {
    DMA_ATTR_V0,
    0x00000000ULL,
    0xFFFFFFFFULL,
    0x0000001FULL,          /* count_max: 32 bytes (2^5 - 1)           */
    0x00000004ULL,          /* 4-byte aligned                          */
    0x00000FFF,
    1,
    0x0000001FULL,          /* maxxfer: 32 bytes                       */
    0xFFFFFFFFULL,          /* seg: no boundary constraint             */
    1,
    1,
    0
};

/*
 * Access attributes for PCI I/O-space registers (ATA task-file, BM).
 * SPARC is big-endian; the ATA/PCI register file is little-endian x86
 * legacy.  DDI_STRUCTURE_LE_ACC makes ddi_get* / ddi_put* byte-swap
 * automatically so we see native (little-endian) values.
 */
static ddi_device_acc_attr_t reg_acc_attr = {
    DDI_DEVICE_ATTR_V0,
    DDI_STRUCTURE_LE_ACC,
    DDI_STRICTORDER_ACC
};

/*
 * Access attributes for the 16-bit ATA data port.  DDI_NEVERSWAP_ACC
 * disables byte-swapping so disk payload is transferred byte-for-byte,
 * matching the DMA read path (bcopy, no swap).  See the ATA_RD16 /
 * ATA_REP_WR16 macros in sii3512.h.  Only the command-block BARs
 * (index 0 and 2) are mapped a second time with this attribute.
 */
static ddi_device_acc_attr_t reg_ns_acc_attr = {
    DDI_DEVICE_ATTR_V0,
    DDI_NEVERSWAP_ACC,
    DDI_STRICTORDER_ACC
};

/*
 * Access attributes for the PRDT.  The PRDT is built exclusively with
 * ddi_put16/ddi_put32, so DDI_STRUCTURE_LE_ACC gives the little-endian
 * layout the bus-master engine expects.
 */
static ddi_device_acc_attr_t prdt_acc_attr = {
    DDI_DEVICE_ATTR_V0,
    DDI_STRUCTURE_LE_ACC,
    DDI_STRICTORDER_ACC
};

/*
 * Access attributes for the DMA bounce buffer.  MUST be NEVERSWAP.
 *
 * On sun4u, ddi_dma_mem_alloc() honours the endianness attribute by
 * mapping the buffer's kernel virtual address with the UltraSPARC MMU
 * invert-endianness (TTE.IE) bit when little-endian access is requested.
 * Through such a mapping the apparent byte order depends on the SIZE of
 * each CPU access: 1-byte loads return true data while 4-byte loads
 * return each dword byte-reversed.  This is why earlier debug byte-dumps
 * of the bounce buffer looked correct while bcopy() (4-byte loads)
 * delivered dword-reversed data -- there was never any byte reversal in
 * the DMA stream itself, and no stale cache (sun4u DVMA is coherent).
 *
 * Disk payload is an opaque byte stream accessed directly with bcopy(),
 * so the mapping must be byte-true: per ddi_dma_mem_alloc(9F), memory
 * accessed without ddi_get/ddi_put must use DDI_NEVERSWAP_ACC.  With
 * this attribute no software byte-swap of DMA read data is needed (or
 * correct), for any transfer size or alignment.
 */
static ddi_device_acc_attr_t buf_acc_attr = {
    DDI_DEVICE_ATTR_V0,
    DDI_NEVERSWAP_ACC,
    DDI_STRICTORDER_ACC
};

/* ================================================================== */
/* Forward declarations                                                 */
/* ================================================================== */

static int sii3512_getinfo(dev_info_t *, ddi_info_cmd_t, void *, void **);
static int sii3512_attach(dev_info_t *, ddi_attach_cmd_t);
static int sii3512_detach(dev_info_t *, ddi_detach_cmd_t);
static int sii3512_reset(dev_info_t *, ddi_reset_cmd_t);
static int sii3512_open(dev_t *, int, int, cred_t *);
static int sii3512_close(dev_t, int, int, cred_t *);
static int sii3512_strategy(struct buf *);
static int sii3512_dump(dev_t, caddr_t, daddr_t, int);
static int sii3512_read(dev_t, struct uio *, cred_t *);
static int sii3512_write(dev_t, struct uio *, cred_t *);
static int sii3512_ioctl(dev_t, int, intptr_t, int, cred_t *, int *);
static int sii3512_prop_op(dev_t, dev_info_t *, ddi_prop_op_t, int,
                           char *, caddr_t, int *);

/* ================================================================== */
/* DDI entry-point tables                                               */
/* ================================================================== */

static struct cb_ops sii3512_cb_ops = {
    sii3512_open,           /* open                    */
    sii3512_close,          /* close                   */
    sii3512_strategy,       /* strategy (block)        */
    nodev,                  /* print                   */
    sii3512_dump,           /* dump                    */
    sii3512_read,           /* read (char)             */
    sii3512_write,          /* write (char)            */
    sii3512_ioctl,          /* ioctl                   */
    nodev,                  /* devmap                  */
    nodev,                  /* mmap                    */
    nodev,                  /* segmap                  */
    nochpoll,               /* chpoll                  */
    sii3512_prop_op,        /* prop_op                 */
    NULL,                   /* streamtab (not a stream)*/
    D_NEW | D_MP | D_64BIT, /* cb_flag                 */
    CB_REV,                 /* cb_rev                  */
    nodev,                  /* aread                   */
    nodev                   /* awrite                  */
};

static struct dev_ops sii3512_dev_ops = {
    DEVO_REV,               /* devo_rev                */
    0,                      /* devo_refcnt             */
    sii3512_getinfo,        /* devo_getinfo            */
    nulldev,                /* devo_identify           */
    nulldev,                /* devo_probe              */
    sii3512_attach,         /* devo_attach             */
    sii3512_detach,         /* devo_detach             */
    sii3512_reset,          /* devo_reset              */
    &sii3512_cb_ops,        /* devo_cb_ops             */
    NULL,                   /* devo_bus_ops (leaf)     */
    nulldev                 /* devo_power              */
};

static struct modldrv sii3512_modldrv = {
    &mod_driverops,
    "Silicon Image SiI3512 SATA v3.3",
    &sii3512_dev_ops
};

static struct modlinkage sii3512_modlinkage = {
    MODREV_1,
    { &sii3512_modldrv, NULL }
};

/* ================================================================== */
/* Module entry points                                                  */
/* ================================================================== */

int
_init(void)
{
    int ret;

    ret = ddi_soft_state_init(&sii3512_state, sizeof (sii3512_t), 1);
    if (ret != 0)
        return (ret);

    ret = mod_install(&sii3512_modlinkage);
    if (ret != 0)
        ddi_soft_state_fini(&sii3512_state);

    return (ret);
}

int
_info(struct modinfo *modinfop)
{
    return (mod_info(&sii3512_modlinkage, modinfop));
}

int
_fini(void)
{
    int ret;

    ret = mod_remove(&sii3512_modlinkage);
    if (ret == 0)
        ddi_soft_state_fini(&sii3512_state);

    return (ret);
}

/* ================================================================== */
/* getinfo -- map dev_t to dev_info_t / instance                        */
/* ================================================================== */

/*
 * The framework calls getinfo to resolve a dev_t to the corresponding
 * dev_info_t node or instance number.  Required by format(1M), modunload,
 * and any code that queries device properties from a dev_t.
 */
/*ARGSUSED*/
static int
sii3512_getinfo(dev_info_t *dip, ddi_info_cmd_t infocmd,
                void *arg, void **result)
{
    sii3512_t *sc;
    int        instance;

    /*
     * Per DDI spec: the `dip` argument is unreliable and should be
     * ignored.  Derive instance from the dev_t passed via `arg`.
     */
    instance = SII_MINOR_INST(getminor((dev_t)(uintptr_t)arg));

    switch (infocmd) {
    case DDI_INFO_DEVT2DEVINFO:
        sc = ddi_get_soft_state(sii3512_state, instance);
        if (sc == NULL) {
            *result = NULL;
            return (DDI_FAILURE);
        }
        *result = (void *)sc->dip;
        return (DDI_SUCCESS);

    case DDI_INFO_DEVT2INSTANCE:
        *result = (void *)(uintptr_t)instance;
        return (DDI_SUCCESS);

    default:
        *result = NULL;
        return (DDI_FAILURE);
    }
}

/* ================================================================== */
/* prop_op -- dynamic nblocks/size properties for format(1M)            */
/* ================================================================== */

/*
 * format(1M), newfs(1M) and specfs ask for a slice's capacity, which we
 * return dynamically from the VTOC slice table.  "nblocks" is a 32-bit
 * property; "Nblocks" is its 64-bit twin, which specfs reads to find the
 * end of a block device (crash dumps are placed from there).
 *
 * Follows the HPT driver pattern: intercept nblocks/size requests,
 * handle PROP_EXISTS/PROP_LEN/PROP_LEN_AND_VAL_BUF/PROP_LEN_AND_VAL_ALLOC;
 * pass everything else to ddi_prop_op.
 */
static int
sii3512_prop_op(dev_t dev, dev_info_t *dip, ddi_prop_op_t prop_op,
                int mod_flags, char *name, caddr_t valuep, int *lengthp)
{
    sii3512_t *sc;
    int        instance;
    minor_t    mino;
    int        port, slice;
    int        nblocks;
    uint64_t   nblocks64;
    void      *value;
    caddr_t    buffer;
    int        return_size;

    if (dev == DDI_DEV_T_ANY)
        return (ddi_prop_op(dev, dip, prop_op, mod_flags,
                            name, valuep, lengthp));

    /*
     * Only handle "nblocks"/"Nblocks".  "size"/"Size" is deliberately not
     * reported: specfs would return it as st_size of the raw device, and
     * anything over 2 GB then makes a 32-bit stat() fail with EOVERFLOW
     * while the device is open (prtvtoc does exactly that).
     */
    if (strcmp(name, "nblocks") != 0 && strcmp(name, "Nblocks") != 0)
        return (ddi_prop_op(dev, dip, prop_op, mod_flags,
                            name, valuep, lengthp));

    instance = ddi_get_instance(dip);
    sc = ddi_get_soft_state(sii3512_state, instance);
    if (sc == NULL)
        return (DDI_PROP_NOT_FOUND);

    mino  = getminor(dev);
    port  = SII_MINOR_PORT(mino);
    slice = SII_MINOR_SLICE(mino);

    if (port >= SII_NUM_PORTS || !sc->dev_present[port])
        return (DDI_PROP_NOT_FOUND);

    /* Calculate nblocks for this slice. */
    if (sc->vtoc_valid[port])
        nblocks = (int)sc->slice_size[port][slice];
    else if (slice == 2)      /* whole-disk backup slice (no VTOC) */
        nblocks = (int)sc->total_sects[port];
    else
        nblocks = 0;

    nblocks64 = (uint32_t)nblocks;
    if (name[0] == 'N') {
        value = &nblocks64;
        return_size = sizeof (nblocks64);
    } else {
        value = &nblocks;
        return_size = sizeof (nblocks);
    }

    if (prop_op == PROP_EXISTS)
        return (DDI_PROP_SUCCESS);

    if (prop_op == PROP_LEN) {
        *lengthp = return_size;
        return (DDI_PROP_SUCCESS);
    }

    /* PROP_LEN_AND_VAL_ALLOC or PROP_LEN_AND_VAL_BUF */
    if (prop_op == PROP_LEN_AND_VAL_ALLOC) {
        buffer = kmem_alloc((size_t)return_size,
                            (mod_flags & DDI_PROP_CANSLEEP) ?
                            KM_SLEEP : KM_NOSLEEP);
        if (buffer == NULL)
            return (DDI_PROP_NO_MEMORY);
        *(caddr_t *)valuep = buffer;
    } else {
        if (*lengthp < return_size)
            return (DDI_PROP_BUF_TOO_SMALL);
        buffer = valuep;
    }

    *lengthp = return_size;
    bcopy(value, buffer, return_size);

    return (DDI_PROP_SUCCESS);
}

/* ================================================================== */
/* BA5 indirect access -- SATA PHY register I/O                         */
/* ================================================================== */

/*
 * Enable BA5 indirect access mode by setting bit 1 of PCI config
 * register 0x40.  Must be called once during controller init.
 */
static void
sii_enable_ba5(sii3512_t *sc)
{
    uint32_t val;

    val = pci_config_get32(sc->pci_conf_handle, SII_BA5_ENABLE);
    val |= 0x02;
    pci_config_put32(sc->pci_conf_handle, SII_BA5_ENABLE, val);
}

/*
 * Read a 32-bit register from the BAR5 address space via indirect
 * access: write offset to config 0xC0, read data from config 0xC4.
 */
static uint32_t
sii_ba5_read(sii3512_t *sc, uint32_t offset)
{
    pci_config_put32(sc->pci_conf_handle, SII_BA5_IND_ADDR, offset);
    return (pci_config_get32(sc->pci_conf_handle, SII_BA5_IND_DATA));
}

/*
 * Write a 32-bit register in the BAR5 address space via indirect
 * access: write offset to config 0xC0, write data to config 0xC4.
 */
static void
sii_ba5_write(sii3512_t *sc, uint32_t offset, uint32_t val)
{
    pci_config_put32(sc->pci_conf_handle, SII_BA5_IND_ADDR, offset);
    pci_config_put32(sc->pci_conf_handle, SII_BA5_IND_DATA, val);
}

/*
 * Per-port setup for bus-master DMA: tell the controller the device runs
 * UDMA, and keep the FIFO request thresholds at zero.  Non-zero values
 * (Linux derives 3 from our cache line size) left the last bytes of some
 * reads stuck in the FIFO, with the engine active forever.
 */
static void
sii_dma_config(sii3512_t *sc)
{
    int      port = sc->current_port;
    uint32_t mode_reg = (port == 0) ? SII_XFERMODE0 : SII_XFERMODE1;
    uint32_t mode;

    mode = sii_ba5_read(sc, mode_reg);
    sii_ba5_write(sc, mode_reg,
        (mode & ~SII_XFERMODE_MASK) | SII_XFERMODE_UDMA);
    sii_ba5_write(sc, (port == 0) ? SII_FIFOCFG0 : SII_FIFOCFG1, 0);
}

/*
 * Apply the SiI3512 DMA-activate-FIS errata workaround for the current
 * port (SFISCfg = 0x10401554, see sii3512.h).  This was the cause of
 * the sporadic DMA read hangs: the controller rejected the drive's DMA
 * Activate FIS, leaving the drive BSY (status 0xd0) and the BM engine
 * active until the chip's PCI interface deadlocked.  Must be applied
 * before any DMA, and re-applied after a module reset.
 */
static void
sii_apply_fis_fix(sii3512_t *sc)
{
    sii_ba5_write(sc, (sc->current_port == 0) ?
        SII_SFISCFG0 : SII_SFISCFG1, SII_SFISCFG_FIX);
    sii_dma_config(sc);
}

/* ================================================================== */
/* SATA PHY helpers                                                     */
/* ================================================================== */

/*
 * Check SATA link status for the current port.
 * Returns B_TRUE if SStatus DET field (bits[3:0]) == 3
 * (device present and PHY communication established).
 */
static boolean_t
sii_sata_link(sii3512_t *sc)
{
    uint32_t offset;
    uint32_t sstatus;

    offset = (sc->current_port == 0) ? SII_SSTATUS0 : SII_SSTATUS1;
    sstatus = sii_ba5_read(sc, offset);
    return ((sstatus & SII_SSTATUS_DET_MASK) == SII_SSTATUS_DET_ONLINE);
}

/*
 * Sleep, or busy-wait in a panic, where nothing can sleep.  Everything on
 * the dump(9E) path must wait through this.
 */
static void
sii_msleep(int ms)
{
    if (ddi_in_panic())
        drv_usecwait(ms * 1000);
    else
        delay(drv_usectohz(ms * 1000));
}

/*
 * Issue COMRESET to the current port via SControl:
 *   1. Write DET=1, SPD=Gen1 (0x11) to SControl -- initiates reset
 *   2. Wait 10 ms for reset signaling
 *   3. Write DET=0, SPD=Gen1 (0x10) to SControl -- allow link training
 *   4. Wait 2 seconds for link establishment
 *
 * After COMRESET, the attached device (if any) will re-initialize and
 * the SStatus DET field will transition to 3 if a device is present.
 */
static void
sii_comreset(sii3512_t *sc)
{
    uint32_t sctl_off;

    sctl_off = (sc->current_port == 0) ? SII_SCONTROL0 : SII_SCONTROL1;

    /* Assert COMRESET: DET=1, SPD=Gen1, link power management off */
    sii_ba5_write(sc, sctl_off,
                  SII_SCTL_DET_COMRESET | SII_SCTL_SPD_GEN1 |
                  SII_SCTL_IPM_NONE);
    sii_msleep(10);

    /*
     * De-assert COMRESET: DET=0, SPD=Gen1, IPM=3 -- allow link
     * training but forbid Partial/Slumber power states (see
     * SII_SCTL_IPM_NONE: the bridge loses FISes coming out of a link
     * power state, hanging DMA after idle periods).
     */
    sii_ba5_write(sc, sctl_off, SII_SCTL_SPD_GEN1 | SII_SCTL_IPM_NONE);
    sii_msleep(2000);                       /* link establishment */

    /* Clear the SError bits latched by the reset (write-1-to-clear). */
    sii_ba5_write(sc, (sc->current_port == 0) ?
        SII_SERROR0 : SII_SERROR1, 0xFFFFFFFFU);
}

/* ================================================================== */
/* ATA low-level helpers                                                */
/* ================================================================== */

/*
 * Wait until the drive can accept a new command: BSY=0, DRQ=0, DRDY=1.
 * DRQ must be clear -- issuing a command while a previous data phase is
 * still pending is a protocol violation that wedges the SiI3512 bridge.
 *
 * Polls finely at first (status transitions normally take < 1 ms), then
 * backs off to sii_msleep() so a slow drive (SSD garbage collection) does not
 * spin the CPU for seconds with the driver mutex held.
 * Returns B_TRUE on success, B_FALSE on timeout.
 */
static boolean_t
sii_wait_ready(sii3512_t *sc, int timeout_ms)
{
    int     waited_us = 0;
    uint8_t status;

    for (;;) {
        status = ATA_RD8(sc, ATA_STATUS);
        if (!(status & (ATA_STATUS_BSY | ATA_STATUS_DRQ)) &&
            (status & ATA_STATUS_DRDY))
            return (B_TRUE);
        if (waited_us >= timeout_ms * 1000)
            return (B_FALSE);
        if (waited_us < 1000) {
            drv_usecwait(20);
            waited_us += 20;
        } else if (waited_us < 5000) {
            drv_usecwait(1000);
            waited_us += 1000;
        } else {
            sii_msleep(10);                 /* yield              */
            waited_us += 10000;
        }
    }
}

/*
 * Wait until BSY=0 and DRQ=1 (drive ready for a data block), or timeout.
 * Fails fast if the drive aborts the command (BSY=0, ERR=1) instead of
 * spinning out the full timeout.
 */
static boolean_t
sii_wait_drq(sii3512_t *sc, int timeout_ms)
{
    int     waited_us = 0;
    uint8_t status;

    for (;;) {
        status = ATA_RD8(sc, ATA_STATUS);
        if (!(status & ATA_STATUS_BSY)) {
            if (status & ATA_STATUS_DRQ)
                return (B_TRUE);
            if (status & ATA_STATUS_ERR)
                return (B_FALSE);           /* command aborted    */
        }
        if (waited_us >= timeout_ms * 1000)
            return (B_FALSE);
        if (waited_us < 1000) {
            drv_usecwait(20);
            waited_us += 20;
        } else if (waited_us < 5000) {
            drv_usecwait(1000);
            waited_us += 1000;
        } else {
            sii_msleep(10);                 /* yield              */
            waited_us += 10000;
        }
    }
}

/*
 * Select device on the current port.
 * SATA has no master/slave -- always write 0xE0 (LBA, device 0).
 */
static void
sii_select_device(sii3512_t *sc)
{
    ATA_WR8(sc, ATA_DEVICE, 0xE0);
    drv_usecwait(1);                        /* 400ns ATA spec min */
}

/*
 * ATA status-settle pacing.  After a command write, or after the last
 * word of a PIO DRQ block, the drive has up to 400 ns to update
 * BSY/DRQ in the status register.  Polling status sooner reads STALE
 * state -- e.g. DRQ still set from the block just transferred -- which
 * made the old write path stream the next block before the drive was
 * ready, or declare a command complete while the drive was still about
 * to go busy.  One throwaway read of the alternate-status register
 * provides the required delay without disturbing interrupt state (the
 * HPT reference driver uses the same idiom).
 */
static void
sii_pause(sii3512_t *sc)
{
    (void) ATA_CTL_RD8(sc, ATA_DEV_CTRL);   /* alt-status read    */
    drv_usecwait(1);
}

/*
 * Load sector count (1..256) and address for a transfer.  A 48-bit drive
 * takes each register twice, high-order byte first.
 */
static void
sii_load_address(sii3512_t *sc, uint32_t lba, int count)
{
    if (sc->lba48[sc->current_port]) {
        ATA_WR8(sc, ATA_SECTOR_COUNT, (uint8_t)(count >> 8));
        ATA_WR8(sc, ATA_LBA_LOW,  (uint8_t)(lba >> 24));
        ATA_WR8(sc, ATA_LBA_MID,  0);           /* LBA 39:32 */
        ATA_WR8(sc, ATA_LBA_HIGH, 0);           /* LBA 47:40 */
        ATA_WR8(sc, ATA_SECTOR_COUNT, (uint8_t)count);
        ATA_WR8(sc, ATA_LBA_LOW,  (uint8_t)(lba));
        ATA_WR8(sc, ATA_LBA_MID,  (uint8_t)(lba >> 8));
        ATA_WR8(sc, ATA_LBA_HIGH, (uint8_t)(lba >> 16));
        ATA_WR8(sc, ATA_DEVICE, ATA_DEV_LBA);
    } else {
        /* LBA28; a count of 256 is encoded as 0. */
        ATA_WR8(sc, ATA_SECTOR_COUNT, (uint8_t)count);
        ATA_WR8(sc, ATA_LBA_LOW,  (uint8_t)(lba));
        ATA_WR8(sc, ATA_LBA_MID,  (uint8_t)(lba >> 8));
        ATA_WR8(sc, ATA_LBA_HIGH, (uint8_t)(lba >> 16));
        ATA_WR8(sc, ATA_DEVICE,
                0xE0 | ATA_DEV_LBA | (uint8_t)((lba >> 24) & 0x0F));
    }
}

/*
 * The command to issue for a transfer.  Apply this only when writing the
 * command register: callers size DRQ blocks by the 28-bit command code.
 */
static uint8_t
sii_xfer_cmd(sii3512_t *sc, uint8_t cmd)
{
    if (!sc->lba48[sc->current_port])
        return (cmd);
    switch (cmd) {
    case ATA_CMD_READ_SECTORS:   return (ATA_CMD_READ_SECTORS_EXT);
    case ATA_CMD_READ_MULTIPLE:  return (ATA_CMD_READ_MULTIPLE_EXT);
    case ATA_CMD_READ_DMA:       return (ATA_CMD_READ_DMA_EXT);
    case ATA_CMD_WRITE_SECTORS:  return (ATA_CMD_WRITE_SECTORS_EXT);
    case ATA_CMD_WRITE_MULTIPLE: return (ATA_CMD_WRITE_MULTIPLE_EXT);
    case ATA_CMD_WRITE_DMA:      return (ATA_CMD_WRITE_DMA_EXT);
    }
    return (cmd);
}


/* ================================================================== */
/* Bus-Master DMA helpers                                               */
/* ================================================================== */

/*
 * Program the PRDT for a single transfer segment (contiguous DMA buffer).
 *   phys_addr  -- bus-physical start of the data buffer
 *   byte_count -- bytes to transfer (must be <= 32768)
 */
static void
sii_setup_prdt(sii3512_t *sc, uint32_t phys_addr, uint32_t total_bytes)
{
    /*
     * Build PRDT entries, each covering up to 32 KB.
     * PRDT byte_count is 16-bit: 1..65535 literal, 0 means 65536.
     * We use 32 KB chunks so each entry stays within a 64 KB segment.
     */
    int     idx = 0;
    uint32_t remain = total_bytes;
    uint16_t chunk;

    if (total_bytes == 0)
        return;                 /* nothing to map; avoid idx-1 underflow */

    while (remain > 0 && idx < SII_PRDT_ENTRIES) {
        chunk = (uint16_t)MIN(remain, 32768);

        ddi_put32(sc->prdt_acc_handle,
                  &sc->prdt_virt[idx].phys_addr, phys_addr);
        ddi_put16(sc->prdt_acc_handle,
                  &sc->prdt_virt[idx].byte_count, chunk);
        ddi_put16(sc->prdt_acc_handle,
                  &sc->prdt_virt[idx].eot, 0);      /* not last yet */

        phys_addr += chunk;
        remain    -= chunk;
        idx++;
    }

    /* Mark last entry as end-of-table */
    ddi_put16(sc->prdt_acc_handle,
              &sc->prdt_virt[idx - 1].eot, 0x8000);

    /* Flush PRDT to memory before the controller reads it. */
    (void) ddi_dma_sync(sc->prdt_dma_handle, 0,
                        idx * sizeof (sii_prdt_t), DDI_DMA_SYNC_FORDEV);
}

/*
 * Prepare the Bus-Master engine for a transfer: load the PRDT address,
 * clear latched Error/Interrupt status, and set the direction bit --
 * WITHOUT starting the engine.  Direction must be stable before Start
 * is asserted (PIIX4/SFF-8038i).
 */
static void
sii_dma_prep(sii3512_t *sc, boolean_t read_op)
{
    BM_WR32(sc, BM_PRDT_ADDR, sc->prdt_phys);
    BM_WR8(sc, BM_STATUS, BM_STATUS_ERROR | BM_STATUS_INTR);
    BM_WR8(sc, BM_COMMAND, read_op ? BM_CMD_READ : 0);
}

/*
 * Start the engine.  Called AFTER the ATA command has been written to
 * the drive, per the SFF-8038i programming sequence (the HPT reference
 * driver uses the same command-then-start order).  Always write the
 * full value -- never read-modify-write BM_COMMAND, which target-aborts
 * on the Sabre bridge.
 */
static void
sii_dma_go(sii3512_t *sc, boolean_t read_op)
{
    BM_WR8(sc, BM_COMMAND, (read_op ? BM_CMD_READ : 0) | BM_CMD_START);
}

/*
 * Stop DMA engine (clear start bit).
 * Writing 0 clears both START and direction.  This is simpler and
 * safer than read-modify-write, which can read BM_COMMAND at an
 * unsafe time and cause PCI faults on the Sabre bridge.
 */
static void
sii_stop_dma(sii3512_t *sc)
{
    BM_WR8(sc, BM_COMMAND, 0);
}


/* ================================================================== */
/* Device setup and in-band recovery                                   */
/* ================================================================== */

/*
 * Apply the volatile per-device settings: SET MULTIPLE MODE and write
 * cache enable.  Both revert to power-on defaults whenever the device
 * is reset, so this runs at probe AND after every recovery COMRESET.
 *
 * Write cache rationale: with the cache disabled every write must
 * commit to flash before BSY clears; on a SATA SSD, once the internal
 * SLC buffer fills and garbage collection runs, that commit can stall
 * for seconds and trip the ready timeout.  With the cache enabled the
 * drive acks writes into RAM immediately.  What is in
 * the cache is flushed at shutdown (see sii_flush_all).
 */
static void
sii_setup_device(sii3512_t *sc)
{
    int port = sc->current_port;

    /*
     * Tell the drive to stop requesting SATA link power transitions
     * (disable DIPM).  SControl IPM=3 already forbids them at the PHY;
     * this keeps the drive from even asking.  Drives that do not
     * support DIPM abort the command -- harmless, ignore the result.
     */
    if (sii_wait_ready(sc, SII_READY_TIMEOUT)) {
        ATA_WR8(sc, ATA_SECTOR_COUNT, ATA_SATA_FEAT_DIPM);
        ATA_WR8(sc, ATA_FEATURES, ATA_FEAT_DIS_SATA);
        ATA_WR8(sc, ATA_COMMAND, ATA_CMD_SET_FEATURES);
        sii_pause(sc);
        (void) sii_wait_ready(sc, SII_READY_TIMEOUT);
    }

    if (sc->multi_count[port] > 1 &&
        sii_wait_ready(sc, SII_READY_TIMEOUT)) {
        ATA_WR8(sc, ATA_SECTOR_COUNT, (uint8_t)sc->multi_count[port]);
        ATA_WR8(sc, ATA_COMMAND, ATA_CMD_SET_MULTIPLE);
        sii_pause(sc);
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT) ||
            (ATA_RD8(sc, ATA_STATUS) & ATA_STATUS_ERR)) {
            cmn_err(CE_NOTE,
                "!sii3512: port %d: SET MULTIPLE MODE failed, "
                "using single-sector PIO", port);
            sc->multi_count[port] = 1;
        }
    }

    if (sii_wait_ready(sc, SII_READY_TIMEOUT)) {
        ATA_WR8(sc, ATA_FEATURES,
                sii_wcache ? ATA_FEAT_EN_WCACHE : 0x82 /* disable */);
        ATA_WR8(sc, ATA_COMMAND, ATA_CMD_SET_FEATURES);
        sii_pause(sc);
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT) ||
            (ATA_RD8(sc, ATA_STATUS) & ATA_STATUS_ERR)) {
            cmn_err(CE_WARN,
                "sii3512: port %d: failed to enable write cache", port);
        } else {
            cmn_err(CE_NOTE,
                "!sii3512: port %d: write cache %s", port,
                sii_wcache ? "enabled" : "DISABLED");
        }
    }
}

/* Remember a command, for sii_snapshot(). */
static void
sii_trace(sii3512_t *sc, uint8_t cmd, uint32_t lba, int count)
{
    uint_t n = sc->trace_next++ % SII_TRACE;

    sc->trace[n].at    = gethrtime();
    sc->trace[n].cmd   = cmd;
    sc->trace[n].lba   = lba;
    sc->trace[n].count = (uint16_t)count;
    sc->trace[n].port  = (uint8_t)sc->current_port;
    sc->trace[n].st_data = 0;
    sc->trace[n].st_done = 0;
    sc->trace[n].done_us = 0;
}

/* Note how the command just traced appeared to finish. */
static void
sii_trace_done(sii3512_t *sc, uint8_t st_data)
{
    uint_t n = (sc->trace_next - 1) % SII_TRACE;

    sc->trace[n].st_data = st_data;
    sc->trace[n].st_done = ATA_RD8(sc, ATA_STATUS);
    sc->trace[n].done_us =
        (uint32_t)((gethrtime() - sc->trace[n].at) / 1000);
}

/*
 * Log everything we can see about a failed port.  Must run before any
 * recovery step: module reset and COMRESET destroy this state.
 */
static void
sii_snapshot(sii3512_t *sc)
{
    int      port = sc->current_port;
    hrtime_t now = gethrtime();
    uint_t   i;

    cmn_err(CE_WARN, "sii3512: snap: st=%02x alt=%02x err=%02x cnt=%02x "
        "lba=%02x/%02x/%02x dev=%02x bm=%02x",
        ATA_RD8(sc, ATA_STATUS), ATA_CTL_RD8(sc, ATA_DEV_CTRL),
        ATA_RD8(sc, ATA_ERROR), ATA_RD8(sc, ATA_SECTOR_COUNT),
        ATA_RD8(sc, ATA_LBA_HIGH), ATA_RD8(sc, ATA_LBA_MID),
        ATA_RD8(sc, ATA_LBA_LOW), ATA_RD8(sc, ATA_DEVICE),
        BM_RD8(sc, BM_STATUS));
    cmn_err(CE_WARN, "sii3512: snap: SStatus=%08x SError=%08x "
        "SControl=%08x SFISCfg=%08x",
        sii_ba5_read(sc, (port == 0) ? SII_SSTATUS0 : SII_SSTATUS1),
        sii_ba5_read(sc, (port == 0) ? SII_SERROR0 : SII_SERROR1),
        sii_ba5_read(sc, (port == 0) ? SII_SCONTROL0 : SII_SCONTROL1),
        sii_ba5_read(sc, (port == 0) ? SII_SFISCFG0 : SII_SFISCFG1));
    cmn_err(CE_WARN, "sii3512: snap: pcistat=%04x syscfg=%08x tfcfg=%08x",
        pci_config_get16(sc->pci_conf_handle, PCI_CONF_STAT),
        pci_config_get32(sc->pci_conf_handle, SII_CFG_SYSCFG),
        pci_config_get32(sc->pci_conf_handle,
            (port == 0) ? SII_CFG_TFCFG0 : SII_CFG_TFCFG1));

    /* Oldest first; "ago" is measured to this snapshot. */
    for (i = 0; i < SII_TRACE; i++) {
        uint_t n = (sc->trace_next + i) % SII_TRACE;

        if (sc->trace[n].at == 0)
            continue;
        cmn_err(CE_WARN, "sii3512: snap: cmd=%02x port=%d lba=%u count=%u "
            "ago=%lld us data=%02x done=%02x in %u us",
            sc->trace[n].cmd, sc->trace[n].port,
            sc->trace[n].lba, sc->trace[n].count,
            (long long)((now - sc->trace[n].at) / 1000),
            sc->trace[n].st_data, sc->trace[n].st_done,
            sc->trace[n].done_us);
    }
}

/*
 * In-band recovery for a hung port.
 *
 * A hung DMA can wedge the SiI3512 itself, not just the drive: the
 * chip's PCI target interface stops answering I/O cycles (taskfile
 * reads return 0xff) while config space still responds, and a COMRESET
 * alone cannot fix that.  So recovery is chip-out: reset the channel
 * interface, FIFO, arbiter and bus-master state machines via the
 * System Configuration register in CONFIG space, re-apply the SFISCfg
 * errata fix, then COMRESET the link and re-apply the volatile device
 * settings.  All I/O is serialised under sc->mutex, so resetting the
 * shared ARB/PBM logic cannot disturb a concurrent transfer.
 *
 * Returns B_TRUE if the drive came back ready.
 */
static boolean_t
sii_reset_port(sii3512_t *sc)
{
    int      port = sc->current_port;
    uint32_t syscfg, rst;

    sii_stop_dma(sc);
    BM_WR8(sc, BM_STATUS, BM_STATUS_ERROR | BM_STATUS_INTR);

    /* Chip-level module reset (config space; immune to the I/O wedge) */
    rst = (port == 0) ?
        (SII_SYSCFG_IDE0_RST | SII_SYSCFG_FF0_RST) :
        (SII_SYSCFG_IDE1_RST | SII_SYSCFG_FF1_RST);
    rst |= SII_SYSCFG_ARB_RST | SII_SYSCFG_PBM_RST;

    syscfg = pci_config_get32(sc->pci_conf_handle, SII_CFG_SYSCFG);
    pci_config_put32(sc->pci_conf_handle, SII_CFG_SYSCFG, syscfg | rst);
    drv_usecwait(100);
    pci_config_put32(sc->pci_conf_handle, SII_CFG_SYSCFG, syscfg & ~rst);
    drv_usecwait(100);

    /* The module reset may restore SFISCfg defaults -- re-apply.     */
    sii_apply_fis_fix(sc);

    sii_comreset(sc);
    if (!sii_sata_link(sc)) {
        cmn_err(CE_WARN, "sii3512: port %d: no SATA link after recovery "
            "COMRESET -- power cycle the drive", port);
        return (B_FALSE);
    }

    sii_select_device(sc);
    if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
        uint32_t tfcfg_off = (port == 0) ? SII_CFG_TFCFG0 : SII_CFG_TFCFG1;
        uint32_t tfcfg;
        uint32_t sst  = sii_ba5_read(sc,
            (port == 0) ? SII_SSTATUS0 : SII_SSTATUS1);
        uint32_t serr = sii_ba5_read(sc,
            (port == 0) ? SII_SERROR0 : SII_SERROR1);

        cmn_err(CE_WARN, "sii3512: port %d: still not ready after "
            "COMRESET (status=0x%02x bm=0x%02x SStatus=0x%08x "
            "SError=0x%08x) -- pulsing channel reset",
            port, ATA_RD8(sc, ATA_STATUS), BM_RD8(sc, BM_STATUS),
            sst, serr);

        /*
         * Stage 2: per-channel hardware reset via the Channel Rst bit
         * (config space, so it reaches the chip even when I/O cycles
         * are not being answered).  Re-apply the FIS fix afterwards
         * and give the device time to re-initialise.
         */
        tfcfg = pci_config_get32(sc->pci_conf_handle, tfcfg_off);
        pci_config_put32(sc->pci_conf_handle, tfcfg_off,
            tfcfg | SII_TFCFG_CH_RST);
        drv_usecwait(100);                  /* RST pulse >= 25 us  */
        pci_config_put32(sc->pci_conf_handle, tfcfg_off,
            tfcfg & ~SII_TFCFG_CH_RST);

        sii_apply_fis_fix(sc);
        sii_comreset(sc);

        sii_select_device(sc);
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
            cmn_err(CE_WARN, "sii3512: port %d: not ready after channel "
                "reset (status=0x%02x) -- power cycle the drive",
                port, ATA_RD8(sc, ATA_STATUS));
            return (B_FALSE);
        }
    }

    ATA_CTL_WR8(sc, ATA_DEV_CTRL, 0x02);    /* nIEN=1: polling mode */
    sii_setup_device(sc);
    return (B_TRUE);
}

static boolean_t
sii_recover(sii3512_t *sc)
{
    int port = sc->current_port;

    cmn_err(CE_WARN,
        "sii3512: port %d: attempting recovery (status=0x%02x)",
        port, ATA_RD8(sc, ATA_STATUS));
    sii_snapshot(sc);

    if (!sii_reset_port(sc))
        return (B_FALSE);

    cmn_err(CE_NOTE, "sii3512: port %d: recovery successful", port);
    return (B_TRUE);
}

/* ================================================================== */
/* ATA DMA I/O                                                          */
/* ================================================================== */

/*
 * A transfer is over when the engine is idle and the controller has
 * latched the drive's interrupt (all data is then in memory) or a PCI
 * error.
 */
static boolean_t
sii_dma_finished(sii3512_t *sc)
{
    uint8_t bm = BM_RD8(sc, BM_STATUS);

    return (!(bm & BM_STATUS_ACTIVE) &&
        (bm & (BM_STATUS_INTR | BM_STATUS_ERROR)) != 0);
}

/*
 * Gate the channel's interrupt at the controller.  The PCI line is level
 * triggered and the drive holds it until its status register is read,
 * which is not allowed while the engine runs -- so it is masked here
 * instead.  The gate is open only while a transfer is being waited for.
 * Caller holds intr_mutex.
 */
static void
sii_intr_gate(sii3512_t *sc, boolean_t open)
{
    uint32_t bit = (sc->current_port == 0) ?
        SII_SYSCFG_IDE0_INT_BLOCK : SII_SYSCFG_IDE1_INT_BLOCK;
    uint32_t syscfg = pci_config_get32(sc->pci_conf_handle, SII_CFG_SYSCFG);

    syscfg = open ? (syscfg & ~bit) : (syscfg | bit);
    pci_config_put32(sc->pci_conf_handle, SII_CFG_SYSCFG, syscfg);
}

static uint_t
sii_intr(caddr_t arg)
{
    sii3512_t *sc = (sii3512_t *)arg;
    uint_t     ret = DDI_INTR_UNCLAIMED;

    mutex_enter(&sc->intr_mutex);
    if (sc->dma_armed) {
        if (BM_RD8(sc, BM_STATUS) & (BM_STATUS_INTR | BM_STATUS_ERROR)) {
            ret = DDI_INTR_CLAIMED;
            sii_intr_count++;
        }
        /* Ours, or a line we cannot explain: never let it storm. */
        if (ret == DDI_INTR_CLAIMED || ++sc->intr_strays > 1000) {
            sii_intr_gate(sc, B_FALSE);
            sc->dma_armed = B_FALSE;
            sc->dma_done = B_TRUE;
            cv_signal(&sc->intr_cv);
        }
    }
    mutex_exit(&sc->intr_mutex);
    return (ret);
}

/* Call just before starting the engine. */
static void
sii_intr_arm(sii3512_t *sc)
{
    if (!sc->intr_added || !sii_use_intr || ddi_in_panic())
        return;
    mutex_enter(&sc->intr_mutex);
    sc->dma_done = B_FALSE;
    sc->dma_armed = B_TRUE;
    sc->intr_strays = 0;
    sii_intr_gate(sc, B_TRUE);
    mutex_exit(&sc->intr_mutex);
}

/* Wait for the transfer to end.  B_FALSE if it never does. */
static boolean_t
sii_dma_wait(sii3512_t *sc)
{
    boolean_t missed = B_FALSE;
    int       i;

    if (sc->intr_added && !ddi_in_panic()) {
        mutex_enter(&sc->intr_mutex);
        if (sc->dma_armed || sc->dma_done) {
            clock_t end = ddi_get_lbolt() +
                drv_usectohz(SII_DMA_TIMEOUT * 10000);

            while (!sc->dma_done) {
                if (cv_timedwait(&sc->intr_cv, &sc->intr_mutex, end) == -1)
                    break;
            }
            missed = !sc->dma_done;
            sc->dma_armed = B_FALSE;
            sc->dma_done = B_FALSE;
            sii_intr_gate(sc, B_FALSE);
        }
        mutex_exit(&sc->intr_mutex);
    }

    /* After an interrupt this succeeds at once; without one it polls. */
    for (i = 0; i < 500; i++) {
        if (sii_dma_finished(sc)) {
            if (missed) {
                sii_intr_missed++;
                cmn_err(CE_WARN, "sii3512: port %d: DMA finished "
                    "without an interrupt", sc->current_port);
            }
            return (B_TRUE);
        }
        drv_usecwait(10);
    }
    if (missed)
        return (B_FALSE);           /* the full time has passed already */
    for (i = 0; i < SII_DMA_TIMEOUT; i++) {
        if (sii_dma_finished(sc))
            return (B_TRUE);
        sii_msleep(1);
    }
    return (B_FALSE);
}

static void
sii_intr_attach(dev_info_t *dip, sii3512_t *sc)
{
    if (ddi_intr_hilevel(dip, 0) != 0 ||
        ddi_get_iblock_cookie(dip, 0, &sc->iblock) != DDI_SUCCESS) {
        cmn_err(CE_NOTE, "!sii3512: no usable interrupt, polling");
        return;
    }
    mutex_init(&sc->intr_mutex, NULL, MUTEX_DRIVER, (void *)sc->iblock);
    cv_init(&sc->intr_cv, NULL, CV_DRIVER, NULL);
    if (ddi_add_intr(dip, 0, NULL, NULL, sii_intr, (caddr_t)sc) !=
        DDI_SUCCESS) {
        cmn_err(CE_NOTE, "!sii3512: ddi_add_intr failed, polling");
        cv_destroy(&sc->intr_cv);
        mutex_destroy(&sc->intr_mutex);
        return;
    }
    sc->intr_added = B_TRUE;
}

/* Log everything known about a stalled DMA, before anything is reset. */
static void
sii_dma_stall(sii3512_t *sc, int xfer)
{
    int      port = sc->current_port;
    uint8_t  bm = BM_RD8(sc, BM_STATUS);
    uint32_t bm2 = sii_ba5_read(sc, port ? 0x18 : 0x10);
    uint32_t prd = sii_ba5_read(sc, port ? 0x0C : 0x04);
    uint32_t fifo = sii_ba5_read(sc, port ? SII_FIFOCFG1 : SII_FIFOCFG0);
    int      s, arrived = 0;

    if (xfer > 0)
        (void) ddi_dma_sync(sc->buf_dma_handle, 0, xfer * 512,
                            DDI_DMA_SYNC_FORCPU);
    for (s = 0; s < xfer; s++)
        if (*(uint32_t *)(sc->buf_virt + s * 512 + 508) != 0x5EC7DEAD)
            arrived++;
    cmn_err(CE_WARN, "sii3512: stall: bm=%02x bm2=%08x fifo=%08x "
        "prd=%08x table=%08x buf=%08x sectors=%d arrived=%d",
        bm, bm2, fifo, prd, sc->prdt_phys, sc->buf_phys, xfer, arrived);
}

/*
 * Read `count` sectors starting at LBA `lba` from the current port
 * into caller buffer `buf` (kernel virtual address).
 *
 * DMA fills sc->buf_virt, then a plain bcopy moves the data to the
 * caller.  The bounce buffer is mapped DDI_NEVERSWAP_ACC, so the copy
 * is byte-true for any size/alignment -- no software byte-swap (see
 * buf_acc_attr).  On-disk data is true SPARC byte order, matching the
 * PIO write path.  Transfers up to SII_MAX_SECTORS per command.
 *
 * Each chunk is retried once after a COMRESET recovery if the drive
 * times out or reports an error.
 *
 * NOT USED unless sii_use_dma is set (see the tunable's comment): the
 * Sabre + SiI3512 DMA read path sporadically hangs unrecoverably.
 *
 * Returns the number of sectors actually read, or 0 on error.
 */
static int
sii_rw_sectors_dma(sii3512_t *sc, caddr_t buf, uint32_t lba, int count,
    boolean_t write)
{
    int      xfer;          /* sectors in this chunk */
    int      total = 0;
    uint32_t bytes;
    const char *op = write ? "write" : "read";

    while (count > 0) {
        int     retried = 0;
        uint8_t bm_stat;

        xfer  = MIN(count, SII_MAX_SECTORS);
        bytes = (uint32_t)xfer * SII_SECTOR_SIZE;

retry:
        sii_select_device(sc);
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
            cmn_err(CE_WARN, "sii3512: port %d: "
                    "not ready before %s (LBA %u) status=0x%02x",
                    sc->current_port, op, lba, ATA_RD8(sc, ATA_STATUS));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }

        /*
         * Ensure the engine is idle, then program the PRDT, clear
         * stale status, and set direction -- all BEFORE the ATA
         * command.  Start is asserted only after the command is in
         * the drive (SFF-8038i order, as in the HPT driver).
         */
        sii_stop_dma(sc);
        if (write) {
            bcopy(buf, sc->buf_virt, bytes);
        } else {
            int s;

            for (s = 0; s < xfer; s++)
                *(uint32_t *)(sc->buf_virt + s * 512 + 508) = 0x5EC7DEAD;
        }
        (void) ddi_dma_sync(sc->buf_dma_handle, 0, bytes,
                            DDI_DMA_SYNC_FORDEV);
        /*
         * The drive's interrupt must be on for DMA, or the controller
         * never sets its completion bit.  It cannot reach the PCI bus:
         * SYSCFG blocks it.
         */
        ATA_CTL_WR8(sc, ATA_DEV_CTRL, 0x00);
        sii_setup_prdt(sc, sc->buf_phys, bytes);
        sii_dma_prep(sc, !write);

        sii_load_address(sc, lba, xfer);

        /*
         * Issue the command, let status settle, then start the engine.
         * While it runs, the task file must not be touched: the SiI3512
         * target-aborts such accesses.  Only BM registers until stopped.
         */
        ATA_WR8(sc, ATA_COMMAND, sii_xfer_cmd(sc,
                write ? ATA_CMD_WRITE_DMA : ATA_CMD_READ_DMA));
        sii_pause(sc);
        sii_intr_arm(sc);
        sii_dma_go(sc, !write);
        sii_trace(sc, write ? ATA_CMD_WRITE_DMA : ATA_CMD_READ_DMA,
            lba, xfer);

        /*
         * A timeout is a hard error: the transfer did not finish and
         * the bounce buffer contents are NOT valid.
         */
        {
            boolean_t done = sii_dma_wait(sc);

            if (!done) {
                sii_dma_stall(sc, write ? 0 : xfer);
                sii_stop_dma(sc);
                cmn_err(CE_WARN, "sii3512: port %d: "
                    "DMA %s timeout (LBA %u) status=0x%02x",
                    sc->current_port, op, lba, ATA_RD8(sc, ATA_STATUS));
                if (retried++ == 0 && sii_recover(sc))
                    goto retry;
                return (total);
            }
        }

        /*
         * Post-DMA sequence (per BMIDE spec):
         *  1. Read BM Status BEFORE clearing Start -- captures Error
         *  2. Stop DMA (clear Start bit)
         *  3. Brief settle delay for the Sabre PCI bridge
         *  4. Clear latched Error/Interrupt (write-1-to-clear)
         */
        bm_stat = BM_RD8(sc, BM_STATUS);
        sii_stop_dma(sc);
        sii_trace_done(sc, bm_stat);
        ATA_CTL_WR8(sc, ATA_DEV_CTRL, 0x02);
        drv_usecwait(100);              /* Sabre PCI bridge flush */
        BM_WR8(sc, BM_STATUS, BM_STATUS_ERROR | BM_STATUS_INTR);
        if (bm_stat & BM_STATUS_ERROR) {
            cmn_err(CE_WARN,
                "sii3512: DMA %s error at LBA %u (bm=0x%02x)",
                op, lba, bm_stat);
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }

        /* The drive must end the command ready and error-free.      */
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
            cmn_err(CE_WARN, "sii3512: port %d: "
                "not ready after %s (LBA %u) status=0x%02x",
                sc->current_port, op, lba, ATA_RD8(sc, ATA_STATUS));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }
        if (ATA_RD8(sc, ATA_STATUS) & (ATA_STATUS_ERR | 0x20 /* DF */)) {
            cmn_err(CE_WARN,
                "sii3512: port %d: %s error at LBA %u (err=0x%02x)",
                sc->current_port, op, lba, ATA_RD8(sc, ATA_ERROR));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }

        if (!write) {
            /* Sync bounce buffer for CPU access, then copy out.     */
            (void) ddi_dma_sync(sc->buf_dma_handle, 0,
                                bytes, DDI_DMA_SYNC_FORCPU);
            bcopy(sc->buf_virt, buf, bytes);
        }

        buf   += bytes;
        lba   += (uint32_t)xfer;
        count -= xfer;
        total += xfer;
    }
    return (total);
}

/*
 * Read `count` sectors starting at LBA `lba` into `buf` using PIO --
 * READ MULTIPLE (0xC4) when the drive supports it, else READ SECTORS
 * (0x20).  Mirrors the (long-proven) PIO write path: up to 256 sectors
 * per command, one ATA_REP_RD16 block transfer per DRQ block through
 * the NO-SWAP data-port handle, so byte order matches PIO writes
 * exactly.  No bounce buffer, no BM engine, no DMA-activate FIS.
 *
 * Each chunk is retried once after recovery on timeout or error.
 * Returns the number of sectors actually read, or 0 on error.
 */
static int
sii_read_sectors_pio(sii3512_t *sc, caddr_t buf, uint32_t lba, int count)
{
    int total = 0;

    while (count > 0) {
        int       xfer = MIN(count, 256);   /* sectors this command  */
        int       retried = 0;
        int       mc, remain;
        uint16_t *dst;
        uint8_t   cmd;

retry:
        mc = sc->multi_count[sc->current_port];
        if (mc < 1)
            mc = 1;
        cmd = (mc > 1) ? ATA_CMD_READ_MULTIPLE : ATA_CMD_READ_SECTORS;
        remain = xfer;
        dst    = (uint16_t *)buf;

        sii_select_device(sc);
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
            cmn_err(CE_WARN, "sii3512: port %d: "
                    "not ready before read (LBA %u) status=0x%02x",
                    sc->current_port, lba, ATA_RD8(sc, ATA_STATUS));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }

        sii_load_address(sc, lba, xfer);

        sii_trace(sc, cmd, lba, xfer);
        ATA_WR8(sc, ATA_COMMAND, sii_xfer_cmd(sc, cmd));
        sii_pause(sc);          /* let BSY/DRQ settle before polling */

        /*
         * Drain the data in DRQ blocks (min(remaining, mc) sectors for
         * READ MULTIPLE, 1 for READ SECTORS).  The pacing pause after
         * each block matters here just as in the write path.
         */
        while (remain > 0) {
            int blk = (cmd == ATA_CMD_READ_MULTIPLE) ?
                      MIN(remain, mc) : 1;

            if (!sii_wait_drq(sc, SII_DRQ_TIMEOUT)) {
                cmn_err(CE_WARN, "sii3512: port %d: "
                    "DRQ timeout for read (LBA %u) status=0x%02x",
                    sc->current_port, lba, ATA_RD8(sc, ATA_STATUS));
                if (retried++ == 0 && sii_recover(sc))
                    goto retry;
                return (total);
            }

            ATA_REP_RD16(sc, dst, blk * (SII_SECTOR_SIZE / 2));
            sii_pause(sc);

            dst    += blk * (SII_SECTOR_SIZE / 2);
            remain -= blk;
        }

        /* Wait for command completion and check for errors. */
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
            cmn_err(CE_WARN, "sii3512: port %d: "
                "not ready after read (LBA %u) status=0x%02x",
                sc->current_port, lba, ATA_RD8(sc, ATA_STATUS));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }
        if (ATA_RD8(sc, ATA_STATUS) & ATA_STATUS_ERR) {
            cmn_err(CE_WARN,
                "sii3512: port %d: read error at LBA %u (err=0x%02x)",
                sc->current_port, lba, ATA_RD8(sc, ATA_ERROR));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }

        buf   += (size_t)xfer * SII_SECTOR_SIZE;
        lba   += (uint32_t)xfer;
        count -= xfer;
        total += xfer;
    }
    return (total);
}

/*
 * Read dispatcher: PIO by default, DMA only when the sii_use_dma
 * tunable is set (see its comment at the top of this file).
 */
static int
sii_read_sectors(sii3512_t *sc, caddr_t buf, uint32_t lba, int count)
{
    if (sii_use_dma)
        return (sii_rw_sectors_dma(sc, buf, lba, count, B_FALSE));
    return (sii_read_sectors_pio(sc, buf, lba, count));
}

/*
 * Write `count` sectors starting at LBA `lba` from caller buffer `buf`
 * using polled PIO.
 *
 * Throughput: when the drive supports it (multi_count > 1, set up via
 * SET MULTIPLE MODE at probe) we use WRITE MULTIPLE (0xC5), transferring
 * up to multi_count sectors per DRQ block; otherwise WRITE SECTORS (0x30),
 * one sector per DRQ.  Up to 256 sectors are issued per command (LBA28
 * sector-count limit).  Each DRQ block is moved with a single
 * ddi_rep_put16() block transfer via the NO-SWAP data-port handle, so the
 * on-disk byte order matches the DMA read path exactly.
 *
 * Returns the number of sectors actually written, or 0 on error.
 */
static int
sii_write_sectors_pio(sii3512_t *sc, caddr_t buf, uint32_t lba, int count)
{
    int total = 0;

    while (count > 0) {
        int       xfer = MIN(count, 256);   /* sectors this command  */
        int       retried = 0;
        int       mc, remain;
        uint16_t *src;
        uint8_t   cmd;

retry:
        /*
         * multi_count can be downgraded by a recovery COMRESET (if
         * SET MULTIPLE MODE fails on re-apply), so derive the command
         * and block size fresh on every attempt.
         */
        mc = sc->multi_count[sc->current_port];
        if (mc < 1)
            mc = 1;
        cmd = (mc > 1) ? ATA_CMD_WRITE_MULTIPLE : ATA_CMD_WRITE_SECTORS;
        remain = xfer;
        src    = (uint16_t *)buf;

        sii_select_device(sc);
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
            cmn_err(CE_WARN, "sii3512: port %d: "
                    "not ready before write (LBA %u) status=0x%02x",
                    sc->current_port, lba, ATA_RD8(sc, ATA_STATUS));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }

        sii_load_address(sc, lba, xfer);

        sii_trace(sc, cmd, lba, xfer);
        ATA_WR8(sc, ATA_COMMAND, sii_xfer_cmd(sc, cmd));
        sii_pause(sc);          /* let BSY/DRQ settle before polling */

        /*
         * Transfer the data in DRQ blocks.  For WRITE MULTIPLE the block
         * is min(remaining, mc) sectors; for WRITE SECTORS it is 1 sector.
         * The drive raises DRQ before each block.
         *
         * The sii_pause() after each block is essential: status is not
         * valid for ~400 ns after the last data word, and polling it
         * sooner can read a STALE DRQ=1 left over from the block just
         * sent, causing the next block to be streamed while the drive
         * is still busy -- which wedges the SiI3512 bridge (this was
         * the source of the "not ready" cascades during newfs and
         * installboot).
         */
        while (remain > 0) {
            int blk = (cmd == ATA_CMD_WRITE_MULTIPLE) ?
                      MIN(remain, mc) : 1;

            if (!sii_wait_drq(sc, SII_DRQ_TIMEOUT)) {
                cmn_err(CE_WARN, "sii3512: port %d: "
                    "DRQ timeout for write (LBA %u) status=0x%02x",
                    sc->current_port, lba, ATA_RD8(sc, ATA_STATUS));
                if (retried++ == 0 && sii_recover(sc))
                    goto retry;
                return (total);
            }

            ATA_REP_WR16(sc, src, blk * (SII_SECTOR_SIZE / 2));
            sii_pause(sc);

            src    += blk * (SII_SECTOR_SIZE / 2);
            remain -= blk;
        }

        /* Wait for drive to finish the whole command. */
        cmd = ATA_CTL_RD8(sc, ATA_DEV_CTRL);    /* for the trace */
        if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
            cmn_err(CE_WARN,
                "sii3512: port %d: not ready after write (LBA %u) "
                "status=0x%02x",
                sc->current_port, lba, ATA_RD8(sc, ATA_STATUS));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }

        sii_trace_done(sc, cmd);

        /* Check for errors */
        if (ATA_RD8(sc, ATA_STATUS) & ATA_STATUS_ERR) {
            cmn_err(CE_WARN,
                "sii3512: port %d: write error at LBA %u "
                "(err=0x%02x)",
                sc->current_port, lba,
                ATA_RD8(sc, ATA_ERROR));
            if (retried++ == 0 && sii_recover(sc))
                goto retry;
            return (total);
        }

        buf   += (size_t)xfer * SII_SECTOR_SIZE;
        lba   += (uint32_t)xfer;
        count -= xfer;
        total += xfer;
    }
    return (total);
}

/* Bus-master DMA unless sii_use_dma_write is 0. */
static int
sii_write_sectors(sii3512_t *sc, caddr_t buf, uint32_t lba, int count)
{
    if (sii_use_dma_write)
        return (sii_rw_sectors_dma(sc, buf, lba, count, B_TRUE));
    return (sii_write_sectors_pio(sc, buf, lba, count));
}

/* ================================================================== */
/* Device probing                                                       */
/* ================================================================== */

/*
 * Probe a single SATA port.  First checks SATA link status via SStatus;
 * if no link, issues COMRESET and checks again.  If link is up, waits
 * for the device to become ready and issues IDENTIFY DEVICE.
 *
 * Returns B_TRUE if a device was found and identified.
 */
static boolean_t
sii_probe_one(sii3512_t *sc, int port)
{
    uint16_t id[256];

    sc->current_port = port;

    /* Check SATA link status first */
    if (!sii_sata_link(sc)) {
        /* No link -- try COMRESET to bring up the PHY */
        cmn_err(CE_NOTE, "!sii3512: port %d: no SATA link, "
                "issuing COMRESET", port);
        sii_comreset(sc);

        if (!sii_sata_link(sc)) {
            cmn_err(CE_NOTE, "!sii3512: port %d: no device "
                    "after COMRESET", port);
            return (B_FALSE);
        }
    }

    cmn_err(CE_NOTE, "!sii3512: port %d: SATA link established", port);

    /* SATA link is up -- select device and wait for ready */
    sii_select_device(sc);

    if (!sii_wait_ready(sc, SII_READY_TIMEOUT)) {
        cmn_err(CE_WARN,
            "sii3512: port %d: not ready, status=0x%02x",
            port, ATA_RD8(sc, ATA_STATUS));
        return (B_FALSE);
    }

    /* Issue IDENTIFY DEVICE */
    ATA_WR8(sc, ATA_COMMAND, ATA_CMD_IDENTIFY);
    delay(drv_usectohz(400));               /* ~1 tick settling time  */

    if (ATA_RD8(sc, ATA_STATUS) == 0xFF)
        return (B_FALSE);

    if (!sii_wait_drq(sc, SII_DRQ_TIMEOUT)) {
        cmn_err(CE_WARN,
            "sii3512: port %d: DRQ timeout after IDENTIFY, status=0x%02x",
            port, ATA_RD8(sc, ATA_STATUS));
        return (B_FALSE);
    }

    /*
     * Read all 256 IDENTIFY words via a single block transfer.  The
     * data port uses the no-swap handle, so each word is in device
     * (little-endian) order; SII_SWAB16() converts the words we
     * interpret as numbers to native byte order.
     */
    ATA_REP_RD16(sc, id, 256);
    sii_pause(sc);              /* status settles after the data block */

    /* Model (words 27-46) and firmware (23-26): first character of each
     * pair is in the high byte, which is second in wire order. */
    {
        const char *raw = (const char *)id;
        char model[41], fw[9];
        int  k;

        for (k = 0; k < 40; k++)
            model[k] = raw[27 * 2 + (k ^ 1)];
        model[40] = '\0';
        for (k = 0; k < 8; k++)
            fw[k] = raw[23 * 2 + (k ^ 1)];
        fw[8] = '\0';
        cmn_err(CE_NOTE, "!sii3512: port %d: model \"%s\" firmware \"%s\" "
            "sata-caps=%04x", port, model, fw, SII_SWAB16(id[76]));
    }

    /* Save CHS geometry (words 1, 3, 6) and LBA total (60-61) */
    sc->ncyl[port]        = SII_SWAB16(id[1]);
    sc->nhead[port]       = SII_SWAB16(id[3]);
    sc->nsect[port]       = SII_SWAB16(id[6]);
    sc->total_sects[port] =
        ((uint32_t)SII_SWAB16(id[61]) << 16) | (uint32_t)SII_SWAB16(id[60]);

    /*
     * Word 83 bit 10: 48-bit addressing (bits 15:14 = 01 marks the word
     * valid).  The real capacity is then in words 100-103; words 60-61
     * stop at 128 GiB.
     */
    sc->lba48[port] = B_FALSE;
    sc->flush_cmd[port] = 0;
    if ((SII_SWAB16(id[83]) & 0xC000) == 0x4000) {      /* word valid */
        if (SII_SWAB16(id[83]) & 0x2000)
            sc->flush_cmd[port] = ATA_CMD_FLUSH_CACHE_EXT;
        else if (SII_SWAB16(id[83]) & 0x1000)
            sc->flush_cmd[port] = ATA_CMD_FLUSH_CACHE;
    }
    if ((SII_SWAB16(id[83]) & 0xC400) == 0x4400) {
        uint64_t n = 0;
        int      w;

        for (w = 103; w >= 100; w--)
            n = (n << 16) | SII_SWAB16(id[w]);
        if (n != 0) {
            sc->lba48[port] = B_TRUE;
            if (n > SII_MAX_DISK_SECTS) {
                cmn_err(CE_NOTE, "sii3512: port %d: disk has %llu "
                    "sectors, using the first %u", port,
                    (unsigned long long)n, SII_MAX_DISK_SECTS);
                n = SII_MAX_DISK_SECTS;
            }
            sc->total_sects[port] = (uint32_t)n;
        }
    }

    /*
     * Word 47 bits[7:0]: max sectors per WRITE/READ MULTIPLE command.
     * Typical values: 16 (8 KB) for modern SATA drives.
     */
    sc->multi_count[port] = (int)(SII_SWAB16(id[47]) & 0xFF);
    if (sc->multi_count[port] < 1)
        sc->multi_count[port] = 1;      /* fallback to single-sector */

    /*
     * Apply the volatile settings (SET MULTIPLE MODE, write cache
     * enable).  Shared with the recovery path -- see sii_setup_device.
     */
    sii_setup_device(sc);

    /* Ask the drive again: did it really take the write cache setting? */
    if (sii_wait_ready(sc, SII_READY_TIMEOUT)) {
        ATA_WR8(sc, ATA_COMMAND, ATA_CMD_IDENTIFY);
        sii_pause(sc);
        if (sii_wait_drq(sc, SII_DRQ_TIMEOUT)) {
            ATA_REP_RD16(sc, id, 256);
            sii_pause(sc);
            cmn_err(CE_NOTE, "!sii3512: port %d: drive reports write "
                "cache %s", port,
                (SII_SWAB16(id[85]) & 0x0020) ? "ON" : "OFF");
        }
    }

    cmn_err(CE_NOTE,
        "sii3512: SATA device port %d: "
        "%u cyls %u heads %u sects %u total (multi=%d%s)",
        port,
        sc->ncyl[port],
        sc->nhead[port],
        sc->nsect[port],
        sc->total_sects[port],
        sc->multi_count[port],
        sc->lba48[port] ? ", lba48" : "");

    sc->dev_present[port] = B_TRUE;
    return (B_TRUE);
}

/* ================================================================== */
/* Sun disk label (VTOC) at sector 0                                    */
/* ================================================================== */
/*
 * The partition table is persisted as a standard SPARC (_SUNOS_VTOC_8)
 * struct dk_label at LBA 0 -- the location OpenBoot and installboot(1M)
 * expect.  This avoids the earlier scheme's collision with the UFS boot
 * block (LBA 1-15) and makes the disk a normal, bootable Solaris disk.
 *
 * On disk the label is in native SPARC (big-endian) byte order.  Because
 * the data port now uses the no-swap handle and DMA reads use bcopy, the
 * in-memory struct is written and read back byte-for-byte.
 *
 * struct dk_label is exactly one sector (512 bytes); the 256 16-bit words
 * of a valid label XOR to zero (dkl_cksum makes it so).
 */

static uint16_t
sii_label_cksum(const struct dk_label *lp)
{
    const uint16_t *sp = (const uint16_t *)lp;
    uint16_t        sum = 0;
    size_t          i, n = sizeof (struct dk_label) / sizeof (uint16_t);

    for (i = 0; i < n; i++)
        sum ^= sp[i];
    return (sum);
}

static boolean_t
sii_label_valid(const struct dk_label *lp)
{
    return (lp->dkl_magic == DKL_MAGIC &&
            lp->dkl_vtoc.v_sanity == VTOC_SANE &&
            sii_label_cksum(lp) == 0);
}

/*
 * Populate sc->slice_start/slice_size for `port` from an on-disk label.
 * Each slice is validated against the disk size; the whole label is
 * rejected if any slice runs off the end of the disk (defends against a
 * corrupt label steering I/O to arbitrary LBAs).  Returns B_TRUE if the
 * label was accepted and the slice table updated.
 */
static boolean_t
sii_label_to_slices(sii3512_t *sc, int port, const struct dk_label *lp)
{
    uint32_t spc;
    int      s;

    if (!sii_label_valid(lp))
        return (B_FALSE);

    spc = (uint32_t)lp->dkl_nhead * (uint32_t)lp->dkl_nsect;
    if (spc == 0)
        return (B_FALSE);

    for (s = 0; s < SII_NSLICES; s++) {
        uint32_t start = (uint32_t)lp->dkl_map[s].dkl_cylno * spc;
        uint32_t size  = (uint32_t)lp->dkl_map[s].dkl_nblk;

        if (size != 0 &&
            (start > sc->total_sects[port] ||
             size  > sc->total_sects[port] - start)) {
            cmn_err(CE_WARN, "sii3512: port %d: slice %d out of range "
                    "(start %u size %u total %u) -- ignoring label",
                    port, s, start, size, sc->total_sects[port]);
            return (B_FALSE);
        }
        sc->slice_start[port][s] = start;
        sc->slice_size[port][s]  = size;
    }
    sc->vtoc_valid[port] = B_TRUE;
    return (B_TRUE);
}

/*
 * Build a native struct vtoc from an on-disk label (already validated).
 * p_start is derived in blocks from the per-slice starting cylinder.
 */
static void
sii_label_to_vtoc(const struct dk_label *lp, struct vtoc *vp)
{
    uint32_t spc = (uint32_t)lp->dkl_nhead * (uint32_t)lp->dkl_nsect;
    int      s;

    bzero(vp, sizeof (*vp));
    vp->v_sanity   = VTOC_SANE;
    vp->v_version  = V_VERSION;
    vp->v_nparts   = NDKMAP;
    vp->v_sectorsz = SII_SECTOR_SIZE;
    bcopy(lp->dkl_vtoc.v_volume, vp->v_volume, LEN_DKL_VVOL);
    /* v_asciilabel is not part of the Solaris 9 dk_vtoc; leave it empty. */
    for (s = 0; s < NDKMAP; s++) {
        vp->v_part[s].p_tag   = lp->dkl_vtoc.v_part[s].p_tag;
        vp->v_part[s].p_flag  = lp->dkl_vtoc.v_part[s].p_flag;
        vp->v_part[s].p_start = (uint32_t)lp->dkl_map[s].dkl_cylno * spc;
        vp->v_part[s].p_size  = (int32_t)lp->dkl_map[s].dkl_nblk;
        vp->timestamp[s]      = lp->dkl_vtoc.v_timestamp[s];
    }
}

/*
 * Build an on-disk label from a native struct vtoc (from DKIOCSVTOC).
 * Geometry comes from the driver's fixed LBA-translation values so it
 * agrees with DKIOCGGEOM; partition starts (blocks) are converted to
 * starting cylinders.  Computes the checksum last.
 */
static void
sii_vtoc_to_label(sii3512_t *sc, int port, const struct vtoc *vp,
                  struct dk_label *lp)
{
    uint32_t spc   = SII_LBL_SPC;
    uint32_t ncyl  = sc->total_sects[port] / spc;   /* data cylinders   */
    uint32_t acyl  = 2;
    uint32_t pcyl  = ncyl + acyl;
    int      s;

    bzero(lp, sizeof (*lp));

    lp->dkl_vtoc.v_version = V_VERSION;
    lp->dkl_vtoc.v_sanity  = VTOC_SANE;
    lp->dkl_vtoc.v_nparts  = NDKMAP;
    bcopy(vp->v_volume, lp->dkl_vtoc.v_volume, LEN_DKL_VVOL);
    /* v_asciilabel is not part of the Solaris 9 dk_vtoc; skip it. */

    lp->dkl_pcyl   = pcyl;
    lp->dkl_ncyl   = ncyl;
    lp->dkl_acyl   = (uint16_t)acyl;
    lp->dkl_nhead  = SII_LBL_NHEAD;
    lp->dkl_nsect  = SII_LBL_NSECT;
    lp->dkl_rpm    = 7200;
    lp->dkl_intrlv = 1;

    for (s = 0; s < NDKMAP; s++) {
        lp->dkl_vtoc.v_part[s].p_tag  = vp->v_part[s].p_tag;
        lp->dkl_vtoc.v_part[s].p_flag = vp->v_part[s].p_flag;
        lp->dkl_vtoc.v_timestamp[s]   = vp->timestamp[s];
        lp->dkl_map[s].dkl_cylno =
            (int32_t)(vp->v_part[s].p_start / spc);
        lp->dkl_map[s].dkl_nblk  = (int32_t)vp->v_part[s].p_size;
    }

    lp->dkl_magic = DKL_MAGIC;
    lp->dkl_cksum = 0;
    lp->dkl_cksum = sii_label_cksum(lp);
}

/*
 * Synthesize a default in-memory vtoc for an unlabeled disk: slice 2
 * (backup) covers the whole disk so format(1M) can present and then
 * write a real label.
 */
static void
sii_default_vtoc(sii3512_t *sc, int port, struct vtoc *vp)
{
    uint32_t spc  = SII_LBL_SPC;
    uint32_t ncyl = sc->total_sects[port] / spc;    /* data cylinders   */

    bzero(vp, sizeof (*vp));
    vp->v_sanity   = VTOC_SANE;
    vp->v_version  = V_VERSION;
    vp->v_nparts   = NDKMAP;
    vp->v_sectorsz = SII_SECTOR_SIZE;
    vp->v_part[2].p_tag   = V_BACKUP;
    vp->v_part[2].p_flag  = V_UNMNT;
    vp->v_part[2].p_start = 0;
    vp->v_part[2].p_size  = (int32_t)(ncyl * spc);
}

static void
sii_probe_all(sii3512_t *sc)
{
    int            p;
    struct dk_label label;

    /* struct dk_label is exactly one sector. */
    /*CONSTCOND*/
    ASSERT(sizeof (struct dk_label) == SII_SECTOR_SIZE);

    for (p = 0; p < SII_NUM_PORTS; p++) {
        if (!sii_probe_one(sc, p))
            continue;

        /* Try to load an existing disk label from sector 0. */
        if (sii_read_sectors(sc, (caddr_t)&label, 0, 1) == 1 &&
            sii_label_to_slices(sc, p, &label))
            cmn_err(CE_NOTE, "!sii3512: disk label loaded for port %d", p);
    }
}

/* ================================================================== */
/* BAR mapping / unmapping                                             */
/* ================================================================== */

static int
sii_map_bars(dev_info_t *dip, sii3512_t *sc)
{
    int i, ret;

    /*
     * In the Solaris PCI reg property:
     *   rnumber 0 = PCI config space
     *   rnumber 1 = BAR0, rnumber 2 = BAR1, ..., rnumber 5 = BAR4
     */
    for (i = 0; i < 5; i++) {
        ret = ddi_regs_map_setup(dip, i + 1,
                                 &sc->bar_addr[i], 0, 0,
                                 &reg_acc_attr, &sc->bar_handle[i]);
        if (ret != DDI_SUCCESS) {
            cmn_err(CE_WARN, "sii3512: failed to map BAR%d: %d", i, ret);
            /* Unmap what we already mapped                           */
            for (i--; i >= 0; i--)
                ddi_regs_map_free(&sc->bar_handle[i]);
            return (DDI_FAILURE);
        }
    }

    /*
     * Map the two command-block BARs (BAR0 = port 0, BAR2 = port 1) a
     * second time with the no-swap attribute for the 16-bit data port.
     */
    for (i = 0; i < 5; i += 2) {        /* indices 0 and 2 */
        ret = ddi_regs_map_setup(dip, i + 1,
                                 &sc->bar_ns_addr[i], 0, 0,
                                 &reg_ns_acc_attr, &sc->bar_ns_handle[i]);
        if (ret != DDI_SUCCESS) {
            cmn_err(CE_WARN,
                "sii3512: failed to map BAR%d (no-swap): %d", i, ret);
            sc->bar_ns_addr[i] = NULL;
            if (i == 2 && sc->bar_ns_addr[0] != NULL)
                ddi_regs_map_free(&sc->bar_ns_handle[0]);
            for (i = 0; i < 5; i++)
                ddi_regs_map_free(&sc->bar_handle[i]);
            return (DDI_FAILURE);
        }
    }
    return (DDI_SUCCESS);
}

static void
sii_unmap_bars(sii3512_t *sc)
{
    int i;
    for (i = 0; i < 5; i += 2)
        if (sc->bar_ns_addr[i] != NULL)
            ddi_regs_map_free(&sc->bar_ns_handle[i]);
    for (i = 0; i < 5; i++)
        if (sc->bar_addr[i] != NULL)
            ddi_regs_map_free(&sc->bar_handle[i]);
}

/* ================================================================== */
/* DMA buffer allocation / deallocation                                */
/* ================================================================== */

static int
sii_alloc_dma(dev_info_t *dip, sii3512_t *sc)
{
    size_t  real_size;
    int     ret;

    /* -- PRDT: 8 bytes, consistent DMA -- */
    ret = ddi_dma_alloc_handle(dip, &sii_prdt_dma_attr,
                               DDI_DMA_SLEEP, NULL,
                               &sc->prdt_dma_handle);
    if (ret != DDI_SUCCESS) {
        cmn_err(CE_WARN, "sii3512: ddi_dma_alloc_handle (PRDT) failed");
        return (DDI_FAILURE);
    }

    ret = ddi_dma_mem_alloc(sc->prdt_dma_handle,
                            SII_PRDT_ENTRIES * sizeof (sii_prdt_t),
                            &prdt_acc_attr, DDI_DMA_CONSISTENT,
                            DDI_DMA_SLEEP, NULL,
                            (caddr_t *)&sc->prdt_virt, &real_size,
                            &sc->prdt_acc_handle);
    if (ret != DDI_SUCCESS) {
        cmn_err(CE_WARN, "sii3512: ddi_dma_mem_alloc (PRDT) failed");
        ddi_dma_free_handle(&sc->prdt_dma_handle);
        return (DDI_FAILURE);
    }

    ret = ddi_dma_addr_bind_handle(sc->prdt_dma_handle, NULL,
                                   (caddr_t)sc->prdt_virt,
                                   SII_PRDT_ENTRIES * sizeof (sii_prdt_t),
                                   DDI_DMA_RDWR | DDI_DMA_CONSISTENT,
                                   DDI_DMA_SLEEP, NULL,
                                   &sc->prdt_cookie, &sc->prdt_ncookies);
    if (ret != DDI_DMA_MAPPED) {
        cmn_err(CE_WARN, "sii3512: ddi_dma_addr_bind_handle (PRDT) failed");
        ddi_dma_mem_free(&sc->prdt_acc_handle);
        ddi_dma_free_handle(&sc->prdt_dma_handle);
        return (DDI_FAILURE);
    }
    sc->prdt_phys = (uint32_t)sc->prdt_cookie.dmac_address;

    /* -- Bounce buffer: SII_DMA_BUF_SIZE bytes, consistent DMA -- */
    ret = ddi_dma_alloc_handle(dip, &sii_buf_dma_attr,
                               DDI_DMA_SLEEP, NULL,
                               &sc->buf_dma_handle);
    if (ret != DDI_SUCCESS) {
        cmn_err(CE_WARN, "sii3512: ddi_dma_alloc_handle (buf) failed");
        goto fail_buf_handle;
    }

    /*
     * Use DDI_DMA_CONSISTENT, not DDI_DMA_STREAMING.  The Ultra 5/10
     * uses a Sabre PCI bridge (not a full Psycho) which has NO streaming
     * buffer.  DDI_DMA_STREAMING triggers streaming buffer page/context
     * invalidation code paths in the psycho nexus that are undefined on
     * the Sabre and may corrupt IOMMU state after sustained DMA writes.
     * CONSISTENT uses the simpler DMA Write Sync register path which
     * works correctly on the Sabre.
     */
    ret = ddi_dma_mem_alloc(sc->buf_dma_handle, SII_DMA_BUF_SIZE,
                            &buf_acc_attr, DDI_DMA_CONSISTENT,
                            DDI_DMA_SLEEP, NULL,
                            &sc->buf_virt, &real_size,
                            &sc->buf_acc_handle);
    if (ret != DDI_SUCCESS) {
        cmn_err(CE_WARN, "sii3512: ddi_dma_mem_alloc (buf) failed");
        ddi_dma_free_handle(&sc->buf_dma_handle);
        goto fail_buf_handle;
    }

    /* Bind with real_size (may be larger than requested) per DDI spec. */
    ret = ddi_dma_addr_bind_handle(sc->buf_dma_handle, NULL,
                                   sc->buf_virt, real_size,
                                   DDI_DMA_RDWR | DDI_DMA_CONSISTENT,
                                   DDI_DMA_SLEEP, NULL,
                                   &sc->buf_cookie, &sc->buf_ncookies);
    if (ret != DDI_DMA_MAPPED) {
        cmn_err(CE_WARN, "sii3512: ddi_dma_addr_bind_handle (buf) failed");
        ddi_dma_mem_free(&sc->buf_acc_handle);
        ddi_dma_free_handle(&sc->buf_dma_handle);
        goto fail_buf_handle;
    }
    sc->buf_phys = (uint32_t)sc->buf_cookie.dmac_address;

    return (DDI_SUCCESS);

fail_buf_handle:
    (void) ddi_dma_unbind_handle(sc->prdt_dma_handle);
    ddi_dma_mem_free(&sc->prdt_acc_handle);
    ddi_dma_free_handle(&sc->prdt_dma_handle);
    return (DDI_FAILURE);
}

static void
sii_free_dma(sii3512_t *sc)
{
    if (sc->buf_virt != NULL) {
        (void) ddi_dma_unbind_handle(sc->buf_dma_handle);
        ddi_dma_mem_free(&sc->buf_acc_handle);
        ddi_dma_free_handle(&sc->buf_dma_handle);
        sc->buf_virt = NULL;
    }
    if (sc->prdt_virt != NULL) {
        (void) ddi_dma_unbind_handle(sc->prdt_dma_handle);
        ddi_dma_mem_free(&sc->prdt_acc_handle);
        ddi_dma_free_handle(&sc->prdt_dma_handle);
        sc->prdt_virt = NULL;
    }
}

/* ================================================================== */
/* Controller initialisation                                           */
/* ================================================================== */

/*
 * Initialize the SiI3512 controller:
 *   1. Enable BA5 indirect access for SATA PHY registers
 *   2. Block IDE interrupts from the PCI bus (polled driver)
 *   3. For each port: apply SFISCfg errata fix, stop DMA, clear BM
 *      status, issue COMRESET
 *   4. Set nIEN in Device Control (polling, no interrupts)
 */
static void
sii_init_controller(sii3512_t *sc)
{
    int      p;
    uint32_t syscfg;

    /* Enable BA5 indirect access mode */
    sii_enable_ba5(sc);

    /*
     * Block both channels' interrupts from reaching the PCI bus
     * (datasheet-recommended for non-interrupt operation).  This
     * driver polls, has no handler, and the Ultra 5/10 shares its PCI
     * interrupt lines -- an unserviced SiI3512 interrupt would storm
     * the shared line.
     */
    syscfg = pci_config_get32(sc->pci_conf_handle, SII_CFG_SYSCFG);
    syscfg |= SII_SYSCFG_IDE0_INT_BLOCK | SII_SYSCFG_IDE1_INT_BLOCK;
    pci_config_put32(sc->pci_conf_handle, SII_CFG_SYSCFG, syscfg);

    for (p = 0; p < SII_NUM_PORTS; p++) {
        sc->current_port = p;

        /*
         * DMA-activate-FIS errata workaround.  MUST be in place before
         * the first DMA transfer (see sii_apply_fis_fix).  Log the
         * read-back value: 0x10401554 proves BA5 indirect WRITES work
         * (reads are proven by link detection, writes were not);
         * 0x10401555 means the write did not stick.
         */
        sii_apply_fis_fix(sc);
        cmn_err(CE_NOTE, "!sii3512: port %d: SFISCfg=0x%08x", p,
            sii_ba5_read(sc, (p == 0) ? SII_SFISCFG0 : SII_SFISCFG1));

        /*
         * Stop any in-flight DMA left over from a previous driver
         * instance and clear Bus Master status flags.
         */
        sii_stop_dma(sc);
        BM_WR8(sc, BM_STATUS, BM_STATUS_ERROR | BM_STATUS_INTR);

        /*
         * Issue COMRESET to bring the SATA link to a known state.
         * This replaces the ATA software reset (SRST) used in PATA
         * drivers -- SATA devices are reset via the PHY layer.
         */
        sii_comreset(sc);

        /*
         * Set nIEN (bit 1) in Device Control to disable interrupt
         * output.  This driver uses polling, not interrupts.
         */
        ATA_CTL_WR8(sc, ATA_DEV_CTRL, 0x02);   /* nIEN=1 */
    }
    sc->current_port = 0;
}

/* ================================================================== */
/* write cache flush, for shutdown and unload                          */
/* ================================================================== */

/*
 * Busy-wait for BSY and DRQ to clear.  reset(9E) runs while the system
 * is going down, where delay() cannot be relied on.
 */
static boolean_t
sii_spin_ready(sii3512_t *sc, int timeout_ms)
{
    int waited;

    for (waited = 0; waited < timeout_ms * 10; waited++) {
        if (!(ATA_RD8(sc, ATA_STATUS) & (ATA_STATUS_BSY | ATA_STATUS_DRQ)))
            return (B_TRUE);
        drv_usecwait(100);
    }
    return (B_FALSE);
}

/*
 * Make every drive write its cache to the media.  A power off loses
 * whatever is still only in the cache.
 *
 * Late in a shutdown cmn_err() output never reaches the console, so then
 * the result is reported through the PROM.
 */
static void
sii_flush_all(sii3512_t *sc, boolean_t going_down)
{
    int     port, tries;
    uint8_t status;

    /* A command still running after a second is not going to finish. */
    for (tries = 0; !mutex_tryenter(&sc->mutex); tries++) {
        if (tries == 100) {
            if (going_down)
                prom_printf("sii3512: busy, write cache not flushed\n");
            else
                cmn_err(CE_WARN,
                    "sii3512: controller busy, write cache not flushed");
            return;
        }
        drv_usecwait(10000);
    }

    for (port = 0; port < SII_NUM_PORTS; port++) {
        if (!sc->dev_present[port] || sc->flush_cmd[port] == 0)
            continue;

        sc->current_port = port;
        sii_select_device(sc);
        ATA_CTL_WR8(sc, ATA_DEV_CTRL, 0x02);    /* nIEN: no interrupt */
        status = 0;
        if (sii_spin_ready(sc, SII_FLUSH_TIMEOUT_MS)) {
            ATA_WR8(sc, ATA_COMMAND, sc->flush_cmd[port]);
            sii_pause(sc);
            if (sii_spin_ready(sc, SII_FLUSH_TIMEOUT_MS))
                status = ATA_RD8(sc, ATA_STATUS);
        }
        if ((status & (ATA_STATUS_DRDY | ATA_STATUS_ERR | 0x20)) ==
            ATA_STATUS_DRDY) {
            if (going_down)
                prom_printf("sii3512: port %d: write cache flushed\n",
                    port);
            else
                cmn_err(CE_CONT, "sii3512: port %d: write cache flushed\n",
                    port);
        } else {
            status = ATA_RD8(sc, ATA_STATUS);
            if (going_down)
                prom_printf("sii3512: port %d: cache flush FAILED "
                    "(status=0x%x)\n", port, status);
            else
                cmn_err(CE_WARN,
                    "sii3512: port %d: cache flush failed (status=0x%02x)",
                    port, status);
        }
    }

    mutex_exit(&sc->mutex);
}

/*
 * reset(9E): the system is halting, rebooting or powering off.  After a
 * panic the controller's state is unknown, so leave it alone: a warm
 * reboot does not drop the drive's cache.
 */
static int
sii3512_reset(dev_info_t *dip, ddi_reset_cmd_t cmd)
{
    sii3512_t *sc;

    sc = ddi_get_soft_state(sii3512_state, ddi_get_instance(dip));
    if (sc == NULL)
        return (DDI_FAILURE);
    if (!ddi_in_panic())
        sii_flush_all(sc, B_TRUE);
    return (DDI_SUCCESS);
}

/* ================================================================== */
/* attach / detach                                                      */
/* ================================================================== */

static int
sii3512_attach(dev_info_t *dip, ddi_attach_cmd_t cmd)
{
    int         instance;
    sii3512_t  *sc;
    int         ret;
    int         p;
    char        name[32];
    uint16_t    pci_cmd;

    if (cmd != DDI_ATTACH)
        return (DDI_FAILURE);

    instance = ddi_get_instance(dip);

    ret = ddi_soft_state_zalloc(sii3512_state, instance);
    if (ret != DDI_SUCCESS)
        return (DDI_FAILURE);

    sc = ddi_get_soft_state(sii3512_state, instance);
    sc->dip = dip;

    /* Enable PCI I/O space and bus mastering.                        */
    ret = pci_config_setup(dip, &sc->pci_conf_handle);
    if (ret != DDI_SUCCESS) {
        cmn_err(CE_WARN, "sii3512: pci_config_setup failed");
        goto fail_pci;
    }
    pci_cmd = pci_config_get16(sc->pci_conf_handle, PCI_CONF_COMM);
    pci_cmd |= PCI_COMM_IO | PCI_COMM_ME;
    pci_config_put16(sc->pci_conf_handle, PCI_CONF_COMM, pci_cmd);

    /* Map BARs 0-4.                                                  */
    ret = sii_map_bars(dip, sc);
    if (ret != DDI_SUCCESS)
        goto fail_bars;

    /* Allocate consistent DMA buffers.                               */
    ret = sii_alloc_dma(dip, sc);
    if (ret != DDI_SUCCESS)
        goto fail_dma;

    /* Initialise the mutex.                                          */
    mutex_init(&sc->mutex, NULL, MUTEX_DRIVER, NULL);
    sc->mutex_init = B_TRUE;

    /* Reset the controller and probe devices.                        */
    sii_init_controller(sc);
    sii_probe_all(sc);
    sii_intr_attach(dip, sc);

    /*
     * Create block and character minor nodes for each detected device.
     * 2 ports x 8 slices = up to 16 minor nodes.
     *
     * Solaris devfsadm's disk_link plugin computes the slice number as
     * (first_char_of_name - 'a'), so node names MUST start with the
     * slice letter ('a'..'h' = slices 0..7).
     */
    {
        static const char sletter[] = "abcdefgh";
        int s;

        for (p = 0; p < SII_NUM_PORTS; p++) {
            if (!sc->dev_present[p])
                continue;

            for (s = 0; s < SII_NSLICES; s++) {
                minor_t mino = (minor_t)SII_MINOR(instance, p, s);

                /* Block node: "a".."h" */
                name[0] = sletter[s];
                name[1] = '\0';
                if (ddi_create_minor_node(dip, name, S_IFBLK,
                        mino, DDI_NT_BLOCK, 0) != DDI_SUCCESS)
                    cmn_err(CE_WARN,
                        "sii3512: cannot create blk node %s", name);

                /* Character (raw) node: "a,raw".."h,raw" */
                (void) snprintf(name, sizeof (name),
                                "%c,raw", sletter[s]);
                if (ddi_create_minor_node(dip, name, S_IFCHR,
                        mino, DDI_NT_BLOCK, 0) != DDI_SUCCESS)
                    cmn_err(CE_WARN,
                        "sii3512: cannot create chr node %s", name);
            }
        }
    }

    ddi_report_dev(dip);
    cmn_err(CE_NOTE, "!sii3512: instance %d attached", instance);
    return (DDI_SUCCESS);

fail_dma:
    sii_unmap_bars(sc);
fail_bars:
    pci_config_teardown(&sc->pci_conf_handle);
fail_pci:
    ddi_soft_state_free(sii3512_state, instance);
    return (DDI_FAILURE);
}

static int
sii3512_detach(dev_info_t *dip, ddi_detach_cmd_t cmd)
{
    int        instance;
    sii3512_t *sc;

    if (cmd != DDI_DETACH)
        return (DDI_FAILURE);

    instance = ddi_get_instance(dip);
    sc = ddi_get_soft_state(sii3512_state, instance);
    if (sc == NULL)
        return (DDI_FAILURE);

    ddi_remove_minor_node(dip, NULL);
    sii_flush_all(sc, B_FALSE);
    if (sc->intr_added) {
        ddi_remove_intr(dip, 0, sc->iblock);
        cv_destroy(&sc->intr_cv);
        mutex_destroy(&sc->intr_mutex);
    }
    sii_free_dma(sc);
    sii_unmap_bars(sc);
    pci_config_teardown(&sc->pci_conf_handle);

    if (sc->mutex_init)
        mutex_destroy(&sc->mutex);

    ddi_soft_state_free(sii3512_state, instance);
    cmn_err(CE_NOTE, "!sii3512: instance %d detached", instance);
    return (DDI_SUCCESS);
}

/* ================================================================== */
/* ioctl -- disk geometry, label, and info for format(1M)              */
/* ================================================================== */

static int
sii3512_ioctl(dev_t dev, int cmd, intptr_t arg, int mode,
              cred_t *credp, int *rvalp)
{
    sii3512_t *sc;
    minor_t    mino = getminor(dev);
    int        inst = SII_MINOR_INST(mino);
    int        port = SII_MINOR_PORT(mino);

    sc = ddi_get_soft_state(sii3512_state, inst);
    if (sc == NULL || port >= SII_NUM_PORTS || !sc->dev_present[port])
        return (ENXIO);

    switch (cmd) {

    /* ---------------------------------------------------------------- */
    /* Controller / drive identification                                 */
    /* ---------------------------------------------------------------- */
    case DKIOCINFO: {
        struct dk_cinfo info;
        bzero(&info, sizeof (info));
        bcopy("sii3512", info.dki_cname, 7);
        info.dki_ctype       = DKC_DIRECT;
        info.dki_flags       = 0;
        info.dki_cnum        = 0;
        bcopy("sii3512", info.dki_dname, 7);
        info.dki_unit        = (uint_t)port;
        info.dki_slave       = 0;       /* SATA: no master/slave */
        info.dki_partition   = (ushort_t)SII_MINOR_SLICE(mino);
        info.dki_maxtransfer = (ushort_t)(SII_MAX_XFER / SII_SECTOR_SIZE);
        if (ddi_copyout(&info, (void *)arg, sizeof (info), mode) != 0)
            return (EFAULT);
        return (0);
    }

    /* ---------------------------------------------------------------- */
    /* Geometry                                                          */
    /* ---------------------------------------------------------------- */
    case DKIOCGGEOM:
    case DKIOCG_VIRTGEOM: {
        /*
         * Return LBA-translated geometry so format(1M) sees the full
         * disk capacity.  Standard 255 heads / 63 sectors is the
         * BIOS-compatible translation geometry used for LBA28 drives.
         */
        struct dk_geom geom;
        uint32_t total  = sc->total_sects[port];
        uint16_t ncyl   = (uint16_t)(total / SII_LBL_SPC);  /* data cyls */
        uint16_t acyl   = 2;
        uint16_t pcyl   = (uint16_t)(ncyl + acyl);
        bzero(&geom, sizeof (geom));
        geom.dkg_ncyl  = ncyl;          /* data cylinders            */
        geom.dkg_pcyl  = pcyl;          /* physical = data + alt     */
        geom.dkg_acyl  = acyl;
        geom.dkg_nhead = SII_LBL_NHEAD;
        geom.dkg_nsect = SII_LBL_NSECT;
        geom.dkg_rpm   = 7200;
        if (ddi_copyout(&geom, (void *)arg, sizeof (geom), mode) != 0)
            return (EFAULT);
        return (0);
    }

    case DKIOCG_PHYGEOM: {
        /*
         * Return the raw CHS geometry reported by ATA IDENTIFY
         * (words 1, 3, 6) -- the physical device geometry.
         */
        struct dk_geom geom;
        bzero(&geom, sizeof (geom));
        geom.dkg_ncyl  = sc->ncyl[port];
        geom.dkg_pcyl  = sc->ncyl[port];
        geom.dkg_acyl  = 0;
        geom.dkg_nhead = sc->nhead[port];
        geom.dkg_nsect = sc->nsect[port];
        geom.dkg_rpm   = 7200;
        if (ddi_copyout(&geom, (void *)arg, sizeof (geom), mode) != 0)
            return (EFAULT);
        return (0);
    }

    case DKIOCSGEOM:
        /*
         * format(1M) may call this before writing a label.
         * We derive geometry from IDENTIFY data; accept and ignore.
         */
        return (0);

    /* ---------------------------------------------------------------- */
    /* Media info                                                        */
    /* ---------------------------------------------------------------- */
    case DKIOCGMEDIAINFO: {
        struct dk_minfo minfo;
        bzero(&minfo, sizeof (minfo));
        minfo.dki_media_type = DK_FIXED_DISK;
        minfo.dki_lbsize     = SII_SECTOR_SIZE;
        minfo.dki_capacity   = (diskaddr_t)sc->total_sects[port];
        if (ddi_copyout(&minfo, (void *)arg, sizeof (minfo), mode) != 0)
            return (EFAULT);
        return (0);
    }

    case DKIOCREMOVABLE: {
        int removable = 0;
        if (ddi_copyout(&removable, (void *)arg, sizeof (int), mode) != 0)
            return (EFAULT);
        return (0);
    }

    /* ---------------------------------------------------------------- */
    /* VTOC label -- persisted as a Sun dk_label at disk sector 0        */
    /*                                                                   */
    /* format(1M) runs as a 32-bit (ILP32) process on Solaris 9 SPARC. */
    /* struct vtoc32 is the correct wire format for copyin/copyout;      */
    /* struct vtoc (LP64) is used for native 64-bit callers.  We convert */
    /* between the caller's vtoc and the on-disk dk_label here.          */
    /* ---------------------------------------------------------------- */
    case DKIOCGVTOC: {
        struct dk_label label;
        struct vtoc     v;

        mutex_enter(&sc->mutex);
        sc->current_port = port;
        if (sii_read_sectors(sc, (caddr_t)&label, 0, 1) != 1) {
            mutex_exit(&sc->mutex);
            return (EIO);
        }
        mutex_exit(&sc->mutex);

        if (sii_label_valid(&label))
            sii_label_to_vtoc(&label, &v);
        else
            sii_default_vtoc(sc, port, &v);   /* unlabeled: whole-disk s2 */

        switch (ddi_model_convert_from(mode & FMODELS)) {
#if defined(_SYSCALL32)
        case DDI_MODEL_ILP32: {
            struct vtoc32 v32;
            vtoctovtoc32(v, v32);
            if (ddi_copyout(&v32, (void *)arg,
                            sizeof (struct vtoc32), mode) != 0)
                return (EFAULT);
            break;
        }
#endif
        default:
            if (ddi_copyout(&v, (void *)arg,
                            sizeof (struct vtoc), mode) != 0)
                return (EFAULT);
            break;
        }
        return (0);
    }

    case DKIOCSVTOC: {
        /*
         * Accept a struct vtoc from format(1M), build a Sun dk_label
         * from it, and persist it at disk sector 0.  After writing,
         * update the in-memory slice table so strategy() uses the
         * correct LBA offsets immediately.
         */
        struct dk_label label;
        struct vtoc     v;

        switch (ddi_model_convert_from(mode & FMODELS)) {
#if defined(_SYSCALL32)
        case DDI_MODEL_ILP32: {
            struct vtoc32 v32;
            if (ddi_copyin((void *)arg, &v32,
                           sizeof (struct vtoc32), mode) != 0)
                return (EFAULT);
            vtoc32tovtoc(v32, v);
            break;
        }
#endif
        default:
            if (ddi_copyin((void *)arg, &v,
                           sizeof (struct vtoc), mode) != 0)
                return (EFAULT);
            break;
        }

        sii_vtoc_to_label(sc, port, &v, &label);

        mutex_enter(&sc->mutex);
        sc->current_port = port;
        if (sii_write_sectors(sc, (caddr_t)&label, 0, 1) != 1) {
            mutex_exit(&sc->mutex);
            return (EIO);
        }
        (void) sii_label_to_slices(sc, port, &label);
        mutex_exit(&sc->mutex);
        return (0);
    }

    /* ---------------------------------------------------------------- */
    /* Raw sector I/O -- used by format(1M) to write the disk label     */
    /*                                                                   */
    /* format calls DIOCTL_RWCMD to write struct dk_label to sector 0.  */
    /* blkaddr is an absolute sector on the raw disk (no fdisk offset   */
    /* on SPARC).                                                        */
    /* ---------------------------------------------------------------- */
    case DIOCTL_RWCMD: {
        int      rwcmd_op;
        uint32_t blkaddr;
        uint_t   buflen;
        caddr_t  ubufaddr;
        char    *tmpbuf;
        int      nsects, actual;
        int      status_val = 0;

        /* Copyin the command structure; handle 32/64-bit callers.    */
        switch (ddi_model_convert_from(mode & FMODELS)) {
#if defined(_SYSCALL32)
        case DDI_MODEL_ILP32: {
            struct dadkio_rwcmd32 rc32;
            if (ddi_copyin((void *)arg, &rc32,
                           sizeof (struct dadkio_rwcmd32), mode) != 0)
                return (EFAULT);
            rwcmd_op = rc32.cmd;
            blkaddr  = (uint32_t)rc32.blkaddr;
            buflen   = rc32.buflen;
            ubufaddr = (caddr_t)(uintptr_t)rc32.bufaddr;
            break;
        }
#endif
        default: {
            struct dadkio_rwcmd rc;
            if (ddi_copyin((void *)arg, &rc,
                           sizeof (struct dadkio_rwcmd), mode) != 0)
                return (EFAULT);
            rwcmd_op = rc.cmd;
            blkaddr  = (uint32_t)rc.blkaddr;
            buflen   = rc.buflen;
            ubufaddr = rc.bufaddr;
            break;
        }
        }

        if (buflen == 0 || (buflen % SII_SECTOR_SIZE) != 0)
            return (EINVAL);
        nsects = (int)(buflen / SII_SECTOR_SIZE);
        if (blkaddr >= sc->total_sects[port] ||
            (uint32_t)nsects > sc->total_sects[port] - blkaddr)
            return (EINVAL);
        tmpbuf = kmem_alloc(buflen, KM_SLEEP);

        mutex_enter(&sc->mutex);
        sc->current_port = port;

        switch (rwcmd_op) {
        case DADKIO_RWCMD_READ:
            actual = sii_read_sectors(sc, tmpbuf, blkaddr, nsects);
            if (actual == nsects) {
                if (ddi_copyout(tmpbuf, ubufaddr, buflen, mode) != 0)
                    status_val = EFAULT;
            } else {
                status_val = EIO;
            }
            break;
        case DADKIO_RWCMD_WRITE:
            if (ddi_copyin(ubufaddr, tmpbuf, buflen, mode) != 0) {
                status_val = EFAULT;
            } else {
                actual = sii_write_sectors(sc, tmpbuf, blkaddr, nsects);
                if (actual != nsects)
                    status_val = EIO;
            }
            break;
        default:
            status_val = EINVAL;
            break;
        }

        mutex_exit(&sc->mutex);
        kmem_free(tmpbuf, buflen);

        /*
         * Write the result status back into the user's struct.
         * format(1M) always checks cmd->status.status; we return 0.
         */
        switch (ddi_model_convert_from(mode & FMODELS)) {
#if defined(_SYSCALL32)
        case DDI_MODEL_ILP32: {
            struct dadkio_rwcmd32 *rp = (struct dadkio_rwcmd32 *)arg;
            (void) ddi_copyout(&status_val, &rp->status.status,
                               sizeof (int), mode);
            break;
        }
#endif
        default: {
            struct dadkio_rwcmd *rp = (struct dadkio_rwcmd *)arg;
            (void) ddi_copyout(&status_val, &rp->status.status,
                               sizeof (int), mode);
            break;
        }
        }
        return (0);
    }

    default:
        return (ENOTTY);
    }
}

/* ================================================================== */
/* open / close                                                         */
/* ================================================================== */

static int
sii3512_open(dev_t *devp, int flag, int otyp, cred_t *credp)
{
    sii3512_t *sc;
    minor_t    mino = getminor(*devp);
    int        inst = SII_MINOR_INST(mino);
    int        port = SII_MINOR_PORT(mino);

    sc = ddi_get_soft_state(sii3512_state, inst);
    if (sc == NULL)
        return (ENXIO);

    if (port >= SII_NUM_PORTS || !sc->dev_present[port])
        return (ENXIO);

    mutex_enter(&sc->mutex);
    sc->open_cnt[port]++;
    mutex_exit(&sc->mutex);

    return (0);
}

static int
sii3512_close(dev_t dev, int flag, int otyp, cred_t *credp)
{
    sii3512_t *sc;
    minor_t    mino = getminor(dev);
    int        inst = SII_MINOR_INST(mino);
    int        port = SII_MINOR_PORT(mino);

    sc = ddi_get_soft_state(sii3512_state, inst);
    if (sc == NULL)
        return (ENXIO);

    mutex_enter(&sc->mutex);
    if (port < SII_NUM_PORTS && sc->open_cnt[port] > 0)
        sc->open_cnt[port]--;
    mutex_exit(&sc->mutex);

    return (0);
}

/*
 * The first I/O to a port in a panic.  The panic may have interrupted a
 * transfer on either port, and its owner will never finish it (mutexes no
 * longer exclude anyone), so stop both engines, close their interrupt
 * gates and reset the port about to be used.  Nothing here may sleep.
 */
static boolean_t
sii_panic_prepare(sii3512_t *sc, int port)
{
    int p;

    if (!sc->panic_ready[port]) {
        for (p = 0; p < SII_NUM_PORTS; p++) {
            sc->current_port = p;
            sii_stop_dma(sc);
            BM_WR8(sc, BM_STATUS, BM_STATUS_ERROR | BM_STATUS_INTR);
            sii_intr_gate(sc, B_FALSE);
        }
        sc->current_port = port;
        if (!sii_reset_port(sc))
            return (B_FALSE);
        sc->panic_ready[port] = B_TRUE;
    }
    sc->current_port = port;
    return (B_TRUE);
}

/*
 * Where a slice is on the disk.  Without a VTOC every slice maps to the
 * whole disk -- only slice 2 is meaningful in that state.
 */
static void
sii_slice_range(sii3512_t *sc, int port, int slice, uint32_t *startp,
    uint32_t *limitp)
{
    uint32_t start, limit;

    if (sc->vtoc_valid[port]) {
        start = sc->slice_start[port][slice];
        limit = sc->slice_size[port][slice];
    } else {
        start = 0;
        limit = sc->total_sects[port];
    }
    /* A label must not take us past the physical end of the disk. */
    if (start >= sc->total_sects[port])
        limit = 0;
    else if (limit > sc->total_sects[port] - start)
        limit = sc->total_sects[port] - start;

    *startp = start;
    *limitp = limit;
}

/* ================================================================== */
/* strategy -- block I/O entry point                                    */
/* ================================================================== */

static int
sii3512_strategy(struct buf *bp)
{
    sii3512_t *sc;
    minor_t    mino  = getminor(bp->b_edev);
    int        inst  = SII_MINOR_INST(mino);
    int        port  = SII_MINOR_PORT(mino);
    int        slice = SII_MINOR_SLICE(mino);
    uint32_t   lba;
    int        nsects, actual;
    size_t     bytes;
    boolean_t  mapped = B_FALSE;
    uint32_t   start, limit;
    daddr_t    blkno;
    caddr_t    addr, bounce = NULL;

    sc = ddi_get_soft_state(sii3512_state, inst);
    if (sc == NULL) {
        bioerror(bp, ENXIO);
        biodone(bp);
        return (0);
    }

    if (port >= SII_NUM_PORTS || !sc->dev_present[port]) {
        bioerror(bp, ENXIO);
        biodone(bp);
        return (0);
    }

    bytes  = bp->b_bcount;
    nsects = (int)(bytes / SII_SECTOR_SIZE);

    if (nsects == 0 || (bytes % SII_SECTOR_SIZE) != 0) {
        bioerror(bp, EINVAL);
        biodone(bp);
        return (0);
    }

    sii_slice_range(sc, port, slice, &start, &limit);

    /*
     * A read starting exactly at the end of the slice is EOF.  Anything
     * else starting outside it is an error.  A transfer that crosses the
     * end is cut short there and the rest reported in b_resid.
     */
    blkno = (daddr_t)bp->b_blkno;
    if (blkno < 0 || blkno >= (daddr_t)limit) {
        if (blkno == (daddr_t)limit && (bp->b_flags & B_READ)) {
            bp->b_resid = bytes;
        } else {
            bioerror(bp, EINVAL);
        }
        biodone(bp);
        return (0);
    }
    if (nsects > (int)(limit - (uint32_t)blkno))
        nsects = (int)(limit - (uint32_t)blkno);
    lba = start + (uint32_t)blkno;

    /*
     * physio(9F) sets B_PHYS when the buffer references user-space
     * pages.  bp->b_un.b_addr is then a user VA that cannot be
     * accessed directly in kernel context -- bcopy() would trap.
     * bp_mapin(9F) creates a temporary kernel mapping and updates
     * b_un.b_addr to a valid kernel VA.  bp_mapout undoes it.
     *
     * The buffer may arrive already mapped (UFS logging does this, then
     * copies the log's deltas into it after the read).  That mapping
     * belongs to the caller: bp_mapin() would do nothing, and our
     * bp_mapout() would pull it out from under them and panic.
     */
    if ((bp->b_flags & (B_PHYS | B_PAGEIO)) &&
        !(bp->b_flags & B_REMAPPED)) {
        bp_mapin(bp);
        mapped = B_TRUE;
    } else if (bp->b_flags & B_REMAPPED) {
        sii_premapped++;
    }

    /*
     * The data port is moved with 16-bit accesses, which trap (and panic)
     * on an odd address.  Raw I/O can hand us one, so go through an
     * aligned buffer in that case.
     */
    addr = bp->b_un.b_addr;
    if (((uintptr_t)addr & 1) != 0) {
        bounce = kmem_alloc((size_t)nsects * SII_SECTOR_SIZE, KM_SLEEP);
        if (!(bp->b_flags & B_READ))
            bcopy(addr, bounce, (size_t)nsects * SII_SECTOR_SIZE);
    }

    mutex_enter(&sc->mutex);
    sc->current_port = port;
    if (ddi_in_panic())
        (void) sii_panic_prepare(sc, port);     /* for the sync */

    if (bp->b_flags & B_READ) {
        actual = sii_read_sectors(sc, bounce != NULL ? bounce : addr,
                                  lba, nsects);
    } else {
        actual = sii_write_sectors(sc, bounce != NULL ? bounce : addr,
                                   lba, nsects);
    }

    mutex_exit(&sc->mutex);

    if (bounce != NULL) {
        if (bp->b_flags & B_READ)
            bcopy(bounce, addr, (size_t)actual * SII_SECTOR_SIZE);
        kmem_free(bounce, (size_t)nsects * SII_SECTOR_SIZE);
    }

    if (mapped)
        bp_mapout(bp);

    bp->b_resid = bytes - (size_t)actual * SII_SECTOR_SIZE;
    if (actual < nsects)
        bioerror(bp, EIO);

    biodone(bp);
    return (0);
}

/* ================================================================== */
/* dump -- crash dump entry point                                       */
/* ================================================================== */

/*
 * dump(9E): write `nblk` blocks at `blkno` of the dump slice.  Called with
 * the system panicking, where it must poll and take no locks, and also
 * for a live dump (savecore -L), where it shares the controller.
 *
 * A request that is not wholly inside a labelled slice is refused: this
 * runs when the kernel is already broken.
 */
static int
sii3512_dump(dev_t dev, caddr_t addr, daddr_t blkno, int nblk)
{
    sii3512_t *sc;
    minor_t    mino  = getminor(dev);
    int        port  = SII_MINOR_PORT(mino);
    int        slice = SII_MINOR_SLICE(mino);
    boolean_t  panicking = ddi_in_panic() ? B_TRUE : B_FALSE;
    uint32_t   start, limit;
    int        actual;

    sc = ddi_get_soft_state(sii3512_state, SII_MINOR_INST(mino));
    if (sc == NULL || port >= SII_NUM_PORTS || !sc->dev_present[port] ||
        !sc->vtoc_valid[port])
        return (ENXIO);

    sii_slice_range(sc, port, slice, &start, &limit);
    if (blkno < 0 || nblk < 0 || blkno > (daddr_t)limit ||
        (daddr_t)nblk > (daddr_t)limit - blkno ||
        ((uintptr_t)addr & 1) != 0)
        return (EINVAL);
    if (nblk == 0)
        return (0);

    if (panicking) {
        if (!sii_panic_prepare(sc, port))
            return (EIO);
    } else {
        mutex_enter(&sc->mutex);
        sc->current_port = port;
    }

    actual = sii_write_sectors_pio(sc, addr, start + (uint32_t)blkno, nblk);

    if (!panicking)
        mutex_exit(&sc->mutex);

    return (actual == nblk ? 0 : EIO);
}

/* ================================================================== */
/* read / write -- character device (delegates to physio)              */
/* ================================================================== */

static int
sii3512_read(dev_t dev, struct uio *uiop, cred_t *credp)
{
    return (physio(sii3512_strategy, NULL, dev, B_READ, minphys, uiop));
}

static int
sii3512_write(dev_t dev, struct uio *uiop, cred_t *credp)
{
    return (physio(sii3512_strategy, NULL, dev, B_WRITE, minphys, uiop));
}
