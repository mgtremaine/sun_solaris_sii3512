/*
 * writelabel.c -- Write a Solaris disk label (dk_label) to sector 0
 *
 * Constructs a valid dk_label with geometry, partition map, embedded
 * VTOC metadata, magic number, and checksum, then writes it to the
 * raw device's sector 0.
 *
 * This bypasses format(1M), which cannot discover the SiI3512 disk
 * because devfsadm names it c#d#s# (no target number) and format's
 * device scanner expects c#t#d#s# on SPARC.
 *
 * MUST be compiled as 32-bit (ILP32) so struct dk_label matches the
 * on-disk format.  On Solaris 9: cc -o writelabel writelabel.c
 *
 * Usage: writelabel /dev/rdsk/c2d2s2
 */

#include <sys/types.h>
#include <sys/dklabel.h>
#include <sys/vtoc.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/*
 * Disk geometry for 120 GB SATA SSD on SiI3512.
 * Standard LBA translation: 255 heads x 63 sectors = 16065 sectors/cyl.
 * Total: 234,436,545 sectors (from ATA IDENTIFY).
 * Cylinders: 234436545 / 16065 = 14593 data + 2 alternate = 14595 physical.
 */
#define NCYL    14593
#define ACYL    2
#define PCYL    (NCYL + ACYL)
#define NHEAD   255
#define NSECT   63
#define SPT     ((uint32_t)NHEAD * NSECT)   /* 16065 sectors per cyl */
#define RPM     7200

/*
 * Partition layout (matches relabel.sh):
 *   s1 = swap        1.0 GB   cyl 0-130      2,104,515 sectors
 *   s0 = /          20.0 GB   cyl 131-2742  41,961,780 sectors
 *   s2 = backup     whole disk               234,436,545 sectors
 *   s7 = /export/home         cyl 2743-14592 190,370,250 sectors
 */
#define S0_CYL  131
#define S0_NSEC 41961780
#define S1_CYL  0
#define S1_NSEC 2104515
#define S2_CYL  0
#define S2_NSEC 234436545
#define S7_CYL  2743
#define S7_NSEC 190370250

int
main(int argc, char **argv)
{
    struct dk_label label;
    unsigned short *sp, sum;
    int fd, i;

    if (argc != 2) {
        fprintf(stderr, "Usage: %s /dev/rdsk/c2d2s2\n", argv[0]);
        return (1);
    }

    /*
     * Verify struct dk_label is exactly 512 bytes.  If this fails,
     * the program was compiled with wrong flags (need ILP32).
     */
    if (sizeof (struct dk_label) != 512) {
        fprintf(stderr, "FATAL: sizeof(dk_label) = %lu, expected 512.\n",
                (unsigned long)sizeof (struct dk_label));
        fprintf(stderr, "Recompile as 32-bit: cc -o writelabel writelabel.c\n");
        return (1);
    }

    memset(&label, 0, sizeof (label));

    /* ---- ASCII label ------------------------------------------------- */

    (void) snprintf(label.dkl_asciilabel,
                    sizeof (label.dkl_asciilabel),
                    "SATA_SSD_120GB cyl %d alt %d hd %d sec %d",
                    NCYL, ACYL, NHEAD, NSECT);

    /* ---- Geometry ---------------------------------------------------- */

    label.dkl_rpm   = RPM;
    label.dkl_pcyl  = PCYL;
    label.dkl_ncyl  = NCYL;
    label.dkl_acyl  = ACYL;
    label.dkl_nhead = NHEAD;
    label.dkl_nsect = NSECT;
    label.dkl_apc   = 0;
    label.dkl_intrlv = 1;
    label.dkl_write_reinstruct = 0;
    label.dkl_read_reinstruct  = 0;

    /* ---- Partition map (dkl_map) ------------------------------------- */

    label.dkl_map[0].dkl_cylno = S0_CYL;
    label.dkl_map[0].dkl_nblk  = S0_NSEC;

    label.dkl_map[1].dkl_cylno = S1_CYL;
    label.dkl_map[1].dkl_nblk  = S1_NSEC;

    label.dkl_map[2].dkl_cylno = S2_CYL;
    label.dkl_map[2].dkl_nblk  = S2_NSEC;

    label.dkl_map[7].dkl_cylno = S7_CYL;
    label.dkl_map[7].dkl_nblk  = S7_NSEC;

    /* ---- Embedded VTOC ----------------------------------------------- */

    label.dkl_vtoc.v_sanity  = VTOC_SANE;
    label.dkl_vtoc.v_version = V_VERSION;
    label.dkl_vtoc.v_nparts  = V_NUMPAR;

    /* Tags */
    label.dkl_vtoc.v_part[0].p_tag  = V_ROOT;
    label.dkl_vtoc.v_part[1].p_tag  = V_SWAP;
    label.dkl_vtoc.v_part[2].p_tag  = V_BACKUP;
    label.dkl_vtoc.v_part[7].p_tag  = V_HOME;

    /* Flags */
    label.dkl_vtoc.v_part[0].p_flag = 0;
    label.dkl_vtoc.v_part[1].p_flag = V_UNMNT;
    label.dkl_vtoc.v_part[2].p_flag = V_UNMNT;
    label.dkl_vtoc.v_part[7].p_flag = 0;

    /* ---- Magic ------------------------------------------------------- */

    label.dkl_magic = DKL_MAGIC;    /* 0xDABE */

    /* ---- Checksum: XOR of all uint16 words must be zero -------------- */

    label.dkl_cksum = 0;
    sum = 0;
    sp = (unsigned short *)&label;
    for (i = 0; i < (int)(sizeof (label) / sizeof (unsigned short)); i++)
        sum ^= sp[i];
    label.dkl_cksum = sum;  /* makes total XOR = 0 */

    /* ---- Write to sector 0 ------------------------------------------- */

    fd = open(argv[1], O_RDWR | O_NDELAY);
    if (fd < 0) {
        perror("open");
        return (1);
    }

    if (lseek(fd, (off_t)0, SEEK_SET) != 0) {
        perror("lseek");
        close(fd);
        return (1);
    }

    if (write(fd, &label, 512) != 512) {
        perror("write label");
        close(fd);
        return (1);
    }

    (void) close(fd);

    printf("Disk label written to %s sector 0.\n", argv[1]);
    printf("  Geometry: %d cyl, %d alt, %d hd, %d sec\n",
           NCYL, ACYL, NHEAD, NSECT);
    printf("  Partitions: s0=%d@cyl%d s1=%d@cyl%d s2=%d s7=%d@cyl%d\n",
           S0_NSEC, S0_CYL, S1_NSEC, S1_CYL, S2_NSEC, S7_NSEC, S7_CYL);
    printf("Verify with: prtvtoc %s\n", argv[1]);
    return (0);
}
