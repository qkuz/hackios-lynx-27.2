/*
 * /dev/usb_blk0 and /dev/rusb_blk0: PC-backed block device over CDC-ACM SLIP (boot-arg usb_blk=1,
 * usually paired with var_hfs=usb_blk0 and usb_net=1).
 *
 * Block I/O requests and replies ride alongside Ethernet frames on the CDC-ACM serial link as SLIP
 * frames starting with the 4-byte magic "HBLK", handled on the PC side by tools/usb_net_win.py.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <sys/uio.h>

#define USB_BLK_SECTOR          512u
#define USB_BLK_MAX_XFER        16384u

#define HBLK_OP_INFO            1u
#define HBLK_OP_READ            2u
#define HBLK_OP_WRITE           3u
#define HBLK_OP_FLUSH           4u
#define HBLK_RESP_FLAG          0x80u

struct hblk_hdr {
	uint8_t  magic[4];      /* "HBLK" */
	uint8_t  op;
	uint8_t  status;
	uint16_t flags;
	uint32_t seq;
	uint32_t len;
	uint64_t offset;
} __attribute__((packed));

extern bool lynx_serial_tx_slip(const void *hdr, uint32_t hdr_len, const void *data, uint32_t data_len);

static LCK_GRP_DECLARE(blk_lck_grp, "lynx usb blk");
static LCK_MTX_DECLARE(blk_io_lock, &blk_lck_grp);
static LCK_MTX_DECLARE(blk_state_lock, &blk_lck_grp);

static bool blk_enabled;
static bool blk_ready;
static bool blk_probed;
static bool usb_dtr_up;
static uint64_t disk_sectors;
static int blk_bmajor = -1, blk_cmajor = -1;

/* Leaf-locked RPC response state (lock order: blk_io_lock -> serial_lock -> blk_state_lock). */
static uint32_t seq_gen;
static uint32_t pending_seq;
static uint8_t pending_op;
static uint32_t pending_len;
static bool resp_done;
static uint8_t resp_status;
static uint32_t resp_len;
static uint64_t resp_offset;
static uint8_t resp_buf[USB_BLK_MAX_XFER];

void lynx_blk_dtr(int up);
void lynx_blk_rx_frame(const uint8_t *frame, uint32_t len);
void lynx_blk_init(void);

void
lynx_blk_dtr(int up)
{
	if (!blk_enabled) {
		return;
	}
	lck_mtx_lock(&blk_state_lock);
	usb_dtr_up = up != 0;
	if (!usb_dtr_up) {
		resp_done = false;
	}
	lck_mtx_unlock(&blk_state_lock);
	wakeup(&usb_dtr_up);
	wakeup(&resp_done);
}

void
lynx_blk_rx_frame(const uint8_t *frame, uint32_t len)
{
	struct hblk_hdr h;
	uint32_t pay_len;

	if (!blk_enabled || len < sizeof(h)) {
		return;
	}
	memcpy(&h, frame, sizeof(h));
	if (memcmp(h.magic, "HBLK", 4) != 0) {
		return;
	}
	pay_len = len - (uint32_t)sizeof(h);

	lck_mtx_lock(&blk_state_lock);
	if (!resp_done && h.seq == pending_seq && h.op == (uint8_t)(pending_op | HBLK_RESP_FLAG)) {
		resp_status = h.status;
		resp_offset = h.offset;
		resp_len = h.len;
		if (pending_op == HBLK_OP_READ && h.status == 0) {
			if (pay_len == h.len && pay_len <= pending_len && pay_len <= USB_BLK_MAX_XFER) {
				if (pay_len > 0) {
					memcpy(resp_buf, frame + sizeof(h), pay_len);
				}
			} else {
				resp_status = EIO;
			}
		}
		resp_done = true;
		wakeup(&resp_done);
	}
	lck_mtx_unlock(&blk_state_lock);
}

static int
blk_rpc_locked(uint8_t op, uint64_t offset, void *data, uint32_t len, uint64_t *out_val, int dtr_wait_s)
{
	for (int attempt = 0; attempt < 6; attempt++) {
		int waited = 0;
		bool sent = false;
		uint32_t seq;
		struct hblk_hdr req;

		lck_mtx_lock(&blk_state_lock);
		while (!usb_dtr_up && waited < dtr_wait_s) {
			struct timespec ts = { .tv_sec = 1, .tv_nsec = 0 };

			msleep(&usb_dtr_up, &blk_state_lock, PRIBIO, "usb_blk_dtr", &ts);
			waited++;
		}
		if (!usb_dtr_up) {
			lck_mtx_unlock(&blk_state_lock);
			return EIO;
		}
		seq = ++seq_gen;
		pending_seq = seq;
		pending_op = op;
		pending_len = (op == HBLK_OP_READ) ? len : 0;
		resp_done = false;
		resp_status = 0;
		resp_len = 0;
		resp_offset = 0;
		lck_mtx_unlock(&blk_state_lock);

		memcpy(req.magic, "HBLK", 4);
		req.op = op;
		req.status = 0;
		req.flags = 0;
		req.seq = seq;
		req.len = len;
		req.offset = offset;

		for (int tx_try = 0; tx_try < 100; tx_try++) {
			if (lynx_serial_tx_slip(&req, sizeof(req), op == HBLK_OP_WRITE ? data : NULL,
			    op == HBLK_OP_WRITE ? len : 0)) {
				sent = true;
				break;
			}
			delay_for_interval(1, NSEC_PER_MSEC);
		}
		if (!sent) {
			continue;
		}

		lck_mtx_lock(&blk_state_lock);
		if (!resp_done && usb_dtr_up) {
			struct timespec ts = { .tv_sec = 5, .tv_nsec = 0 };

			msleep(&resp_done, &blk_state_lock, PRIBIO, "usb_blk_io", &ts);
		}
		if (resp_done) {
			uint8_t st = resp_status;
			uint32_t rlen = resp_len;
			uint64_t off = resp_offset;

			if (op == HBLK_OP_READ && st == 0) {
				if (rlen == len && data != NULL) {
					memcpy(data, resp_buf, len);
				} else {
					st = EIO;
				}
			}
			lck_mtx_unlock(&blk_state_lock);
			if (out_val != NULL) {
				*out_val = off;
			}
			return st != 0 ? EIO : 0;
		}
		lck_mtx_unlock(&blk_state_lock);
		delay_for_interval(20, NSEC_PER_MSEC);
	}
	return EIO;
}

static int
blk_ensure_probed(void)
{
	int err = 0;
	uint64_t bytes = 0;

	lck_mtx_lock(&blk_io_lock);
	if (!blk_probed) {
		err = blk_rpc_locked(HBLK_OP_INFO, 0, NULL, 0, &bytes, 25);
		if (err == 0 && bytes >= USB_BLK_SECTOR) {
			disk_sectors = bytes / USB_BLK_SECTOR;
			blk_probed = true;
			printf("lynx usb_blk0: ready, %llu sectors of %u (%llu MiB)\n",
			    (unsigned long long)disk_sectors, USB_BLK_SECTOR,
			    (unsigned long long)(bytes / (1024 * 1024)));
		} else {
			printf("lynx usb_blk0: host block server did not answer (err=%d, bytes=%llu)\n",
			    err, (unsigned long long)bytes);
			if (err == 0) {
				err = ENXIO;
			}
		}
	}
	lck_mtx_unlock(&blk_io_lock);
	return err;
}

static int
usb_blk_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	if (!blk_ready) {
		return ENXIO;
	}
	return blk_ensure_probed();
}

static int
usb_blk_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static uint8_t phys_bounce[USB_BLK_MAX_XFER];

static u_int
usb_blk_minphys(struct buf *bp)
{
	if (buf_count(bp) > USB_BLK_MAX_XFER) {
		buf_setcount(bp, USB_BLK_MAX_XFER);
	}
	return buf_count(bp);
}

static void
usb_blk_strategy(buf_t bp)
{
	uint64_t offset, total_bytes;
	size_t len, done = 0;
	caddr_t mapped = NULL;
	uintptr_t ubase = 0;
	bool is_phys, is_read;
	int error = 0;

	if (!blk_ready || !blk_probed) {
		buf_seterror(bp, ENXIO);
		buf_biodone(bp);
		return;
	}
	total_bytes = disk_sectors * USB_BLK_SECTOR;
	offset = (uint64_t)buf_blkno(bp) * USB_BLK_SECTOR;
	len = buf_count(bp);
	if (offset >= total_bytes) {
		buf_seterror(bp, offset == total_bytes ? 0 : EINVAL);
		buf_setresid(bp, buf_count(bp));
		buf_biodone(bp);
		return;
	}
	if (offset + len > total_bytes) {
		len = (size_t)(total_bytes - offset);
	}
	is_read = (buf_flags(bp) & B_READ) != 0;
	is_phys = (buf_flags(bp) & B_PHYS) != 0 && buf_proc(bp) != NULL;
	if (is_phys) {
		ubase = (uintptr_t)buf_dataptr(bp);
	} else if ((error = buf_map(bp, &mapped)) != 0) {
		buf_seterror(bp, error);
		buf_biodone(bp);
		return;
	}
	lck_mtx_lock(&blk_io_lock);
	while (done < len && error == 0) {
		size_t chunk = len - done;

		if (chunk > USB_BLK_MAX_XFER) {
			chunk = USB_BLK_MAX_XFER;
		}
		if (!is_read && is_phys) {
			error = copyin(CAST_USER_ADDR_T(ubase + done), phys_bounce, chunk);
			if (error != 0) {
				break;
			}
		}
		error = blk_rpc_locked(is_read ? HBLK_OP_READ : HBLK_OP_WRITE,
		    offset + done, is_phys ? (void *)phys_bounce : (void *)((uint8_t *)mapped + done),
		    (uint32_t)chunk, NULL, 10);
		if (error == 0 && is_read && is_phys) {
			error = copyout(phys_bounce, CAST_USER_ADDR_T(ubase + done), chunk);
		}
		if (error == 0) {
			done += chunk;
		}
	}
	lck_mtx_unlock(&blk_io_lock);
	buf_setresid(bp, (uint32_t)(buf_count(bp) - (error ? 0 : done)));
	if (!is_phys) {
		buf_unmap(bp);
	}
	if (error) {
		buf_seterror(bp, error);
	}
	buf_biodone(bp);
}

static int
usb_blk_ioctl(__unused dev_t dev, u_long cmd, caddr_t data, __unused int fflag, __unused proc_t p)
{
	if (!blk_ready) {
		return ENXIO;
	}
	if (!blk_probed && cmd != DKIOCSETBLOCKSIZE) {
		int err = blk_ensure_probed();
		if (err != 0) {
			return err;
		}
	}
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = USB_BLK_SECTOR;
		return 0;
	case DKIOCSETBLOCKSIZE:
		return *(uint32_t *)data == USB_BLK_SECTOR ? 0 : EINVAL;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = disk_sectors;
		return 0;
	case DKIOCISWRITABLE:
		*(uint32_t *)data = 1;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
	case DKIOCGETMAXBLOCKCOUNTWRITE:
		*(uint64_t *)data = USB_BLK_MAX_XFER / USB_BLK_SECTOR;
		return 0;
	case DKIOCSYNCHRONIZE:
	case DKIOCSYNCHRONIZECACHE: {
		int err;

		lck_mtx_lock(&blk_io_lock);
		err = blk_rpc_locked(HBLK_OP_FLUSH, 0, NULL, 0, NULL, 10);
		lck_mtx_unlock(&blk_io_lock);
		return err;
	}
	default:
		return ENOTTY;
	}
}

static int
usb_blk_size(__unused dev_t dev)
{
	return blk_ready ? USB_BLK_SECTOR : -1;
}

static int
usb_blk_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	return physio(usb_blk_strategy, NULL, dev, B_READ, usb_blk_minphys, uio, USB_BLK_SECTOR);
}

static int
usb_blk_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	return physio(usb_blk_strategy, NULL, dev, B_WRITE, usb_blk_minphys, uio, USB_BLK_SECTOR);
}

static const struct bdevsw usb_blk_bdevsw = {
	.d_open     = usb_blk_open,
	.d_close    = usb_blk_close,
	.d_strategy = usb_blk_strategy,
	.d_ioctl    = usb_blk_ioctl,
	.d_dump     = eno_dump,
	.d_psize    = usb_blk_size,
	.d_type     = D_DISK,
};

static const struct cdevsw usb_blk_cdevsw = {
	.d_open       = usb_blk_open,
	.d_close      = usb_blk_close,
	.d_read       = usb_blk_read,
	.d_write      = usb_blk_write,
	.d_ioctl      = usb_blk_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

void
lynx_blk_init(void)
{
	uint32_t on = 0;

	if (!PE_parse_boot_argn("usb_blk", &on, sizeof(on)) || on == 0) {
		return;
	}
	blk_enabled = true;
	blk_bmajor = bdevsw_add(-1, &usb_blk_bdevsw);
	if (blk_bmajor < 0) {
		printf("lynx usb_blk: bdevsw_add failed\n");
		return;
	}
	blk_cmajor = cdevsw_add_with_bdev(-1, &usb_blk_cdevsw, blk_bmajor);
	if (blk_cmajor < 0) {
		printf("lynx usb_blk: cdevsw_add failed\n");
		return;
	}
	for (int i = 0; i < 10; i++) {
		if (devfs_make_node(makedev(blk_bmajor, 0), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0600, "usb_blk0") != NULL &&
		    devfs_make_node(makedev(blk_cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0600, "rusb_blk0") != NULL) {
			blk_ready = true;
			printf("lynx usb_blk: /dev/usb_blk0 ready (PC-backed over CDC-ACM)\n");
			return;
		}
		delay_for_interval(500, NSEC_PER_MSEC);
	}
	printf("lynx usb_blk: devfs_make_node failed\n");
}
