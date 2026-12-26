"""What the layout trace says while the real requests run (offline, no driver, no kernel).

The requests of the graphics and the display module and every print helper are cut out of the C files
and compiled with stand-ins for the kernel. What a program sends is filled in by byte offset, as
NVIDIA's 580.178.04 headers lay it out (nvkms-kapi-private.h, nvkms-api.h, nvos.h).
"""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import unittest

ROOT = Path(os.environ.get("W4_ROOT", Path(__file__).resolve().parents[2])) / "kernel-open"
WORDS = {"q", "kind", "block_h_log2", "block_d_log2", "block_depth", "size", "imported", "layout", "block_linear", "compressible"}

KERNEL = r"""
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32; typedef uint64_t u64; typedef int32_t s32;
#define __user
#define S64_MAX INT64_MAX
#define U32_MAX UINT32_MAX
#define PAGE_SIZE 4096ul
#define READ_ONCE(v) (v)
#define kmalloc(size, gfp) malloc(size)
#define kzalloc(size, gfp) calloc(1, size)
#define kfree free
#define ERR_PTR(e) ((void *)(intptr_t)(e))
#define PTR_ERR(p) ((long)(intptr_t)(p))
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)

static char **words;
/* A number from the command line, "name=number". */
static u32 word(const char *name, u32 otherwise)
{
	size_t n = strlen(name);
	char **w;

	for (w = words; *w; w++)
		if (!strncmp(*w, name, n) && (*w)[n] == '=')
			return strtoul(*w + n + 1, NULL, 0);
	return otherwise;
}
static void put(u8 *at, u32 value) { memcpy(at, &value, sizeof(value)); }

static int locks;
#define pr_info(...) do { if (locks) printf("UNDER A LOCK "); printf(__VA_ARGS__); } while (0)
/* Like printk_ratelimited: each place that prints has a count of its own, 10 lines in 5 seconds. */
#define pr_info_ratelimited(...) do { static int used; if (used++ < 10) pr_info(__VA_ARGS__); } while (0)

struct mutex { int unused; };
struct list_head { struct list_head *next, *prev; };
struct page;
typedef struct { int v; } atomic_t;
typedef struct { int v; } wait_queue_head_t;
static void mutex_lock(struct mutex *m) { (void)m; locks++; }
static void mutex_unlock(struct mutex *m) { (void)m; locks--; }
static unsigned long copy_from_user(void *to, const void *from, unsigned long n)
{
	if (word("unreadable", 0))
		return n;
	memcpy(to, from, n);
	return 0;
}
static unsigned long copy_to_user(void *to, const void *from, unsigned long n) { memcpy(to, from, n); return 0; }
"""

GRAPHICS_NODE = r"""
struct drm_device { int unused; };
struct drm_file { int unused; };
struct drm_gem_object { const void *funcs; u64 size; };
struct nv_rs_kms_device { int unused; };
struct nv_rs_drm_device { struct nv_rs_kms_device *kms_dev; };
enum { NV_RS_GEM_NVKMS, NV_RS_GEM_DMABUF };
struct nv_rs_gem_object { struct drm_gem_object base; struct nv_rs_drm_device *nv_dev; int kind; struct nv_rs_kms_memory *kms_mem; bool nvkms_import, sleep_import; };
static bool nv_rs_sleep_get(void) { return true; }
struct nv_rs_drm_fb { bool has_modifier; struct nv_rs_gem_object *nv_gem; };
static struct nv_rs_kms_device card;
static struct nv_rs_drm_device node = { &card };
static struct nv_rs_kms_memory memory;
static const int nv_rs_gem_object_funcs;
static bool modeset = true;
#define to_nv_drm_dev(dev) (&node)
#define nv_rs_gem_attach_bar1_revoker(gem) ((void)0)
#define drm_dev_get(dev) ((void)0)
static bool drm_dev_enter(struct drm_device *dev, int *idx) { (void)dev; *idx = 0; return true; }
static void drm_dev_exit(int idx) { (void)idx; }
/* The driver's own notes about the memory, whatever the program says about its picture. */
static struct nv_rs_kms_memory *noted(void)
{
	memory.size = 8192;
	memory.block_linear = memory.compressible = word("note", 0);
	return word("refused", 0) ? NULL : &memory;
}
static struct nv_rs_kms_memory *import_memory_fd(struct nv_rs_kms_device *dev, u32 fd, u64 size, u8 vidmem)
{ (void)dev; (void)fd; (void)size; (void)vidmem; return noted(); }
static struct nv_rs_kms_memory *import_memory(struct nv_rs_kms_device *dev, u64 id, u64 size)
{ (void)dev; (void)id; (void)size; return noted(); }
static void free_memory(struct nv_rs_kms_device *dev, struct nv_rs_kms_memory *mem) { (void)dev; memset(mem, 0xee, sizeof(*mem)); }
static struct {
	struct nv_rs_kms_memory *(*import_memory_fd)(struct nv_rs_kms_device *, u32, u64, u8);
	struct nv_rs_kms_memory *(*import_memory)(struct nv_rs_kms_device *, u64, u64);
	void (*free_memory)(struct nv_rs_kms_device *, struct nv_rs_kms_memory *);
} nv_kms = { import_memory_fd, import_memory, free_memory };
static int nv_rs_drm_validate_gem_alloc_nvkms(u8 on, u16 pad0, u32 pad1, u64 size, u64 page, u64 *aligned)
{ (void)on; (void)pad0; (void)pad1; (void)page; *aligned = size; return 0; }
static struct nv_rs_gem_object *nv_rs_gem_create_nvkms(struct nv_rs_drm_device *dev, u64 size, u8 blocks, u8 compressible, u32 flags)
{
	struct nv_rs_gem_object *gem = calloc(1, sizeof(*gem));

	(void)dev; (void)flags;
	memory.size = size; memory.block_linear = blocks; memory.compressible = compressible;
	gem->kms_mem = &memory;
	return gem;
}
static int drm_gem_object_init(struct drm_device *dev, struct drm_gem_object *gem, u64 size) { (void)dev; gem->size = size; return 0; }
/* The program closes its new handle at once, from another thread: only the request's own reference is left. */
static int drm_gem_handle_create(struct drm_file *file, struct drm_gem_object *gem, u32 *handle)
{ (void)file; (void)gem; *handle = 1; return word("no_handle", 0) ? -ENOSPC : 0; }
static void drm_gem_object_put(struct drm_gem_object *gem)
{
	struct nv_rs_gem_object *obj = (struct nv_rs_gem_object *)gem;
	if (obj->sleep_import != obj->nvkms_import)
		exit(2);
	free_memory(&card, obj->kms_mem);
	memset(gem, 0xee, sizeof(struct nv_rs_gem_object));
}
"""

DISPLAY_NODE = r"""
struct dma_buf { u64 size; };
struct inode { int character_device, major; };
struct file { struct inode inode; };
struct nv_rs_kms_ioctl_params { u32 cmd, size; u64 address; };
struct nv_rs_kms_surface_backing { struct dma_buf *dmabuf; struct file *rm_filp; };
struct nv_rs_kms_device_slot { bool in_use; u32 handle, rm_device_id; };
struct nv_rs_modeset_file { struct mutex lock; struct nv_rs_kms_device_slot slot; };
static struct mutex nv_rs_modeset_owner_lock;
static struct dma_buf shared = { 33554432 };
static struct file rm_file = { { 1, 195 } };
#define file_inode(f) (&(f)->inode)
#undef S_ISCHR
#define S_ISCHR(mode) (mode)
#define i_mode character_device
#define imajor(inode) ((inode)->major)
#define dma_buf_put(buf) ((void)(buf))
#define fput(file) ((void)(file))
#define nv_rs_modeset_drain_reaped_backings_locked() ((void)0)
static struct dma_buf *dma_buf_get(int fd) { (void)fd; return word("rm_fd", 0) ? ERR_PTR(-EINVAL) : &shared; }
static struct file *fget(int fd) { (void)fd; return &rm_file; }
static struct nv_rs_kms_device_slot *nv_rs_modeset_find_device_locked(struct nv_rs_modeset_file *f, u32 handle)
{ return f->slot.handle == handle ? &f->slot : NULL; }
/* Any layout but 0 and 1 is refused, as in src/nvidia/src/nvkms/mod.rs. */
static int nv_rs_nvkms_surface_register(u64 file, u32 dev, u32 rm_dev, u8 use_fd, s32 fd, u64 offset, u32 pitch, u64 size,
					u32 width, u32 height, u32 layout, u32 format, u64 backing, u32 *surface)
{
	(void)file; (void)dev; (void)rm_dev; (void)use_fd; (void)fd; (void)offset; (void)pitch; (void)size;
	(void)width; (void)height; (void)format; (void)backing;
	*surface = 3;
	return layout > 1 || word("refused", 0) ? -EINVAL : 0;
}
#define nv_rs_nvkms_surface_unregister(file, dev, surface, skip) ((void)0)
"""

PROGRAM = r"""
/* Leaves zeros on the stack. Whoever takes them for the bytes of an import reads a picture in blocks. */
static void used_stack(void)
{
	volatile u8 left[4096];
	size_t i;

	for (i = 0; i < sizeof(left); i++)
		left[i] = 0;
}

static int import_on_used_stack(struct drm_device *dev, void *data, struct drm_file *file)
{
	volatile u8 room[64] = { 0 };        /* so that the request's own variables lie among those zeros */

	return nv_rs_ioctl_gem_import_nvkms_memory(dev, data, file) + room[0];
}

static int import(void)
{
	struct drm_nvidia_gem_import_nvkms_memory_params p = { .mem_size = 8192 };
	struct drm_device dev = { 0 };
	struct drm_file file = { 0 };
	u8 sent[28] = { 42 };                    /* NvKmsKapiPrivImportMemoryParams: memFd */

	put(sent + 4, word("layout", 0));        /* 0 = blocks, 1 = pitch */
	put(sent + 8, 3);                        /* log2GobsPerBlock.x, .y, .z */
	put(sent + 12, word("y", 4));
	put(sent + 16, word("z", 1));
	put(sent + 20, 120);                     /* pitchInBlocks */
	sent[24] = 1;                            /* genericMemory */
	p.nvkms_params_size = word("bytes", sizeof(sent));
	p.nvkms_params_ptr = p.nvkms_params_size ? (uintptr_t)sent : 0;
	used_stack();
	return import_on_used_stack(&dev, &p, &file);
}

static int alloc(void)
{
	struct drm_nvidia_gem_alloc_nvkms_memory_params p = { .memory_size = 8192, .block_linear = word("blocks", 1), .compressible = 1 };
	struct drm_device dev = { 0 };
	struct drm_file file = { 0 };

	return nv_rs_ioctl_gem_alloc_nvkms_memory(&dev, &p, &file);
}

static int registration(void)
{
	struct nv_rs_modeset_file file = { .slot = { true, 7, 0 } };
	u8 sent[NV_RS_KMS_REGISTER_SURFACE_SIZE] = { 7 };   /* NvKmsRegisterSurfaceRequest: deviceHandle */
	struct nv_rs_kms_ioctl_params p = { .size = sizeof(sent), .address = (uintptr_t)sent };

	sent[4] = 1;                             /* useFd */
	put(sent + 16, 5);                       /* planes[0].u.fd */
	put(sent + 32, 120);                     /* planes[0].pitch */
	put(sent + 40, 33554432);                /* planes[0].rmObjectSizeInBytes */
	put(sent + 112, 1920);
	put(sent + 116, 1080);
	put(sent + 120, word("layout", 0));
	put(sent + 124, 1);                      /* format */
	put(sent + 132, 2);                      /* isoType */
	put(sent + 136, word("y", 4));           /* log2GobsPerBlockY */
	return nv_rs_modeset_register_surface(&file, &p);
}

/* One letter is one memory request: p = a picture in blocks, o = an ordinary buffer. */
static int row(const char *letters, bool by_class)
{
	for (; *letters; letters++) {
		u32 attr = *letters == 'p' ? 2 << 16 : 0, size = *letters == 'p' ? 33554432 : 65536;
		u8 top[184] = { 0 }, params[128] = { 0 };

		if (by_class) {                      /* RM_ALLOC of NV01_MEMORY_LOCAL_USER */
			put(top + 12, 0x40);
			put(params + 24, attr);
			put(params + 32, 6);
			put(params + 64, size);
			nv_rs_trace_layout_rm(0x2b, top, 48, params, sizeof(params), NULL, 0);
		} else {                             /* NVOS32_FUNCTION_ALLOC_SIZE */
			put(top + 8, 2);
			put(top + 0x38, attr);
			put(top + 0x3c, 6);
			put(top + 0x58, size);
			nv_rs_trace_layout_rm(0x4a, top, sizeof(top), NULL, 0, NULL, 0);
		}
	}
	return 0;
}

int main(int argc, char **argv)
{
	const char *what = argv[1];

	(void)argc;
	words = argv + 2;
	trace_surface_layout = word("on", 1);
	if (!strcmp(what, "import"))
		printf("rc=%d\n", import());
	else if (!strcmp(what, "alloc"))
		printf("rc=%d\n", alloc());
	else if (!strcmp(what, "register"))
		printf("rc=%d\n", registration());
	else if (!strcmp(what, "register_line"))
		nv_rs_trace_layout_register(word("layout", 0), word("y", 4), 8192);
	else
		row(argv[2], !strcmp(what, "class"));
	return 0;
}
"""


def cut(source, start):
    """One function or struct with its real lines: from its first words to the brace in the first column."""
    m = re.search("^" + re.escape(start) + r"[^;{]*\{.*?^\}[^\n]*", source, re.M | re.S)
    assert m, start
    return m[0]


def helpers(source):
    """Every helper of the trace in one file, whatever it is called."""
    return re.findall(r"^(?:static )?\w+ nv_rs_(?:surface_layout_enabled|layout_u32|trace_layout_\w+)\([^;{]*\{.*?^\}", source, re.M | re.S)


def program():
    core, drm, kms, abi = ((ROOT / f).read_text(encoding="utf-8") for f in (
        "nvidia/rmapi_node.c", "nvidia-drm/nvidia_rs_drm.c", "nvidia-modeset/nvidia_rs_modeset.c", "nvidia-modeset/nv_rs_kms_abi.h"))
    return "\n".join([
        KERNEL, "static bool trace_surface_layout;", *helpers(core),
        cut(abi, "struct nv_rs_kms_memory "), GRAPHICS_NODE,
        cut(drm, "struct drm_nvidia_gem_alloc_nvkms_memory_params "), cut(drm, "struct drm_nvidia_gem_import_nvkms_memory_params "),
        *helpers(drm), cut(drm, "static int nv_rs_ioctl_gem_alloc_nvkms_memory("), cut(drm, "static int nv_rs_ioctl_gem_import_nvkms_memory("),
        DISPLAY_NODE, *re.findall(r"^#define NV_RS_KMS_REGISTER_SURFACE_\w+ .*$", kms, re.M),
        *helpers(kms), cut(kms, "static long nv_rs_modeset_register_surface("), PROGRAM])


class LayoutTraceRequests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.exe = Path(folder.name) / "requests"
        subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function", "-x", "c", "-", "-o", cls.exe],
                       input=program(), text=True, check=True, timeout=60)

    def lines(self, *what, **numbers):
        """Every line that the trace printed for one request, as word and value."""
        r = subprocess.run([self.exe, *what, *("%s=%d" % n for n in numbers.items())], capture_output=True, text=True, timeout=20)
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        said = [line for line in r.stdout.splitlines() if not line.startswith("rc=")]
        for line in said:
            self.assertTrue(line.startswith("nvidia_rs: surface q="), line)
        said = [dict(w.split("=", 1) for w in line.split()[2:]) for line in said]
        for line in said:
            self.assertLessEqual(set(line), WORDS)
        return said

    def line(self, *what, **numbers):
        said = self.lines(*what, **numbers)
        self.assertEqual(len(said), 1)
        return said[0]

    def test_import_says_the_block_size_that_was_sent(self):
        for y, z in ((4, 1), (0, 0), (5, 5)):
            line = self.line("import", y=y, z=z)
            self.assertEqual((line["block_h_log2"], line.get("block_d_log2")), (str(y), str(z)))
            self.assertEqual((line["q"], line["size"], line["imported"]), ("GEM_IMPORT", "8192", "1"))
        # Pitch, no layout at all, no block size that exists, sent in another form, not sent: unknown.
        for numbers in (dict(layout=1), dict(layout=2), dict(y=6, z=6), dict(y=305419896, z=305419896), dict(bytes=8), dict(bytes=0)):
            line = self.line("import", **numbers)
            self.assertEqual((line["block_h_log2"], line["block_d_log2"]), ("-1", "-1"), numbers)
        for numbers in (dict(on=0), dict(refused=1), dict(no_handle=1), dict(unreadable=1)):
            self.assertEqual(self.lines("import", **numbers), [], numbers)
        # An allocation sends no block size, and it is no import.
        line = self.line("alloc")
        self.assertEqual((line["q"], line["block_h_log2"], line["block_depth"], line["imported"]), ("GEM_ALLOC", "-1", "-1", "0"))
        self.assertEqual(self.lines("alloc", on=0) + self.lines("alloc", no_handle=1), [])

    def test_import_says_the_layout_that_was_sent(self):
        # note: what the driver keeps about the memory. It says 1 for every uncompressed buffer in one piece and 0 for one in pieces.
        for note in (0, 1):
            for layout, blocks in ((0, "1"), (1, "0"), (2, "-1")):
                line = self.line("import", layout=layout, note=note)
                self.assertEqual((line["block_linear"], line["compressible"]), (blocks, "-1"), (layout, note))
            line = self.line("import", bytes=8, note=note)
            self.assertEqual((line["block_linear"], line["compressible"]), ("-1", "-1"), note)
        # An allocation says what was asked for.
        self.assertEqual([self.line("alloc", blocks=b)["block_linear"] for b in (0, 1)], ["0", "1"])

    def test_registration_says_blocks_like_the_other_lines(self):
        # At the allocation layout=2 is blocks (NVOS32_ATTR_FORMAT), at the registration 0 is (NvKmsSurfaceMemoryLayout).
        self.assertEqual([line["layout"] for line in self.lines("heap", "po")], ["2", "0"])
        for layout, blocks, height in ((0, "1", "4"), (1, "0", "-1")):
            line = self.line("register", layout=layout)
            self.assertNotIn("layout", line)
            self.assertEqual((line["block_linear"], line["block_h_log2"], line["size"]), (blocks, height, "33554432"))
        self.assertEqual(self.line("register_line", layout=7)["block_linear"], "-1")
        self.assertEqual(self.lines("register", on=0) + self.lines("register", refused=1) + self.lines("register", layout=7), [])

    def test_registration_claims_no_import(self):
        # Every registration comes with a file descriptor, the one of a program's own buffer too.
        for rm_fd in (0, 1):
            self.assertEqual(self.line("register", rm_fd=rm_fd)["imported"], "-1", rm_fd)

    def test_ordinary_buffers_do_not_use_up_the_lines_of_pictures(self):
        # As many requests as one start of vkcube: 214, three of them pictures in blocks. Their places in the row are made up.
        start = "o" * 59 + "p" + "o" * 69 + "p" + "o" * 69 + "p" + "o" * 14
        for how in ("heap", "class"):
            said = self.lines(how, start)
            self.assertEqual([line["size"] for line in said if line["layout"] == "2"], ["33554432"] * 3, how)
            self.assertEqual(len(said), 13, how)
            # The pictures have a limit too, and they do not use up the lines of the others.
            said = [line["layout"] for line in self.lines(how, "p" * 50 + "o" * 50)]
            self.assertEqual((said.count("2"), said.count("0")), (10, 10), how)


if __name__ == "__main__":
    unittest.main()
