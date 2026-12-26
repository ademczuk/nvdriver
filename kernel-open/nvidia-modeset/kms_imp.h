/* SPDX-License-Identifier: MIT */
/* Private CA display feasibility wire image. Natural alignment, all holes zero.
 * Indices in raster/plane are hardware IDs. Buffers belong to one query batch. */
struct imp_raster {
	u8 id;
	u32 khz;
	u32 width, height, start_x, start_y, end_x, end_y, second_start, second_end;
	u32 master, master_pin, slave, slave_pin;
	u32 scale_x, scale_y;
	u8 taps, upscale, fetch, local_tone;
	u16 lead, trail;
	u8 lut, cursor, fixed, compressed;
	u16 bpp16;
	u32 slices, slice_width;
	u8 chroma, paired, osld, disable_wm;
};

struct imp_plane {
	u32 id, owner, formats, rotated, pixels, scale_x, scale_y;
	u8 taps, upscale, fetch, input, tone, layout;
};

struct imp_group { u8 count; };
struct imp_tile { u8 slot, slices; };

struct imp_wire {
	u32 subdevice;
	u8 heads, windows;
	struct imp_raster raster[8];
	struct imp_plane plane[32];
	u32 options, test_khz;
	u8 possible, osld[8];
	u32 vp, state, minimum, floor, hub, extra[8], wake[8], margin;
	u32 clock_khz, groups;
	struct imp_group group[8];
	struct imp_tile tile[8];
	char domain[8];
	u8 cached;
};

struct imp_batch {
	struct imp_wire wire;
	struct nv_rs_kms_mode_timings mode[NV_RS_KMS_MAX_HEADS];
	u32 active, changed;
};

static void imp_pack(struct imp_batch *b)
{
	struct imp_wire *q = &b->wire;
	u32 i;

	memset(q, 0, sizeof(*q));
	for (i = 0; i < NV_RS_KMS_MAX_HEADS; i++) {
		const struct nv_rs_kms_mode_timings *m = &b->mode[i];
		struct imp_raster *r;
		struct imp_plane *w;

		if (!(b->active & BIT(i)))
			continue;
		r = &q->raster[q->heads++];
		r->id = i;
		r->khz = m->pixel_clock_khz;
		r->width = m->htotal;
		r->height = m->vtotal;
		r->end_x = m->htotal - m->hsync_start - 1;
		r->end_y = m->vtotal - m->vsync_start - 1;
		r->start_x = r->end_x + m->hdisplay;
		r->start_y = r->end_y + m->vdisplay;
		r->master_pin = r->slave_pin = 16; /* no lock, unspecified pins */
		r->scale_x = r->scale_y = 1024;
		r->taps = 2;
		r->lead = r->end_y + 1;
		r->trail = m->vsync_start - m->vdisplay;
		if (r->lead < 2) {
			r->lead = 2;
			r->trail = 1;
		}
		r->lut = 2; /* 1025 entries, promoted to HW limit by RM */
		r->cursor = 8;
		if (!(b->changed & BIT(i)))
			r->fixed = BIT(i);

		w = &q->plane[q->windows++];
		/* CA7D primary channel and programmed usage bounds. Unity fetch
		 * includes fourteen filter pixels and eight guard pixels. */
		w->id = 2 * i;
		w->owner = i;
		w->formats = 0x0e; /* packed RGB, 2/4/8 bytes per pixel */
		w->pixels = m->hdisplay + 22;
		w->scale_x = w->scale_y = 1024;
		w->taps = 2;
		w->input = w->tone = 2;
	}
}

/* Tile owners index the compact request. Never trust returned input counts. */
static int imp_required(const struct imp_wire *q, u32 active, u32 target)
{
	u32 i, slot, seen = 0, count = 0, ids[NV_RS_KMS_MAX_HEADS];

	if (q->possible != 1 || !q->groups || q->groups > 8 ||
	    !q->group[0].count || q->group[0].count > 8)
		return -1;
	slot = 0;
	for (i = 0; i < NV_RS_KMS_MAX_HEADS; i++)
		if (active & BIT(i))
			ids[slot++] = i;
	for (i = 0; i < q->group[0].count; i++) {
		u32 owner = q->tile[i].slot;

		if (owner >= slot)
			return -1;
		seen |= BIT(ids[owner]);
		if (ids[owner] == target)
			count++;
	}
	return seen == active && count ? (int)count : -1;
}
