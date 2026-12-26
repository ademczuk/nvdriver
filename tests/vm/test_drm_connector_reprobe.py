"""Exercise the DRM connector callbacks against independently changing KMS answers."""

from pathlib import Path
import subprocess
import tempfile
import unittest


SOURCE = Path(__file__).resolve().parents[2] / "kernel-open/nvidia-drm/nvidia_rs_drm.c"
MOCK = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
typedef unsigned int u32;
#define U32_MAX 0xffffffffU
#define NV_RS_KMS_CONN_UNKNOWN 0
#define NV_RS_KMS_CONN_HDMI 2
#define NV_RS_KMS_CONN_VGA 5
enum drm_connector_status { connector_status_connected, connector_status_disconnected };
struct nv_rs_kms_connector_info { u32 dpy_id, connected, sor_index, type, physical_index; };
struct nv_rs_drm_device { void *kms_dev; };
struct drm_connector { struct nv_rs_drm_device *dev; };
struct nv_rs_drm_connector { struct drm_connector base; struct nv_rs_kms_connector_info info; };
#define to_nv_conn(c) ((struct nv_rs_drm_connector *)(c))
#define to_nv_drm_dev(d) (d)
static struct nv_rs_kms_connector_info listed;
static u32 calls, asked;
static int query_error;
static int query(void *dev, u32 dpy_id, struct nv_rs_kms_connector_info *out) {
    assert(dev && out);
    calls++;
    asked = dpy_id;
    if (query_error)
        return query_error;
    *out = listed;
    return 0;
}
/* What one look does, in order: begin, the kernel's own work, end. */
static char order[8];
static u32 looked_at;
static int modes_found;
static void step(char what) {
    size_t n = strlen(order);

    assert(n + 1 < sizeof(order));
    order[n] = what;
}
static void begin(void *dev, u32 dpy_id) { assert(dev); looked_at = dpy_id; step('b'); }
static void end(void *dev) { assert(dev); step('e'); }
static int drm_helper_probe_single_connector_modes(struct drm_connector *c, u32 width, u32 height) {
    assert(c && width == 4096 && height == 2160);
    step('k');
    return modes_found;
}
static const struct {
    __typeof__(&query) query_connector;
    __typeof__(&begin) look_begin;
    __typeof__(&end) look_end;
    unsigned long long (*probe_modes)(void *, int, unsigned long long, void *);
} nv_kms = { query, begin, end, NULL };
#define NV_IMP_HPD 0
'''
CASES = r'''
int main(void) {
    struct nv_rs_drm_device dev = { .kms_dev = &dev };
    struct nv_rs_drm_connector conn = { .base.dev = &dev, .info = {8, 1, 0, 3} };
    assert(nv_rs_conn_detect(&conn.base, false) == connector_status_connected && calls == 0);
    query_error = -EIO; /* A failed query keeps the last state, connected... */
    assert(nv_rs_conn_detect(&conn.base, true) == connector_status_connected);
    assert(calls == 1 && asked == 8);
    query_error = -ENOENT; /* ...but a display the card no longer lists is gone. */
    assert(nv_rs_conn_detect(&conn.base, true) == connector_status_disconnected);
    assert(conn.info.sor_index == 0 && conn.info.type == 3);
    query_error = -EIO; /* ...or not connected. */
    assert(nv_rs_conn_detect(&conn.base, true) == connector_status_disconnected);
    query_error = 0;
    listed = (struct nv_rs_kms_connector_info){8, 1, 3, NV_RS_KMS_CONN_UNKNOWN, U32_MAX};
    assert(nv_rs_conn_detect(&conn.base, true) == connector_status_connected);
    assert(conn.info.sor_index == 3 && conn.info.type == 3);
    listed.connected = 0;
    assert(nv_rs_conn_detect(&conn.base, true) == connector_status_disconnected);
    assert(conn.info.type == 3);

    /* A new type is an answer even if it did not come with a usable index. */
    listed.connected = 1;
    listed.type = NV_RS_KMS_CONN_HDMI;
    assert(nv_rs_conn_detect(&conn.base, true) == connector_status_connected);
    assert(conn.info.type == NV_RS_KMS_CONN_HDMI);
    listed.type = NV_RS_KMS_CONN_VGA;
    listed.physical_index = 0;
    assert(nv_rs_conn_detect(&conn.base, true) == connector_status_connected);
    assert(conn.info.type == NV_RS_KMS_CONN_VGA);
    assert(calls == 7);

    /* Every look is closed again, also when no mode was found. */
    for (modes_found = 0; modes_found < 2; modes_found++) {
        memset(order, 0, sizeof(order));
        assert(nv_rs_conn_fill_modes(&conn.base, 4096, 2160) == modes_found);
        assert(!strcmp(order, "bke") && looked_at == 8);
    }
    dev.kms_dev = NULL;
    memset(order, 0, sizeof(order));
    assert(nv_rs_conn_fill_modes(&conn.base, 4096, 2160) == 2 && !strcmp(order, "k"));
}
'''


class ConnectorReprobeTests(unittest.TestCase):
    def test_detect_reflects_completed_answers(self):
        source = SOURCE.read_text()
        callbacks = []
        for name in ("static enum drm_connector_status nv_rs_conn_detect(",
                     "static int nv_rs_conn_fill_modes("):
            start = source.index(name)
            callbacks.append(source[start:source.index("\n}", start) + 2])
        with tempfile.TemporaryDirectory() as tmp:
            probe = Path(tmp) / "probe"
            subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", "-x", "c", "-", "-o", probe],
                           input="\n".join((MOCK, *callbacks, CASES)), text=True, check=True)
            subprocess.run([probe], cwd=tmp, check=True)
