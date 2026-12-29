#include <linux/platform_device.h>
// SPDX-License-Identifier: GPL-2.0
/*
 * NovaFermi - DRM/KMS pipeline, BAR1 scanout, VPLL/PDISP & fbdev (Phase 5b.2).
 *
 * Registers a DRM/KMS device (/dev/dri/cardN) with:
 *   - DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC
 *   - GEM SHMEM Dumb Buffers (DRM_GEM_SHMEM_DRIVER_OPS)
 *   - fbdev / fbcon emulation (DRM_FBDEV_SHMEM_DRIVER_OPS + drm_client_setup)
 *   - Aperture handoff from simple-framebuffer
 *   - 2 atomic CRTCs (Head 0 / Head 1) + XRGB8888 primary planes blitting
 *     damaged regions into linear BAR1 VRAM scanout
 *   - VPLL + DAC/SOR programming via HAL (disp.c)
 *   - Reliable 1-byte DDC EEPROM detection + EDID reading over bit-banged I2C
 */
#include "nv_fermi_drv.h"

#ifdef NV_FERMI_HOST_TEST

int nv_fermi_drm_init(struct nv_fermi_priv *priv)
{
	(void)priv;
	return 0;
}

int nv_fermi_drm_register(struct nv_fermi_priv *priv)
{
	(void)priv;
	return 0;
}

void nv_fermi_drm_unregister(struct nv_fermi_priv *priv)
{
	if (priv)
		priv->drm_registered = false;
}

#else /* !NV_FERMI_HOST_TEST */

#include <linux/aperture.h>
#include <linux/errno.h>
#include <linux/iosys-map.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/version.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#define NV_FERMI_NUM_HEADS NV_DISP_MAX_HEADS

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 3, 0)
typedef struct drm_atomic_commit nv_drm_atomic_state_t;
#else
typedef struct drm_atomic_state nv_drm_atomic_state_t;
#endif

struct nv_fermi_plane {
	struct drm_plane base;
	int head;
};

struct nv_fermi_crtc {
	struct drm_crtc base;
	int head;
};

struct nv_fermi_encoder {
	struct drm_encoder base;
	u8 dcb_type;
	u8 or_mask;
};

struct nv_fermi_connector {
	struct drm_connector base;
	struct i2c_adapter *active_ddc;
	u8 conn_idx;
	u8 i2c_idx;
	u8 dcb_type;
	u8 or_mask;
};

static inline struct nv_fermi_priv *drm_to_nv_fermi(struct drm_device *drm)
{
	return container_of(drm, struct nv_fermi_priv, drm);
}

static inline struct nv_fermi_connector *
to_nv_fermi_connector(struct drm_connector *conn)
{
	return container_of(conn, struct nv_fermi_connector, base);
}

static inline struct nv_fermi_crtc *to_nv_fermi_crtc(struct drm_crtc *crtc)
{
	return container_of(crtc, struct nv_fermi_crtc, base);
}

static inline struct nv_fermi_plane *to_nv_fermi_plane(struct drm_plane *plane)
{
	return container_of(plane, struct nv_fermi_plane, base);
}

static inline struct nv_fermi_encoder *
to_nv_fermi_encoder(struct drm_encoder *enc)
{
	return container_of(enc, struct nv_fermi_encoder, base);
}

DEFINE_DRM_GEM_FOPS(nv_fermi_drm_fops);

const struct drm_driver nv_fermi_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.fops = &nv_fermi_drm_fops,
	DRM_GEM_SHMEM_DRIVER_OPS,
	DRM_FBDEV_SHMEM_DRIVER_OPS,
	.name = DRV_NAME,
	.desc = "NovaFermi GF108 DRM/KMS (Phase 5b.2)",
	.major = 1,
	.minor = 0,
	.patchlevel = 2,
};

/* XRGB8888 only: avoids alpha-without-blend-mode warning on primary planes. */
static const u32 nv_fermi_primary_formats[] = {
	DRM_FORMAT_XRGB8888,
};

static void nv_fermi_blit_to_bar1(struct nv_fermi_priv *priv,
				  struct drm_framebuffer *fb,
				  const struct drm_rect *clip)
{
	struct iosys_map map[DRM_FORMAT_MAX_PLANES];
	struct iosys_map data[DRM_FORMAT_MAX_PLANES];
	u32 dst_w, dst_h, dst_pitch;
	u64 dst_off;
	u32 x1, y1, x2, y2, row_bytes, y;
	const u8 *src_base;

	if (!priv->bar1 || !priv->bar1_len || !fb)
		return;

	if (priv->disp_scanout_armed && priv->disp_scanout_pitch >= 320 * 4u) {
		dst_w = priv->disp_scanout_w;
		dst_h = priv->disp_scanout_h;
		dst_pitch = priv->disp_scanout_pitch;
		dst_off = priv->disp_scanout_off;
	} else {
		dst_w = fb->width;
		dst_h = fb->height;
		dst_pitch = fb->pitches[0];
		dst_off = 0;
	}

	x1 = (u32)max_t(int, 0, clip->x1);
	y1 = (u32)max_t(int, 0, clip->y1);
	x2 = min_t(u32, (u32)max_t(int, 0, clip->x2), min_t(u32, fb->width, dst_w));
	y2 = min_t(u32, (u32)max_t(int, 0, clip->y2), min_t(u32, fb->height, dst_h));
	if (x1 >= x2 || y1 >= y2)
		return;

	row_bytes = (x2 - x1) * 4u;
	if (dst_off + (u64)(y2 - 1u) * dst_pitch + (u64)x1 * 4u + row_bytes >
	    (u64)priv->bar1_len)
		return;

	if (drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE) != 0)
		return;

	if (drm_gem_fb_vmap(fb, map, data) != 0) {
		drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
		return;
	}

	if (!data[0].is_iomem && data[0].vaddr) {
		src_base = (const u8 *)data[0].vaddr + fb->offsets[0];
		for (y = y1; y < y2; y++) {
			const u8 *src = src_base + (size_t)y * fb->pitches[0] +
					(size_t)x1 * 4u;
			void __iomem *dst = priv->bar1 + dst_off +
					    (size_t)y * dst_pitch +
					    (size_t)x1 * 4u;
			memcpy_toio(dst, src, row_bytes);
		}
	}

	drm_gem_fb_vunmap(fb, map);
	drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
}

static int nv_fermi_plane_atomic_check(struct drm_plane *plane,
				       nv_drm_atomic_state_t *state)
{
	struct drm_plane_state *new_plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new_plane_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_plane_state->crtc);
	if (!crtc_state)
		return -EINVAL;

	return drm_atomic_helper_check_plane_state(new_plane_state, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, true);
}

static void nv_fermi_plane_atomic_update(struct drm_plane *plane,
					 nv_drm_atomic_state_t *state)
{
	struct nv_fermi_priv *priv = drm_to_nv_fermi(plane->dev);
	struct nv_fermi_plane *fplane = to_nv_fermi_plane(plane);
	struct drm_plane_state *old_state =
		drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_rect damage;

	if (!new_state->fb || !new_state->visible)
		return;

	/* Drive linear BAR1 scanout from Head 0 (primary display). */
	if (fplane->head != 0)
		return;

	if (!drm_atomic_helper_damage_merged(old_state, new_state, &damage))
		return;

	nv_fermi_blit_to_bar1(priv, new_state->fb, &damage);
}

static const struct drm_plane_helper_funcs nv_fermi_plane_helper_funcs = {
	.atomic_check = nv_fermi_plane_atomic_check,
	.atomic_update = nv_fermi_plane_atomic_update,
};

static const struct drm_plane_funcs nv_fermi_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static int nv_fermi_or_index_from_mask(u8 or_mask)
{
	if (!or_mask)
		return 0;
	return __ffs(or_mask);
}

static void nv_fermi_crtc_atomic_enable(struct drm_crtc *crtc,
					nv_drm_atomic_state_t *state)
{
	struct nv_fermi_priv *priv = drm_to_nv_fermi(crtc->dev);
	struct nv_fermi_crtc *fcrtc = to_nv_fermi_crtc(crtc);
	struct drm_crtc_state *new_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_encoder *enc;
	u32 req_khz, cur_khz;

	if (!new_state)
		return;

	req_khz = (u32)new_state->adjusted_mode.clock;
	cur_khz = priv->disp_boot_clk_khz[fcrtc->head];

	/* When PDISP already has an armed EVO raster (Phase 5b.2 linear BAR1
	 * scanout before Phase 6/7 EVO CORE channel modeset), keep VPLL locked
	 * to the armed raster clock so the monitor stays sharp and in-sync.
	 * Otherwise program VPLL to the requested pixel clock. */
	if (req_khz && !priv->disp_scanout_armed &&
	    (!cur_khz || abs((int)req_khz - (int)cur_khz) > (int)(req_khz / 100u))) {
		int ret = nv_fermi_vpll_set(priv, fcrtc->head, req_khz);

		if (ret)
			pr_warn_ratelimited(DRV_NAME ": head %d VPLL set (%u kHz) failed (%d)\n",
					    fcrtc->head, req_khz, ret);
	}

	/* Ensure the active output resource (DAC / SOR) is powered on. */
	drm_for_each_encoder_mask(enc, crtc->dev, new_state->encoder_mask) {
		struct nv_fermi_encoder *fenc = to_nv_fermi_encoder(enc);
		int or_idx = nv_fermi_or_index_from_mask(fenc->or_mask);

		if (fenc->dcb_type == NV_DCB_OUT_ANALOG)
			(void)nv_fermi_dac_enable(priv, or_idx, true);
		else if (fenc->dcb_type == NV_DCB_OUT_TMDS ||
			 fenc->dcb_type == NV_DCB_OUT_LVDS ||
			 fenc->dcb_type == NV_DCB_OUT_DP)
			(void)nv_fermi_sor_enable(priv, or_idx, true);
	}
}

static void nv_fermi_crtc_atomic_disable(struct drm_crtc *crtc,
					 nv_drm_atomic_state_t *state)
{
	/* Keep output powered smoothly during modesets; full restore happens on
	 * suspend/remove. */
	(void)crtc;
	(void)state;
}

static void nv_fermi_crtc_atomic_flush(struct drm_crtc *crtc,
				       nv_drm_atomic_state_t *state)
{
	struct drm_pending_vblank_event *event = crtc->state->event;

	(void)state;
	if (!event)
		return;

	crtc->state->event = NULL;
	spin_lock_irq(&crtc->dev->event_lock);
	drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irq(&crtc->dev->event_lock);
}

static const struct drm_crtc_helper_funcs nv_fermi_crtc_helper_funcs = {
	.atomic_enable = nv_fermi_crtc_atomic_enable,
	.atomic_disable = nv_fermi_crtc_atomic_disable,
	.atomic_flush = nv_fermi_crtc_atomic_flush,
};

static const struct drm_crtc_funcs nv_fermi_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

/* Reliable 1-byte DDC EEPROM probe over bit-banged I2C: writes offset 0x00 to
 * address 0x50 and reads 1 byte back (EDID always begins with 0x00). */
static bool nv_fermi_ddc_probe_1byte(struct i2c_adapter *adap)
{
	u8 reg = 0x00;
	u8 val = 0xff;
	struct i2c_msg msgs[2] = {
		{ .addr = 0x50, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = 0x50, .flags = I2C_M_RD, .len = 1, .buf = &val },
	};

	if (!adap)
		return false;
	return i2c_transfer(adap, msgs, 2) == 2 && val == 0x00;
}

static enum drm_connector_status
nv_fermi_conn_detect(struct drm_connector *connector, bool force)
{
	struct nv_fermi_priv *priv = drm_to_nv_fermi(connector->dev);
	struct nv_fermi_connector *fconn = to_nv_fermi_connector(connector);
	struct nv_i2c_bus *bus0 = nv_fermi_i2c_bus_get(priv, 0);
	bool vga_owns_i2c0 = (priv->disp_armed_dac_mask != 0 &&
			      priv->disp_armed_sor_mask == 0);

	(void)force;

	/* Prevent duplicate 'connected' status when VGA and DVI-I share
	 * nv_fermi_i2c_0: if an analog DAC is armed (and no TMDS SOR is armed),
	 * VGA-1 exclusively owns nv_fermi_i2c_0 and DVI-I-1 reports disconnected. */
	if (connector->connector_type == DRM_MODE_CONNECTOR_DVII &&
	    vga_owns_i2c0 && bus0 && connector->ddc == &bus0->adap) {
		fconn->active_ddc = NULL;
		return connector_status_disconnected;
	}

	if (connector->ddc && nv_fermi_ddc_probe_1byte(connector->ddc)) {
		fconn->active_ddc = connector->ddc;
		return connector_status_connected;
	}

	/* On physical GT 430 boards, VGA DDC can be routed through nv_fermi_i2c_0
	 * (CCB[0]) even when DCB lists i2c_idx=1. Fall back to bus 0 only when
	 * VGA owns i2c_0 (so DVI-I-1 and VGA-1 never both report connected). */
	if (connector->connector_type == DRM_MODE_CONNECTOR_VGA &&
	    vga_owns_i2c0 && bus0 && bus0->adapter_added &&
	    &bus0->adap != connector->ddc &&
	    nv_fermi_ddc_probe_1byte(&bus0->adap)) {
		fconn->active_ddc = &bus0->adap;
		return connector_status_connected;
	}

	fconn->active_ddc = connector->ddc;
	if (!connector->ddc)
		return connector_status_unknown;
	return connector_status_disconnected;
}

static int nv_fermi_conn_get_modes(struct drm_connector *connector)
{
	struct nv_fermi_priv *priv = drm_to_nv_fermi(connector->dev);
	struct nv_fermi_connector *fconn = to_nv_fermi_connector(connector);
	struct i2c_adapter *ddc = fconn->active_ddc ? fconn->active_ddc :
						      connector->ddc;
	const struct drm_edid *drm_edid;
	int count;

	if (!ddc)
		return 0;

	drm_edid = drm_edid_read_ddc(connector, ddc);
	drm_edid_connector_update(connector, drm_edid);
	count = drm_edid_connector_add_modes(connector);
	drm_edid_free(drm_edid);

	/* Phase 5b.2 linear BAR1 scanout: prefer the exact armed PDISP geometry
	 * so fbcon/X11 renders 1:1 without stride/resolution mismatch against
	 * the active EVO raster. */
	if (priv->disp_scanout_armed && priv->disp_scanout_w &&
	    priv->disp_scanout_h) {
		struct drm_display_mode *m;
		bool found = false;

		list_for_each_entry(m, &connector->probed_modes, head) {
			if (m->hdisplay == (int)priv->disp_scanout_w &&
			    m->vdisplay == (int)priv->disp_scanout_h) {
				m->type |= DRM_MODE_TYPE_PREFERRED;
				found = true;
			} else {
				m->type &= ~DRM_MODE_TYPE_PREFERRED;
			}
		}

		if (!found) {
			m = drm_cvt_mode(connector->dev, priv->disp_scanout_w,
					 priv->disp_scanout_h, 60, false, false,
					 false);
			if (m) {
				m->type |= DRM_MODE_TYPE_DRIVER |
					   DRM_MODE_TYPE_PREFERRED;
				drm_mode_probed_add(connector, m);
				count++;
			}
		}
	}

	return count;
}

static const struct drm_connector_helper_funcs nv_fermi_conn_helper_funcs = {
	.get_modes = nv_fermi_conn_get_modes,
};

static const struct drm_connector_funcs nv_fermi_conn_funcs = {
	.detect = nv_fermi_conn_detect,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs nv_fermi_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static void nv_fermi_map_drm_types(const struct nv_disp_output *out,
				   const struct nv_disp_conn *conn,
				   int *conn_type, int *enc_type)
{
	if (conn) {
		switch (conn->type) {
		case NV_DCB_CONN_VGA:
			*conn_type = DRM_MODE_CONNECTOR_VGA;
			*enc_type = DRM_MODE_ENCODER_DAC;
			return;
		case NV_DCB_CONN_DVI_I:
			*conn_type = DRM_MODE_CONNECTOR_DVII;
			*enc_type = DRM_MODE_ENCODER_TMDS;
			return;
		case NV_DCB_CONN_DVI_D:
			*conn_type = DRM_MODE_CONNECTOR_DVID;
			*enc_type = DRM_MODE_ENCODER_TMDS;
			return;
		case NV_DCB_CONN_HDMI_A:
		case NV_DCB_CONN_HDMI_C:
			*conn_type = DRM_MODE_CONNECTOR_HDMIA;
			*enc_type = DRM_MODE_ENCODER_TMDS;
			return;
		case NV_DCB_CONN_LVDS:
		case NV_DCB_CONN_LVDS_SPWG:
			*conn_type = DRM_MODE_CONNECTOR_LVDS;
			*enc_type = DRM_MODE_ENCODER_LVDS;
			return;
		case NV_DCB_CONN_DP:
			*conn_type = DRM_MODE_CONNECTOR_DisplayPort;
			*enc_type = DRM_MODE_ENCODER_TMDS;
			return;
		case NV_DCB_CONN_EDP:
			*conn_type = DRM_MODE_CONNECTOR_eDP;
			*enc_type = DRM_MODE_ENCODER_TMDS;
			return;
		default:
			break;
		}
	}

	switch (out->type) {
	case NV_DCB_OUT_ANALOG:
		*conn_type = DRM_MODE_CONNECTOR_VGA;
		*enc_type = DRM_MODE_ENCODER_DAC;
		break;
	case NV_DCB_OUT_TMDS:
		*conn_type = DRM_MODE_CONNECTOR_DVID;
		*enc_type = DRM_MODE_ENCODER_TMDS;
		break;
	case NV_DCB_OUT_LVDS:
		*conn_type = DRM_MODE_CONNECTOR_LVDS;
		*enc_type = DRM_MODE_ENCODER_LVDS;
		break;
	case NV_DCB_OUT_DP:
		*conn_type = DRM_MODE_CONNECTOR_DisplayPort;
		*enc_type = DRM_MODE_ENCODER_TMDS;
		break;
	default:
		*conn_type = DRM_MODE_CONNECTOR_Unknown;
		*enc_type = DRM_MODE_ENCODER_NONE;
		break;
	}
}

static int nv_fermi_drm_create_heads(struct nv_fermi_priv *priv)
{
	struct drm_device *drm = &priv->drm;
	int head;

	for (head = 0; head < NV_FERMI_NUM_HEADS; head++) {
		struct nv_fermi_plane *plane;
		struct nv_fermi_crtc *crtc;

		plane = drmm_universal_plane_alloc(
			drm, struct nv_fermi_plane, base, BIT(head),
			&nv_fermi_plane_funcs, nv_fermi_primary_formats,
			ARRAY_SIZE(nv_fermi_primary_formats), NULL,
			DRM_PLANE_TYPE_PRIMARY, "head%d-primary", head);
		if (IS_ERR(plane))
			return PTR_ERR(plane);
		plane->head = head;

		drm_plane_helper_add(&plane->base, &nv_fermi_plane_helper_funcs);
		drm_plane_enable_fb_damage_clips(&plane->base);

		crtc = drmm_crtc_alloc_with_planes(
			drm, struct nv_fermi_crtc, base, &plane->base, NULL,
			&nv_fermi_crtc_funcs, "head-%d", head);
		if (IS_ERR(crtc))
			return PTR_ERR(crtc);
		crtc->head = head;

		drm_crtc_helper_add(&crtc->base, &nv_fermi_crtc_helper_funcs);
	}

	return 0;
}

static int nv_fermi_drm_create_connectors(struct nv_fermi_priv *priv)
{
	struct drm_device *drm = &priv->drm;
	bool conn_seen[NV_MAX_DISP_CONNS];
	int i, created = 0;

	memset(conn_seen, 0, sizeof(conn_seen));

	for (i = 0; i < priv->disp_output_count; i++) {
		const struct nv_disp_output *out = &priv->disp_outputs[i];
		const struct nv_disp_conn *dcb_conn;
		struct nv_fermi_connector *fconn;
		struct nv_fermi_encoder *fenc;
		struct nv_i2c_bus *bus;
		struct i2c_adapter *ddc = NULL;
		u32 possible_crtcs;
		int conn_type, enc_type, ret, j;

		/* Deduplicate physical connectors shared by multiple DCB
		 * entries (e.g. DVI-I has both TMDS and Analog CRT on conn 0). */
		if (out->conn_idx < NV_MAX_DISP_CONNS) {
			if (conn_seen[out->conn_idx])
				continue;
			conn_seen[out->conn_idx] = true;
		}

		possible_crtcs = out->heads & ((1u << NV_FERMI_NUM_HEADS) - 1u);
		for (j = i + 1; j < priv->disp_output_count; j++) {
			if (priv->disp_outputs[j].conn_idx == out->conn_idx)
				possible_crtcs |=
					priv->disp_outputs[j].heads &
					((1u << NV_FERMI_NUM_HEADS) - 1u);
		}
		if (!possible_crtcs)
			possible_crtcs = (1u << NV_FERMI_NUM_HEADS) - 1u;

		dcb_conn = nv_fermi_disp_conn_find(priv, out->conn_idx);
		nv_fermi_map_drm_types(out, dcb_conn, &conn_type, &enc_type);

		bus = nv_fermi_i2c_bus_by_ccb(priv, out->i2c_idx);
		if (bus && bus->adapter_added)
			ddc = &bus->adap;

		fenc = drmm_simple_encoder_alloc(drm, struct nv_fermi_encoder,
						 base, enc_type);
		if (IS_ERR(fenc))
			return PTR_ERR(fenc);
		fenc->base.possible_crtcs = possible_crtcs;
		fenc->dcb_type = out->type;
		fenc->or_mask = out->or_mask;

		fconn = drmm_kzalloc(drm, sizeof(*fconn), GFP_KERNEL);
		if (!fconn)
			return -ENOMEM;
		fconn->conn_idx = out->conn_idx;
		fconn->i2c_idx = out->i2c_idx;
		fconn->dcb_type = out->type;
		fconn->or_mask = out->or_mask;
		fconn->active_ddc = ddc;

		ret = drmm_connector_init(drm, &fconn->base,
					  &nv_fermi_conn_funcs, conn_type, ddc);
		if (ret)
			return ret;

		drm_connector_helper_add(&fconn->base,
					 &nv_fermi_conn_helper_funcs);
		ret = drm_connector_attach_encoder(&fconn->base, &fenc->base);
		if (ret)
			return ret;

		pr_info(DRV_NAME ": DRM connector %s (conn=%u, heads=0x%x, "
			"or=0x%x, ddc=%s)\n",
			fconn->base.name, out->conn_idx, possible_crtcs,
			out->or_mask, ddc ? ddc->name : "none");
		created++;
	}

	pr_info(DRV_NAME ": DRM/KMS pipeline initialized (%d CRTCs, %d connector(s))\n",
		NV_FERMI_NUM_HEADS, created);
	return 0;
}

int nv_fermi_drm_init(struct nv_fermi_priv *priv)
{
	struct drm_device *drm = &priv->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret) {
		pr_err(DRV_NAME ": drmm_mode_config_init() failed (%d)\n", ret);
		return ret;
	}

	drm->mode_config.min_width = 320;
	drm->mode_config.min_height = 200;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &nv_fermi_mode_config_funcs;

	ret = nv_fermi_drm_create_heads(priv);
	if (ret) {
		pr_err(DRV_NAME ": failed to create DRM CRTCs/planes (%d)\n", ret);
		return ret;
	}

	ret = nv_fermi_drm_create_connectors(priv);
	if (ret) {
		pr_err(DRV_NAME ": failed to create DRM connectors (%d)\n", ret);
		return ret;
	}

	drm_mode_config_reset(drm);
	return 0;
}

static void nv_fermi_probe_simplefb_raster(struct nv_fermi_priv *priv)
{
	struct device *dev;
	struct platform_device *pdev;
	struct resource *res;
	resource_size_t bar1_start, res_len;

	if (priv->disp_scanout_armed || !priv->pdev)
		return;

	dev = bus_find_device_by_name(&platform_bus_type, NULL, "simple-framebuffer.0");
	if (!dev)
		return;

	pdev = to_platform_device(dev);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	bar1_start = pci_resource_start(priv->pdev, 1);
	if (res && bar1_start && res->start >= bar1_start &&
	    res->end < bar1_start + priv->bar1_len) {
		res_len = resource_size(res);
		if (res_len == 1024u * 768u * 4u) {
			priv->disp_scanout_armed = true;
			priv->disp_scanout_w = 1024;
			priv->disp_scanout_h = 768;
			priv->disp_scanout_pitch = 1024 * 4;
			priv->disp_scanout_off = (u64)(res->start - bar1_start);
			pr_info(DRV_NAME ": inherited simplefb raster: 1024x768 pitch=4096 off=0x%llx\n",
				(unsigned long long)priv->disp_scanout_off);
		} else if (res_len == 1600u * 900u * 4u) {
			priv->disp_scanout_armed = true;
			priv->disp_scanout_w = 1600;
			priv->disp_scanout_h = 900;
			priv->disp_scanout_pitch = 1600 * 4;
			priv->disp_scanout_off = (u64)(res->start - bar1_start);
			pr_info(DRV_NAME ": inherited simplefb raster: 1600x900 pitch=6400 off=0x%llx\n",
				(unsigned long long)priv->disp_scanout_off);
		}
	}
	put_device(dev);
}

int nv_fermi_drm_register(struct nv_fermi_priv *priv)
{
	int ret;

	nv_fermi_probe_simplefb_raster(priv);


	/* Hand off display from simple-framebuffer / efifb before exposing
	 * /dev/dri/cardN and setting up fbcon. */
	ret = aperture_remove_conflicting_pci_devices(priv->pdev, DRV_NAME);
	if (ret)
		pr_warn(DRV_NAME ": aperture handoff returned %d (continuing)\n",
			ret);

	ret = drm_dev_register(&priv->drm, 0);
	if (ret) {
		pr_err(DRV_NAME ": drm_dev_register() failed (%d)\n", ret);
		return ret;
	}

	priv->drm_registered = true;
	drm_client_setup_with_fourcc(&priv->drm, DRM_FORMAT_XRGB8888);
	pr_info(DRV_NAME ": DRM device registered (Phase 5b.2, BAR1 scanout=%s, fbcon active)\n",
		priv->bar1 ? "ready" : "unavailable");
	return 0;
}

void nv_fermi_drm_unregister(struct nv_fermi_priv *priv)
{
	if (!priv || !priv->drm_registered)
		return;

	drm_dev_unregister(&priv->drm);
	priv->drm_registered = false;
}

#endif /* !NV_FERMI_HOST_TEST */
