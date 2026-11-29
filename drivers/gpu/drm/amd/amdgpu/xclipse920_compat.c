// SPDX-License-Identifier: MIT
/*
 * Samsung sgpu ioctls that Samsung's Xclipse 920 user-space driver (PAL based,
 * vulkan.samsung.so) calls on top of the amdgpu uAPI. Book-keeping only on
 * mainline: instance handles, memory profiles and WGP gating are accepted and
 * answered with "all WGPs on".
 */
#include <drm/drm_file.h>
#include "amdgpu.h"
#include "xclipse920_compat.h"

static atomic_t xclipse920_instance_id = ATOMIC_INIT(0);

int xclipse920_instance_data_ioctl(struct drm_device *dev, void *data, struct drm_file *filp)
{
	union drm_sgpu_instance_data *args = data;

	switch (args->in.op) {
	case SGPU_INSTANCE_DATA_OP_CREATE:
		args->out.handle = atomic_inc_return(&xclipse920_instance_id);
		return 0;
	case SGPU_INSTANCE_DATA_OP_DESTROY:
		return 0;
	}
	return -EINVAL;
}

int xclipse920_wgp_gating_ioctl(struct drm_device *dev, void *data, struct drm_file *filp)
{
	struct amdgpu_device *adev = drm_to_adev(dev);
	union drm_amdgpu_wgp_gating *wgp = data;
	u32 nwgp = adev->gfx.config.max_cu_per_sh / 2;
	u32 op = wgp->in.op;

	memset(&wgp->out, 0, sizeof(wgp->out));
	switch (op) {
	case AMDGPU_WGP_GATING_WGP_CLOCK_ON:
		wgp->out.wgp_clock_on.number = nwgp;
		return 0;
	case AMDGPU_WGP_GATING_WGP_AON:
		wgp->out.wgp_aon.number = nwgp;
		wgp->out.wgp_aon.bitmap[0][0] = GENMASK(nwgp - 1, 0);
		return 0;
	case AMDGPU_WGP_GATING_WGP_STATUS:
		wgp->out.wgp_status.bitmap[0][0] = GENMASK(nwgp - 1, 0);
		return 0;
	}
	return -EINVAL;
}

int xclipse920_mem_profile_add_ioctl(struct drm_device *dev, void *data, struct drm_file *filp)
{
	return 0;
}

/*
 * IB capture for comparing user-space drivers (debug): with ibdump=N the next N
 * submissions are copied, with every IB they chain to (INDIRECT_BUFFER), into
 * a buffer read from debugfs "xclipse_ibdump". Record: magic 0x1bd0, depth,
 * dwords, va lo, va hi, ring type, then the dwords.
 */
#include <linux/debugfs.h>
#include <linux/vmalloc.h>
#include "amdgpu_cs.h"
#include "amdgpu_vm.h"

static int xclipse920_ibdump_left;
module_param_named(ibdump, xclipse920_ibdump_left, int, 0644);
MODULE_PARM_DESC(ibdump, "Xclipse 920: capture the next N command submissions to debugfs xclipse_ibdump");

/*
 * Register override (debug): xcpatch="reg=val[/mask],..." (dword offsets) rewrites
 * the value of every SET_{CONTEXT,SH,UCONFIG,CONFIG}_REG write to reg in the
 * submitted IBs, in place. For bisecting one driver's state against another's.
 */
static char xcpatch_str[2048];
module_param_string(xcpatch, xcpatch_str, sizeof(xcpatch_str), 0644);
MODULE_PARM_DESC(xcpatch, "Xclipse 920: reg=val[/mask],... register value overrides in user IBs");

/* RELEASE_MEM rewrite (debug): xcrelmem=and1,or1,and2,or2 applied to its dwords 1 and 2 */
static uint xcrelmem[4] = { ~0u, 0, ~0u, 0 };
static int xcrelmem_n;
module_param_array(xcrelmem, uint, &xcrelmem_n, 0644);
MODULE_PARM_DESC(xcrelmem, "Xclipse 920: and1,or1,and2,or2 for RELEASE_MEM dwords 1 and 2 in user IBs");

/* packet removal (debug): xcnop=op,op,... turns those PKT3 opcodes into NOPs of the same size */
static uint xcnop[8];
static int xcnop_n;
module_param_array(xcnop, uint, &xcnop_n, 0644);
MODULE_PARM_DESC(xcnop, "Xclipse 920: PKT3 opcodes to replace by NOPs in user IBs");

struct xcpatch { u32 reg, val, mask; };
static struct xcpatch xcpatch_tab[128];
static int xcpatch_n;
static char xcpatch_parsed[2048];

static void xcpatch_parse(void)
{
	static char buf[2048];
	char *s = buf, *tok;

	if (!strcmp(xcpatch_parsed, xcpatch_str))
		return;
	strscpy(xcpatch_parsed, xcpatch_str);
	strscpy(buf, xcpatch_str);
	xcpatch_n = 0;
	while ((tok = strsep(&s, ",")) && xcpatch_n < ARRAY_SIZE(xcpatch_tab)) {
		struct xcpatch *x = &xcpatch_tab[xcpatch_n];
		char *v = strchr(tok, '='), *m;

		if (!v)
			continue;
		*v++ = 0;
		m = strchr(v, '/');
		if (m)
			*m++ = 0;
		if (kstrtou32(tok, 0, &x->reg) || kstrtou32(v, 0, &x->val) ||
		    (m && kstrtou32(m, 0, &x->mask)))
			continue;
		if (!m)
			x->mask = ~0u;
		xcpatch_n++;
	}
	pr_info("xclipse920: %d register overrides\n", xcpatch_n);
}

static void xcpatch_ib(u32 *ib, u32 ndw)
{
	u32 i, k, j;

	for (i = 0; i < ndw; ) {
		u32 h = ib[i], op = (h >> 8) & 0xff, n = ((h >> 16) & 0x3fff) + 2, base;

		if ((h >> 30) != 3) {
			i++;
			continue;
		}
		switch (op) {
		case 0x68: base = 0x2000; break;
		case 0x69: case 0x6a: base = 0xa000; break;
		case 0x76: case 0x9b: base = 0x2c00; break;
		case 0x79: case 0x7a: base = 0xc000; break;
		default: base = 0;
		}
		for (j = 0; j < xcnop_n; j++)
			if (op == xcnop[j])
				ib[i] = (h & 0xffff00ff) | (0x10 << 8);
		if (op == 0x49 && xcrelmem_n == 4 && i + 2 < ndw) {
			ib[i + 1] = (ib[i + 1] & xcrelmem[0]) | xcrelmem[1];
			ib[i + 2] = (ib[i + 2] & xcrelmem[2]) | xcrelmem[3];
		}
		if (base && i + n <= ndw)
			for (k = 2; k < n; k++)
				for (j = 0; j < xcpatch_n; j++)
					if (xcpatch_tab[j].reg == base + (ib[i + 1] & 0xffff) + k - 2)
						ib[i + k] = (ib[i + k] & ~xcpatch_tab[j].mask) |
							    (xcpatch_tab[j].val & xcpatch_tab[j].mask);
		i += n;
	}
}

#define IBDUMP_SIZE	(128 << 20)
static u32 *ibdump_buf;
static size_t ibdump_len, ibdump_end = IBDUMP_SIZE / 4;	/* in dwords */
static bool ibdump_skip;

/*
 * ibdump_comm=NAME: capture only submissions of processes whose name contains NAME, endlessly,
 * into 64 slots of 128 KB (the last 64 submissions; slot = seq % 64). Each slot starts with a record
 * of depth 0xfe (va = sequence number, ring = pid) and ends at a zero dword. For hangs that come
 * after many submissions: CP_IB1_BASE from the devcoredump names the slot.
 */
static char ibdump_comm[16];
module_param_string(ibdump_comm, ibdump_comm, sizeof(ibdump_comm), 0644);
MODULE_PARM_DESC(ibdump_comm, "Xclipse 920: capture the last 64 submissions of this process (name substring)");
#define IBDUMP_SLOTS	64
static u64 ibdump_seq;
static DEFINE_MUTEX(ibdump_lock);
static struct debugfs_blob_wrapper ibdump_blob;

/* extra memory to capture with each submission (debug): xcdumpva=va:dwords,... */
static char xcdumpva[256];
module_param_string(xcdumpva, xcdumpva, sizeof(xcdumpva), 0644);
MODULE_PARM_DESC(xcdumpva, "Xclipse 920: va:dwords,... memory captured with each ibdump submission");

/* shader program addresses seen in this submission: SPI_SHADER_PGM_LO/HI_{PS,VS,ES_GS,GS,ES,LS_HS}, COMPUTE */
static const u16 ibdump_pgm_reg[] = { 0x2c08, 0x2c48, 0x2c84, 0x2c88, 0x2cc8, 0x2d04, 0x2e0c };
static u32 ibdump_pgm[ARRAY_SIZE(ibdump_pgm_reg)][2];

/* every compute program of the submission (not only the last one): the hung dispatch's code */
#define IBDUMP_CS_MAX	64
/* each compute program is dumped once per capture (with the first submission that uses it) */
#define IBDUMP_CS_SEEN	1024
static u64 ibdump_cs_seen[IBDUMP_CS_SEEN];
static unsigned int ibdump_cs_seen_n;
static u64 ibdump_cs[IBDUMP_CS_MAX];
static unsigned int ibdump_cs_n;

static void ibdump_track(u32 reg, u32 val)
{
	unsigned int k;

	if (reg == 0x2e0c || reg == 0x2e0d) {
		u64 pgm = ((u64)(reg == 0x2e0d ? val : ibdump_pgm[6][1]) << 40) |
			  ((u64)(reg == 0x2e0c ? val : ibdump_pgm[6][0]) << 8);

		for (k = 0; k < ibdump_cs_seen_n && ibdump_cs_seen[k] != pgm; k++)
			;
		if (k == ibdump_cs_seen_n && ibdump_cs_n < IBDUMP_CS_MAX && (pgm >> 8)) {
			ibdump_cs[ibdump_cs_n++] = pgm;
			if (ibdump_cs_seen_n < IBDUMP_CS_SEEN)
				ibdump_cs_seen[ibdump_cs_seen_n++] = pgm;
		}
	}

	for (k = 0; k < ARRAY_SIZE(ibdump_pgm_reg); k++)
		if (reg == ibdump_pgm_reg[k] || reg == ibdump_pgm_reg[k] + 1)
			ibdump_pgm[k][reg - ibdump_pgm_reg[k]] = val;
}

static void ibdump_ib(struct amdgpu_cs_parser *p, u64 va, u32 ndw, u32 depth, u32 ring);

/*
 * xcshcut=sig0,sig1,offset[,dword]: in the compute program whose first two dwords are sig0,sig1,
 * write dword (default s_endpgm) at dword offset, when a capture first sees it (debug: bisect a
 * shader that hangs the GPU; the patch stays for the rest of the run).
 */
static char xcshcut[64];
module_param_string(xcshcut, xcshcut, sizeof(xcshcut), 0644);
MODULE_PARM_DESC(xcshcut, "Xclipse 920: sig0,sig1,offset[,dword] patch a compute program (debug)");

static void xcshcut_apply(struct amdgpu_cs_parser *p, u64 va)
{
	struct amdgpu_device *adev = p->adev;
	struct amdgpu_bo_va_mapping *m;
	struct amdgpu_bo *bo;
	u32 v[4] = { 0, 0, 0, 0xbfb00000 }, *code;
	char buf[64], *str = buf, *tok;
	int n = 0;

	if (!xcshcut[0])
		return;
	strscpy(buf, xcshcut);
	while (n < 4 && (tok = strsep(&str, ",")))
		if (!kstrtou32(tok, 0, &v[n]))
			n++;
	if (n < 3)
		return;
	va &= AMDGPU_GMC_HOLE_MASK;
	m = amdgpu_vm_bo_lookup_mapping(&((struct amdgpu_fpriv *)p->filp->driver_priv)->vm,
					va / AMDGPU_GPU_PAGE_SIZE);
	if (!m || !m->bo_va || !m->bo_va->base.bo)
		return;
	bo = m->bo_va->base.bo;
	if (dma_resv_locking_ctx(bo->tbo.base.resv) != drm_exec_ticket(&p->exec) ||
	    va + (v[2] + 1) * 4ull > (m->last + 1) * AMDGPU_GPU_PAGE_SIZE || amdgpu_bo_kmap(bo, (void **)&code))
		return;
	code = (u32 *)((u8 *)code + va - m->start * AMDGPU_GPU_PAGE_SIZE);
	if (code[0] == v[0] && code[1] == v[1]) {
		pr_info("xcshcut: program %llx dw %u: %08x -> %08x\n", va, v[2], code[v[2]], v[3]);
		code[v[2]] = v[3];
	}
}

static void ibdump_ib_raw(struct amdgpu_cs_parser *p, u64 va, u32 ndw, u32 ring)
{
	ibdump_ib(p, va, ndw, 0x80, ring);	/* depth 0x80: data, not PM4 */
}

static void ibdump_ib(struct amdgpu_cs_parser *p, u64 va, u32 ndw, u32 depth, u32 ring)
{
	struct amdgpu_bo_va_mapping *m;
	struct amdgpu_bo *bo;
	struct amdgpu_device *adev = p->adev;
	u32 *ib, i;

	va &= AMDGPU_GMC_HOLE_MASK;
	m = amdgpu_vm_bo_lookup_mapping(&((struct amdgpu_fpriv *)p->filp->driver_priv)->vm,
					va / AMDGPU_GPU_PAGE_SIZE);
	if (!m || !m->bo_va || !m->bo_va->base.bo || (depth > 4 && depth != 0x80))
		return;
	bo = m->bo_va->base.bo;
	if (depth == 0x80)	/* clamp a data dump to its mapping */
		ndw = min_t(u64, ndw, ((m->last + 1) * AMDGPU_GPU_PAGE_SIZE - va) / 4);
	if (dma_resv_locking_ctx(bo->tbo.base.resv) != drm_exec_ticket(&p->exec) ||
	    va + ndw * 4ull > (m->last + 1) * AMDGPU_GPU_PAGE_SIZE || amdgpu_bo_kmap(bo, (void **)&ib))
		return;
	ib = (u32 *)((u8 *)ib + va - m->start * AMDGPU_GPU_PAGE_SIZE);
	if (depth != 0x80 && (xcpatch_n || xcrelmem_n == 4 || xcnop_n))
		xcpatch_ib(ib, ndw);
	if (!ibdump_buf || ibdump_skip || (!ibdump_comm[0] && READ_ONCE(xclipse920_ibdump_left) < 0) ||
	    ibdump_len + 6 + ndw + 1 > ibdump_end)
		goto chase;

	ibdump_buf[ibdump_len++] = 0x1bd0;
	ibdump_buf[ibdump_len++] = depth;
	ibdump_buf[ibdump_len++] = ndw;
	ibdump_buf[ibdump_len++] = lower_32_bits(va);
	ibdump_buf[ibdump_len++] = upper_32_bits(va);
	ibdump_buf[ibdump_len++] = ring;
	memcpy(&ibdump_buf[ibdump_len], ib, ndw * 4);
	ibdump_len += ndw;
chase:
	if (depth == 0x80)
		return;

	for (i = 0; i < ndw; ) {
		u32 h = ib[i], op = (h >> 8) & 0xff, n = ((h >> 16) & 0x3fff) + 2;

		if ((h >> 30) != 3) {	/* type 2 filler or garbage: skip one dword */
			i++;
			continue;
		}
		if ((op == 0x76 || op == 0x9b) && i + n <= ndw) {
			u32 k;

			for (k = 2; k < n; k++)
				ibdump_track(0x2c00 + (ib[i + 1] & 0xffff) + k - 2, ib[i + k]);
		}
		/* INDIRECT_BUFFER (0x3f) and INDIRECT_BUFFER_CNST (0x33) */
		if ((op == 0x3f || op == 0x33) && i + 3 < ndw)
			ibdump_ib(p, ((u64)(ib[i + 2] & 0xffff) << 32) | (ib[i + 1] & ~3u),
				  ib[i + 3] & 0xfffff, depth + 1, ring);
		i += n;
	}
}

void xclipse920_ibdump(struct amdgpu_cs_parser *p)
{
	struct amdgpu_device *adev = p->adev;
	unsigned int j, i;

	if (!amdgpu_is_xclipse920(adev) ||
	    (READ_ONCE(xclipse920_ibdump_left) <= 0 && !ibdump_comm[0] && !xcpatch_str[0] && !xcpatch_n &&
	     xcrelmem_n != 4 && !xcnop_n))
		return;
	mutex_lock(&ibdump_lock);
	xcpatch_parse();
	if (!ibdump_buf) {
		ibdump_buf = vzalloc(IBDUMP_SIZE);
		if (!ibdump_buf)
			goto out;
		ibdump_blob.data = ibdump_buf;
		debugfs_create_blob("xclipse_ibdump", 0400, adev_to_drm(adev)->primary->debugfs_root,
				    &ibdump_blob);
	}
	ibdump_skip = false;
	if (ibdump_comm[0]) {
		if (!strstr(current->comm, ibdump_comm) && !strstr(current->group_leader->comm, ibdump_comm)) {
			ibdump_skip = true;
		} else {
			ibdump_len = (ibdump_seq % IBDUMP_SLOTS) * (IBDUMP_SIZE / 4 / IBDUMP_SLOTS);
			ibdump_end = ibdump_len + IBDUMP_SIZE / 4 / IBDUMP_SLOTS;
			ibdump_buf[ibdump_len++] = 0x1bd0;
			ibdump_buf[ibdump_len++] = 0xfe;
			ibdump_buf[ibdump_len++] = 0;
			ibdump_buf[ibdump_len++] = lower_32_bits(ibdump_seq);
			ibdump_buf[ibdump_len++] = upper_32_bits(ibdump_seq);
			ibdump_buf[ibdump_len++] = task_tgid_nr(current);
			ibdump_seq++;
		}
	} else {
		ibdump_end = IBDUMP_SIZE / 4;
		xclipse920_ibdump_left--;	/* < 0: patch only, no capture */
	}
	for (j = 0; j < p->gang_size; j++) {
		struct amdgpu_job *job = p->jobs[j];

		for (i = 0; i < job->num_ibs; i++)
			ibdump_ib(p, job->ibs[i].gpu_addr, job->ibs[i].length_dw, 0,
				  amdgpu_job_ring(job)->funcs->type);
	}
	/* the shader programs, 2 KB each, as records with ring 0x100 + register index */
	for (i = 0; i < ARRAY_SIZE(ibdump_pgm_reg); i++) {
		u64 pgm = ((u64)ibdump_pgm[i][1] << 40) | ((u64)ibdump_pgm[i][0] << 8);

		if ((ibdump_pgm[i][0] || ibdump_pgm[i][1]) && ibdump_buf && (ibdump_comm[0] || xclipse920_ibdump_left >= 0))
			ibdump_ib_raw(p, pgm, 512, 0x100 + i);
		ibdump_pgm[i][0] = ibdump_pgm[i][1] = 0;
	}
	for (i = 0; i < ibdump_cs_n; i++) {
		xcshcut_apply(p, ibdump_cs[i]);
		if (ibdump_buf && (ibdump_comm[0] || xclipse920_ibdump_left >= 0))
			ibdump_ib_raw(p, ibdump_cs[i], 4096, 0x200 + i);
	}
	ibdump_cs_n = 0;
	if (xcdumpva[0] && ibdump_buf && xclipse920_ibdump_left >= 0) {
		char buf[256], *str = buf, *tok;

		strscpy(buf, xcdumpva);
		while ((tok = strsep(&str, ","))) {
			char *c = strchr(tok, ':');
			u64 va;
			u32 ndw;

			if (!c)
				continue;
			*c++ = 0;
			if (!kstrtou64(tok, 0, &va) && !kstrtou32(c, 0, &ndw))
				ibdump_ib_raw(p, va, ndw, 0x1ff);
		}
	}
	if (ibdump_comm[0]) {
		if (!ibdump_skip && ibdump_len < ibdump_end)
			ibdump_buf[ibdump_len] = 0;	/* end of this slot */
		ibdump_blob.size = IBDUMP_SIZE;
	} else {
		ibdump_blob.size = ibdump_len * 4;
	}
out:
	mutex_unlock(&ibdump_lock);
}

/*
 * GPU DVFS lives in the Exynos 2200 G3D power driver (it talks to ACPM); it asks
 * here whether work is queued on the GFX or compute rings.
 */
#include <linux/soc/samsung/exynos2200-g3d.h>

static bool xclipse920_busy(void *data)
{
	struct amdgpu_device *adev = data;
	int i;

	for (i = 0; i < adev->gfx.num_gfx_rings; i++)
		if (amdgpu_fence_count_emitted(&adev->gfx.gfx_ring[i]))
			return true;
	for (i = 0; i < adev->gfx.num_compute_rings; i++)
		if (amdgpu_fence_count_emitted(&adev->gfx.compute_ring[i]))
			return true;
	return false;
}

static bool xclipse920_dvfs_quiesce;
module_param_named(xclipse_dvfs_quiesce, xclipse920_dvfs_quiesce, bool, 0644);
MODULE_PARM_DESC(xclipse_dvfs_quiesce, "Xclipse 920: drain the rings around GPU clock switches (not needed so far)");

/* hold the schedulers and wait for the rings to drain (stop), or let them run again */
static int xclipse920_quiesce(void *data, bool stop)
{
	struct amdgpu_device *adev = data;
	struct amdgpu_ring *rings[AMDGPU_MAX_GFX_RINGS + AMDGPU_MAX_COMPUTE_RINGS];
	int i, n = 0, ret = 0;

	if (!READ_ONCE(xclipse920_dvfs_quiesce))
		return 0;
	for (i = 0; i < adev->gfx.num_gfx_rings; i++)
		rings[n++] = &adev->gfx.gfx_ring[i];
	for (i = 0; i < adev->gfx.num_compute_rings; i++)
		rings[n++] = &adev->gfx.compute_ring[i];

	for (i = 0; i < n; i++) {
		if (!rings[i]->sched.ready)
			continue;
		if (stop)
			drm_sched_wqueue_stop(&rings[i]->sched);
		else
			drm_sched_wqueue_start(&rings[i]->sched);
	}
	for (i = 0; stop && i < n && !ret; i++)
		if (rings[i]->sched.ready)
			ret = amdgpu_fence_wait_empty(rings[i]);
	return ret;
}

void xclipse920_dvfs_init(struct amdgpu_device *adev)
{
	if (amdgpu_is_xclipse920(adev))
		exynos2200_g3d_set_gpu_ops(xclipse920_busy, xclipse920_quiesce, adev);
}

void xclipse920_dvfs_fini(struct amdgpu_device *adev)
{
	if (amdgpu_is_xclipse920(adev))
		exynos2200_g3d_set_gpu_ops(NULL, NULL, NULL);
}
