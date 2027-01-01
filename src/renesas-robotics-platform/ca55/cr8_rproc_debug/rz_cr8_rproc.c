// SPDX-License-Identifier: GPL-2.0
/*
 * rz_cr8_rproc - DEBUG-ONLY out-of-tree remoteproc driver for the RZ/V2H CR8.
 *
 * Why this exists:
 *   The board's in-kernel "rz-rproc" driver (CONFIG_RZ_REMOTEPROC=y, 6.10.14-yocto)
 *   only matches "renesas,rz-cm33" - its of_match has NO "renesas,rz-cr8" entry, so a
 *   cr8_0 DT node never binds (verified: device 8180000.cr8_0 stays driver=NONE, manual
 *   bind -> ENODEV). There is no 6.10.14 BSP source on the host to rebuild the kernel.
 *
 *   This module is the upstream meta-rz-multi-os rz_rproc.c (patch 0006) reduced to a
 *   CR8-only, loadable driver so it can coexist with the built-in CM33 driver:
 *     - of_match: "renesas,rz-cr8" ONLY (distinct driver name "rz_cr8_rproc")
 *     - the 13 mandatory cr8 reset-handle gets are REMOVED: the board cpg clock driver
 *       has no cr8 reset/clock entries, and CR8 bring-up is done purely with CPG regmap
 *       pokes (the same sequence U-Boot's `robot` env uses) - the reset_control handles
 *       were never asserted, so dropping them is functionally a no-op.
 *     - detached-state autodetect (CM33 reset-monitor bits) is gated to CM33 so CR8
 *       always registers STOPPED and uses LOAD mode (echo start + firmware reload).
 *
 *   Production cold-boot (U-Boot starts CR8) is unaffected; this is a debug aid only.
 *
 * Build: out-of-tree against the 6.10.14 kernel-devel tree, poky aarch64 toolchain.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/of_reserved_mem.h>
#include <linux/remoteproc.h>
#include <linux/reset.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/pm_runtime.h>

/*
 * ELF loader helpers live in the private drivers/remoteproc/remoteproc_internal.h,
 * which is not shipped in the kernel-devel tree. They are EXPORT_SYMBOL_GPL'd (present
 * in Module.symvers), so declare them locally with the mainline 6.10 signatures.
 */
int rproc_elf_load_segments(struct rproc *rproc, const struct firmware *fw);
int rproc_elf_load_rsc_table(struct rproc *rproc, const struct firmware *fw);
struct resource_table *rproc_elf_find_loaded_rsc_table(struct rproc *rproc,
						       const struct firmware *fw);
int rproc_elf_sanity_check(struct rproc *rproc, const struct firmware *fw);
u64 rproc_elf_get_boot_addr(struct rproc *rproc, const struct firmware *fw);

#define CM33_SRAM_START		(0x00000000)
#define CM33_SRAM_END		(0x3FFFFFFF)
#define CM33_DDR_START		(0x80000000)
#define CM33_DDR_END		(0x9FFFFFFF)
#define CA55_SRAM_START		(0x00000000)
#define CA55_DDR_START		(0x40000000)
#define CA55_DDR_CM33_START	(0x40010000)
#define CA55_DDR_CM33_END	(0x43EFFFFF)
#define CM33_TO_CA55_MASK	(0x0FFFFFFF)
#define CPG_CLKON_1_CLK2_ON_MASK	(0x00040000)

#define CPG_CLKON_1		(0x604)
#define CPG_LP_CM33_CTL1	(0xC1C)
#define CPG_CM33_CTL		(0xC0C)
#define CPG_RST_1		(0x904)
#define CPG_RSTMON_0		(0xA00)
#define CPG_CLKMON_0		(0x800)
#define SYS_MCPU_CFG2		(0x80C)
#define SYS_MCPU_CFG3		(0x810)

#define RSC_TBL_SIZE		(0x1000)

#define CPG_CLKON_0		(0x600)
#define CPG_BUS_10_MSTOP	(0xD24)
#define CPG_RSTMON_1		(0xA04)
#define CPG_LP_CR8_CTL3		(0xC44)
#define CPG_CR8_CONFIG1		(0xC14)
#define CPG_RST_2		(0x908)
#define CPG_CLKMON_1		(0x804)
#define CPG_LP_CR8_CTL4		(0xC48)
#define RESET_CTRL_READY	(1U << 4)
#define RESET_RELEASEREQ	(1U << 3)
#define CR8_CORE0_ITCM_AXI_START	(0x12040000)
#define CR8_CORE1_ITCM_AXI_START	(0x12080000)
#define CR8_CORE_TCM_MAP_SIZE		(0x00040000)
#define CM33_CORE_NUMBER	(0x0)
#define CR8_CORE0_NUMBER	(0x1)
#define CR8_CORE1_NUMBER	(0x2)

struct rz_rproc_pdata {
	struct regmap *cpg_regmap;
	struct regmap *sysc_regmap;
	struct rproc *rproc;
	struct device *dev;
	u32 bootaddr[2];
	u32 core;
};

static int rz_rproc_mem_alloc(struct rproc *rproc,
			      struct rproc_mem_entry *mem)
{
	struct device *dev = rproc->dev.parent;
	void __iomem *va;

	dev_dbg(dev, "map memory: %pa+%zx\n", &mem->dma, mem->len);
	va = devm_ioremap_wc(dev, mem->dma, mem->len);
	if (!va) {
		dev_err(dev, "unable to map memory region: %pa+%zx\n",
			&mem->dma, mem->len);
		return -ENOMEM;
	}

	mem->va = va;

	return 0;
}

static int rz_rproc_mem_release(struct rproc *rproc,
				struct rproc_mem_entry *mem)
{
	struct device *dev = rproc->dev.parent;

	dev_dbg(dev, "unmap memory: %pa\n", &mem->dma);
	devm_iounmap(dev, mem->va);

	return 0;
}

static int rz_proc_cm33_startup(struct rproc *rproc)
{
	struct device *dev = rproc->dev.parent;
	struct rz_rproc_pdata *pdata = rproc->priv;
	uint32_t val;

	regmap_read(pdata->cpg_regmap, CPG_CLKMON_0, &val);
	if ((val & CPG_CLKON_1_CLK2_ON_MASK) != 0) {
		dev_warn(dev, "CM33 remoteproc is NOT supported because CM33 clock is already ON\n");
		return 0;
	}

	regmap_write(pdata->cpg_regmap, CPG_RST_1, 0x00380000);
	do {
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &val);
	} while ((val & 0x000E0000) != 0x000E0000);

	regmap_write(pdata->sysc_regmap, SYS_MCPU_CFG2, pdata->bootaddr[0]);
	regmap_write(pdata->sysc_regmap, SYS_MCPU_CFG3, pdata->bootaddr[1]);

	regmap_write(pdata->cpg_regmap, CPG_CLKON_1, 0x00040004);
	do {
		regmap_read(pdata->cpg_regmap, CPG_CLKMON_0, &val);
	} while ((val & CPG_CLKON_1_CLK2_ON_MASK) == 0);

	regmap_write(pdata->cpg_regmap, CPG_LP_CM33_CTL1, 0x00003100);
	regmap_write(pdata->cpg_regmap, CPG_CM33_CTL, 0x00000001);
	regmap_write(pdata->cpg_regmap, CPG_RST_1, 0x00380008);
	do {
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &val);
	} while ((val & 0x000E0000) != 0x000C0000);

	regmap_write(pdata->cpg_regmap, CPG_RST_1, 0x00380038);
	do {
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &val);
	} while ((val & 0x000E0000) != 0);

	regmap_write(pdata->cpg_regmap, CPG_CM33_CTL, 0x00000000);

	return 0;
}

static int rz_proc_cr8_startup(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	uint32_t val;

	/* Assert MSTOP for CR8 bus before configuration */
	regmap_write(pdata->cpg_regmap, CPG_BUS_10_MSTOP, 0x04000000);

	/* CR8 clock ON */
	regmap_write(pdata->cpg_regmap, CPG_CLKON_0, 0xE000E000);
	regmap_write(pdata->cpg_regmap, CPG_CLKON_1, 0x00030003);
	do {
		regmap_read(pdata->cpg_regmap, CPG_CLKMON_0, &val);
	} while ((val & 0x0003E000) == 0);

	/* Assert all CR8 resets */
	regmap_write(pdata->cpg_regmap, CPG_RST_2, 0x1FFF0000);
	do {
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &val);
	} while ((val & 0xFFF00000) != 0xFFF00000);
	do {
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_1, &val);
	} while ((val & 0x1) != 0x1);

	/* Debug mode config */
	regmap_write(pdata->cpg_regmap, CPG_LP_CR8_CTL3, 0x003F0000);

	/* nCPUHALT = 00b (halt CR8 CPU) */
	regmap_write(pdata->cpg_regmap, CPG_CR8_CONFIG1, 0x00000000);

	/* Release cold reset */
	regmap_write(pdata->cpg_regmap, CPG_RST_2, 0x10001000);
	do {
		regmap_read(pdata->cpg_regmap, CPG_LP_CR8_CTL4, &val);
	} while (!(val & RESET_CTRL_READY));

	/* Trigger reset release sequence */
	regmap_write(pdata->cpg_regmap, CPG_LP_CR8_CTL4, 0x00000020);
	do {
		regmap_read(pdata->cpg_regmap, CPG_LP_CR8_CTL4, &val);
	} while (!(val & RESET_RELEASEREQ));

	/* Release all CR8 resets */
	regmap_write(pdata->cpg_regmap, CPG_RST_2, 0x1FFF1FFF);

	/* Clear RESET_TRIG */
	regmap_write(pdata->cpg_regmap, CPG_LP_CR8_CTL4, 0x00000000);

	return 0;
}

static int rz_rproc_prepare(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	struct device *dev = rproc->dev.parent;
	struct platform_device *pdev = to_platform_device(dev);
	struct device_node *np = dev->of_node;
	struct of_phandle_iterator it;
	struct rproc_mem_entry *mem;
	struct reserved_mem *rmem;
	struct resource *res;
	int index = 0;
	int i;
	u32 da;

	/* Register resources (reg windows) - pa == da on this SoC */
	for (i = 0; i < pdev->num_resources; i++) {
		res = pdev->resource + i;
		da = res->start;

		mem = rproc_mem_entry_init(dev, NULL, res->start,
					   resource_size(res), da,
					   rz_rproc_mem_alloc,
					   rz_rproc_mem_release, res->name);
		if (!mem)
			return -ENOMEM;

		rproc_add_carveout(rproc, mem);
	}

	/* Register associated reserved-memory regions */
	of_phandle_iterator_init(&it, np, "memory-region", NULL, 0);
	while (of_phandle_iterator_next(&it) == 0) {
		rmem = of_reserved_mem_lookup(it.node);
		if (!rmem) {
			dev_err(dev, "unable to acquire memory-region\n");
			return -EINVAL;
		}

		if (rmem->base > U32_MAX)
			return -EINVAL;

		da = rmem->base;

		if (strcmp(it.node->name, "vdev0buffer")) {
			mem = rproc_mem_entry_init(dev, NULL, rmem->base,
						   rmem->size, da,
						   rz_rproc_mem_alloc,
						   rz_rproc_mem_release,
						   it.node->name);
		} else {
			mem = rproc_of_resm_mem_entry_init(dev, index,
							   rmem->size,
							   rmem->base,
							   it.node->name);
		}

		if (!mem)
			return -ENOMEM;

		rproc_add_carveout(rproc, mem);
		index++;
	}

	if (pdata->core == CR8_CORE0_NUMBER || pdata->core == CR8_CORE1_NUMBER)
		return rz_proc_cr8_startup(rproc);

	return 0;
}

static int cr8_startup_and_config(struct rz_rproc_pdata *pdata,
				  struct rproc *rproc,
				  struct device *dev)
{
	int ret;

	ret = rz_proc_cr8_startup(rproc);
	if (ret) {
		dev_err(dev, "CR8 startup failed: %d\n", ret);
		return ret;
	}

	/* nCPUHALT = 11b (run CR8 CPU) */
	ret = regmap_write(pdata->cpg_regmap, CPG_CR8_CONFIG1, 0x00000003);
	if (ret) {
		dev_err(dev, "CR8 config write failed (reg=%#x): %d\n",
			CPG_CR8_CONFIG1, ret);
		return ret;
	}

	return 0;
}

static int rz_rproc_start(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	struct device *dev = rproc->dev.parent;

	switch (pdata->core) {
	case CM33_CORE_NUMBER:
		return rz_proc_cm33_startup(rproc);
	case CR8_CORE0_NUMBER:
	case CR8_CORE1_NUMBER:
		return cr8_startup_and_config(pdata, rproc, dev);
	default:
		dev_err(dev, "Unsupported core id: %d\n", pdata->core);
		return -EOPNOTSUPP;
	}
}

static int rz_rproc_stop(struct rproc *rproc)
{
	struct rz_rproc_pdata *pdata = rproc->priv;
	struct rproc_mem_entry *carveout;
	uint32_t val;

	if (pdata->core == CM33_CORE_NUMBER) {
		regmap_write(pdata->cpg_regmap, CPG_CLKON_1, 0x00040000);
		do {
			regmap_read(pdata->cpg_regmap, CPG_CLKMON_0, &val);
		} while ((val & CPG_CLKON_1_CLK2_ON_MASK) != 0);

		regmap_write(pdata->cpg_regmap, CPG_RST_1, 0x00380000);
		do {
			regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &val);
		} while ((val & 0x000E0000) != 0x000E0000);

		list_for_each_entry(carveout, &rproc->carveouts, node) {
			if (!carveout->va)
				continue;
			memset(carveout->va, 0, carveout->len);
		}
	} else if (pdata->core == CR8_CORE0_NUMBER ||
		   pdata->core == CR8_CORE1_NUMBER) {
		/* CR8 into reset state */
		regmap_write(pdata->cpg_regmap, CPG_RST_2, 0x1FFF0000);

		/* CR8 clock OFF */
		regmap_write(pdata->cpg_regmap, CPG_CLKON_1, 0x00030000);
		regmap_write(pdata->cpg_regmap, CPG_CLKON_0, 0xE0000000);

		/* Clear registered carveouts (keep TCM) */
		list_for_each_entry(carveout, &rproc->carveouts, node) {
			if (!carveout->va)
				continue;
			if (strstr(carveout->name, "tcm"))
				continue;
			memset(carveout->va, 0, carveout->len);
		}
	}

	return 0;
}

static int rz_rproc_attach(struct rproc *rproc)
{
	/* Do nothing */
	return 0;
}

static void rz_rproc_kick(struct rproc *rproc, int vqid)
{
	/* Linux-side RPMsg notify not wired yet (CR8 polls). */
}

static int cm33_to_ca55(u64 *da)
{
	if ((CM33_SRAM_END >= *da) && (*da >= CM33_SRAM_START)) {
		*da = CA55_SRAM_START + (*da & CM33_TO_CA55_MASK);
		return 0;
	} else if ((CM33_DDR_END >= *da) && (*da >= CM33_DDR_START)) {
		*da = CA55_DDR_START + (*da & CM33_TO_CA55_MASK);
		return 0;
	}

	return -EINVAL;
}

static void *rz_rproc_da_to_va(struct rproc *rproc, u64 da, size_t len,
			       bool *is_iomem)
{
	struct device *dev = rproc->dev.parent;
	struct rz_rproc_pdata *pdata = rproc->priv;
	struct rproc_mem_entry *carveout;
	void *ptr = NULL;
	int ret;

	if (pdata->core == CR8_CORE0_NUMBER && da < CR8_CORE_TCM_MAP_SIZE) {
		da = da + CR8_CORE0_ITCM_AXI_START;
	} else if (pdata->core == CR8_CORE1_NUMBER && da < CR8_CORE_TCM_MAP_SIZE) {
		da = da + CR8_CORE1_ITCM_AXI_START;
	} else if (pdata->core == CM33_CORE_NUMBER) {
		if ((CA55_DDR_CM33_END >= da) && (da >= CA55_DDR_CM33_START)) {
			/* trace buffer - keep da */
		} else {
			ret = cm33_to_ca55(&da);
			if (ret) {
				dev_err(dev, "invalid address\n");
				return ptr;
			}
		}
	}

	list_for_each_entry(carveout, &rproc->carveouts, node) {
		int offset = da - carveout->da;

		if (!carveout->va)
			continue;
		if (offset < 0)
			continue;
		if (offset + len > carveout->len)
			continue;

		ptr = carveout->va + offset;
		break;
	}

	return ptr;
}

static int rz_rproc_parse_fw(struct rproc *rproc, const struct firmware *fw)
{
	int ret;

	ret = rproc_elf_load_rsc_table(rproc, fw);
	if (ret)
		dev_warn(&rproc->dev, "no resource table found for this firmware\n");

	return 0;
}

static const struct rproc_ops rz_rproc_ops = {
	.prepare		= rz_rproc_prepare,
	.start			= rz_rproc_start,
	.stop			= rz_rproc_stop,
	.attach			= rz_rproc_attach,
	.kick			= rz_rproc_kick,
	.da_to_va		= rz_rproc_da_to_va,
	.parse_fw		= rz_rproc_parse_fw,
	.find_loaded_rsc_table	= rproc_elf_find_loaded_rsc_table,
	.load			= rproc_elf_load_segments,
	.sanity_check		= rproc_elf_sanity_check,
	.get_boot_addr		= rproc_elf_get_boot_addr,
};

static int rz_rproc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct rz_rproc_pdata *pdata;
	struct rproc *rproc;
	uint32_t val;
	int ret;

	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	rproc = devm_rproc_alloc(dev, np->name, &rz_rproc_ops, NULL,
				 sizeof(*pdata));
	if (!rproc)
		return -ENOMEM;

	pdata->cpg_regmap = syscon_regmap_lookup_by_phandle(np, "renesas,rz-cpg");
	if (IS_ERR(pdata->cpg_regmap)) {
		ret = PTR_ERR(pdata->cpg_regmap);
		dev_err(dev, "failed to lookup cpg regmap\n");
		return ret;
	}

	pdata->sysc_regmap = syscon_regmap_lookup_by_phandle(np, "renesas,rz-sysc");
	if (IS_ERR(pdata->sysc_regmap)) {
		ret = PTR_ERR(pdata->sysc_regmap);
		dev_err(dev, "failed to lookup sysc regmap\n");
		return ret;
	}

	of_property_read_u32_index(np, "renesas,rz-core", 0, &pdata->core);

	/*
	 * NOTE: the upstream driver mandatorily acquires 13 cr8 reset handles here
	 * and fails probe if any is missing. The board cpg clock driver has no cr8
	 * reset/clock entries, and CR8 bring-up uses CPG regmap pokes directly (the
	 * handles were never asserted), so reset acquisition is intentionally omitted.
	 */

	rproc->priv = pdata;
	pdata->rproc = rproc;
	pdata->dev = dev;
	rproc->auto_boot = of_get_property(np, "renesas,rz-autoboot", NULL) ?
			   true : false;

	pm_runtime_enable(dev);

	/*
	 * Detached-state autodetect uses CM33 reset-monitor bits (0x000E0000), so it
	 * is only valid for CM33. For CR8 we always register STOPPED and use LOAD mode
	 * (echo start + firmware reload) - the debug boot-flow leaves CR8 in reset.
	 */
	if (pdata->core == CM33_CORE_NUMBER) {
		regmap_read(pdata->cpg_regmap, CPG_RSTMON_0, &val);
		if (!(val & 0x000E0000)) {
			struct resource_table *rsc_table = NULL;
			uint32_t rsc_pa;
			void __iomem *rsc_va;

			rproc->state = RPROC_DETACHED;
			pm_runtime_get_sync(dev);

			if (of_property_read_u32_index(np, "renesas,rz-rsctbl", 0,
						       &rsc_pa)) {
				dev_warn(dev, "detached processor's firmware has no resource table\n");
				goto rproc_prepare;
			}

			rsc_va = devm_ioremap_wc(dev, rsc_pa, RSC_TBL_SIZE);
			if (!rsc_va) {
				dev_err(dev, "unable to map rsc table: %pa+%d\n",
					&rsc_pa, RSC_TBL_SIZE);
				goto rproc_prepare;
			}

			rsc_table = (struct resource_table *)rsc_va;
			if (rsc_table->ver != 1) {
				devm_iounmap(dev, rsc_va);
				dev_warn(dev, "detached processor's firmware has no resource table\n");
			} else {
				rproc->table_ptr = rsc_table;
				rproc->table_sz = RSC_TBL_SIZE;
			}

rproc_prepare:
			rz_rproc_prepare(rproc);
		}
	}

	platform_set_drvdata(pdev, rproc);

	ret = rproc_add(rproc);
	if (ret) {
		dev_err(dev, "failed to register rproc\n");
		goto error;
	}

	dev_info(dev, "cr8 rproc probed (core=%u, state=%d)\n", pdata->core,
		 rproc->state);

	return 0;

error:
	rproc_free(rproc);
	pm_runtime_disable(dev);

	return ret;
}

static int rz_rproc_remove(struct platform_device *pdev)
{
	struct rproc *rproc = platform_get_drvdata(pdev);

	rproc_del(rproc);
	rproc_free(rproc);
	pm_runtime_disable(&pdev->dev);

	return 0;
}

static const struct of_device_id rz_cr8_rproc_of_match[] = {
	{ .compatible = "renesas,rz-cr8", },
	{ /* end of list */ },
};
MODULE_DEVICE_TABLE(of, rz_cr8_rproc_of_match);

static struct platform_driver rz_cr8_rproc_driver = {
	.probe	= rz_rproc_probe,
	.remove = rz_rproc_remove,
	.driver = {
		.name = "rz_cr8_rproc",
		.of_match_table = rz_cr8_rproc_of_match,
	},
};
module_platform_driver(rz_cr8_rproc_driver);

MODULE_DESCRIPTION("Renesas RZ/V2H CR8 remoteproc (debug, out-of-tree)");
MODULE_LICENSE("GPL v2");
