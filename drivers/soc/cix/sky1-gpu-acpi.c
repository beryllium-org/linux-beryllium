// SPDX-License-Identifier: GPL-2.0-only
/* Correct the Sky1 GPU's DMA attributes before platform enumeration. */

#include <linux/acpi.h>
#include <linux/init.h>

static int sky1_gpu_attach(struct acpi_device *adev,
			   const struct acpi_device_id *id)
{
	/*
	 * The firmware advertises _CCA = 1, but Sky1's ACE-Lite bus mode
	 * does not make Panthor's GPU-local mappings CPU coherent. Keep DMA
	 * cache maintenance enabled for buffers and page-table updates.
	 */
	if (adev->flags.coherent_dma) {
		adev->flags.coherent_dma = 0;
		dev_info(&adev->dev, "overriding GPU _CCA for non-coherent DMA\n");
	}

	/* Leave the device for normal platform enumeration. */
	return 0;
}

static const struct acpi_device_id sky1_gpu_ids[] = {
	{ "CIXH5000" },
	{ }
};

static struct acpi_scan_handler sky1_gpu_handler = {
	.ids = sky1_gpu_ids,
	.attach = sky1_gpu_attach,
};

static const struct acpi_platform_list sky1_platforms[] __initconst = {
	{ .oem_id = "CIXTEK", .oem_table_id = "SKY1EDK2",
	  .table = ACPI_SIG_MCFG, .pred = all_versions },
	{ }
};

static int __init sky1_gpu_acpi_init(void)
{
	if (acpi_match_platform_list(sky1_platforms) < 0)
		return 0;

	return acpi_scan_add_handler(&sky1_gpu_handler);
}
arch_initcall(sky1_gpu_acpi_init);