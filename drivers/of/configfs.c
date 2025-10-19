// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Configfs entries for device-tree
 *
 * Copyright (C) 2013 - Pantelis Antoniou <panto@antoniou-consulting.com>
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version
 * 2 of the License, or (at your option) any later version.
 */
#include <linux/configfs.h>
#include <linux/firmware.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

struct cfs_overlay_item {
	struct config_item	item;
	struct mutex		lock; /* Serializes all attributes of this item. */
	char			path[PATH_MAX];
	int			ov_id;
	bool			remove_required;
	void			*dtbo;
	size_t			dtbo_size;
};

static inline struct cfs_overlay_item *to_cfs_overlay_item(
		struct config_item *item)
{
	return item ? container_of(item, struct cfs_overlay_item, item) : NULL;
}

/* Called with the item locked and a configfs dependency held. */
static int cfs_overlay_remove(struct cfs_overlay_item *overlay)
{
	int err;

	err = of_overlay_remove(&overlay->ov_id);
	/* A post-remove notifier can fail after the changeset is gone. */
	if (!overlay->ov_id) {
		overlay->remove_required = false;
		configfs_undepend_item_unlocked(&overlay->item);
	}

	return err;
}

static int cfs_overlay_apply(struct cfs_overlay_item *overlay,
			     const void *data, size_t size)
{
	struct config_item *item = &overlay->item;
	int err, ret;

	if (size > U32_MAX)
		return -EFBIG;

	/* Pin before applying: neither drop_item nor release can veto rmdir. */
	err = configfs_depend_item_unlocked(item->ci_group->cg_subsys, item);
	if (err)
		return err;

	err = of_overlay_fdt_apply(data, size, &overlay->ov_id, NULL);
	if (!err)
		return 0;

	/* Even a failed application can leave a changeset to remove. */
	if (overlay->ov_id) {
		overlay->remove_required = true;
		ret = cfs_overlay_remove(overlay);
		if (ret)
			pr_err("OF: overlay %s: rollback failed: %d\n",
			       config_item_name(item), ret);
	} else {
		configfs_undepend_item_unlocked(item);
	}

	return err;
}

static ssize_t cfs_overlay_item_path_show(struct config_item *item, char *page)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);

	guard(mutex)(&overlay->lock);
	return sysfs_emit(page, "%s\n", overlay->path);
}

static ssize_t cfs_overlay_item_path_store(struct config_item *item,
					   const char *page, size_t count)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);
	const struct firmware *fw;
	size_t len = count;
	int err;

	guard(mutex)(&overlay->lock);
	/* if it's set do not allow changes */
	if (overlay->path[0] || overlay->dtbo)
		return -EPERM;

	/* strip trailing newlines */
	while (len && page[len - 1] == '\n')
		len--;
	if (!len || memchr(page, '\0', len))
		return -EINVAL;
	if (len > sizeof(overlay->path) - 2)
		return -ENAMETOOLONG;

	/* copy to path buffer (and make sure it's always zero terminated */
	memcpy(overlay->path, page, len);
	overlay->path[len] = '\0';

	err = request_firmware(&fw, overlay->path, NULL);
	if (!err) {
		err = cfs_overlay_apply(overlay, fw->data, fw->size);
		release_firmware(fw);
	}
	if (err) {
		if (!overlay->ov_id)
			overlay->path[0] = '\0';
		return err;
	}

	return count;
}

static ssize_t cfs_overlay_item_status_show(struct config_item *item,
		char *page)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);

	guard(mutex)(&overlay->lock);
	if (overlay->remove_required)
		return sysfs_emit(page, "remove-required\n");

	return sysfs_emit(page, "%s\n", overlay->ov_id ? "applied" : "unapplied");
}

static ssize_t cfs_overlay_item_remove_store(struct config_item *item,
					     const char *page, size_t count)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);
	int err;

	if (!sysfs_streq(page, "1") || memchr(page, '\0', count))
		return -EINVAL;

	guard(mutex)(&overlay->lock);
	if (!overlay->ov_id)
		return -ENOENT;

	err = cfs_overlay_remove(overlay);
	if (err)
		return err;

	return count;
}

CONFIGFS_ATTR(cfs_overlay_item_, path);
CONFIGFS_ATTR_RO(cfs_overlay_item_, status);
CONFIGFS_ATTR_WO(cfs_overlay_item_, remove);

static struct configfs_attribute *cfs_overlay_attrs[] = {
	&cfs_overlay_item_attr_path,
	&cfs_overlay_item_attr_status,
	&cfs_overlay_item_attr_remove,
	NULL,
};

static ssize_t cfs_overlay_item_dtbo_read(struct config_item *item,
		void *buf, size_t max_count)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);

	guard(mutex)(&overlay->lock);

	if (overlay->dtbo == NULL)
		return 0;

	/* copy if buffer provided */
	if (buf != NULL) {
		/* the buffer must be large enough */
		if (overlay->dtbo_size > max_count)
			return -ENOSPC;

		memcpy(buf, overlay->dtbo, overlay->dtbo_size);
	}

	return overlay->dtbo_size;
}

static ssize_t cfs_overlay_item_dtbo_write(struct config_item *item,
		const void *buf, size_t count)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);
	int err;

	guard(mutex)(&overlay->lock);
	/* if it's set do not allow changes */
	if (overlay->path[0] || overlay->dtbo)
		return -EPERM;
	if (!count)
		return -EINVAL;

	/* copy the contents */
	overlay->dtbo = kvmemdup(buf, count, GFP_KERNEL);
	if (overlay->dtbo == NULL)
		return -ENOMEM;

	overlay->dtbo_size = count;

	err = cfs_overlay_apply(overlay, overlay->dtbo, count);
	if (err) {
		if (!overlay->ov_id) {
			kvfree(overlay->dtbo);
			overlay->dtbo = NULL;
			overlay->dtbo_size = 0;
		}
		return err;
	}

	return count;
}

CONFIGFS_BIN_ATTR(cfs_overlay_item_, dtbo, NULL, SZ_1M);

static const struct configfs_bin_attribute * const cfs_overlay_bin_attrs[] = {
	&cfs_overlay_item_attr_dtbo,
	NULL,
};

static void cfs_overlay_release(struct config_item *item)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);

	/* kfree with NULL is safe, as is kvfree for a missing upload. */
	kvfree(overlay->dtbo);
	mutex_destroy(&overlay->lock);
	kfree(overlay);
}

static struct configfs_item_operations cfs_overlay_item_ops = {
	.release	= cfs_overlay_release,
};

static struct config_item_type cfs_overlay_type = {
	.ct_item_ops	= &cfs_overlay_item_ops,
	.ct_attrs	= cfs_overlay_attrs,
	.ct_bin_attrs	= cfs_overlay_bin_attrs,
	.ct_owner	= THIS_MODULE,
};

static struct config_item *cfs_overlay_group_make_item(
		struct config_group *group, const char *name)
{
	struct cfs_overlay_item *overlay;

	overlay = kzalloc_obj(*overlay);
	if (!overlay)
		return ERR_PTR(-ENOMEM);

	mutex_init(&overlay->lock);
	config_item_init_type_name(&overlay->item, name, &cfs_overlay_type);
	return &overlay->item;
}

static void cfs_overlay_group_drop_item(struct config_group *group,
		struct config_item *item)
{
	struct cfs_overlay_item *overlay = to_cfs_overlay_item(item);

	config_item_put(&overlay->item);
}

static struct configfs_group_operations overlays_ops = {
	.make_item	= cfs_overlay_group_make_item,
	.drop_item	= cfs_overlay_group_drop_item,
};

static struct config_item_type overlays_type = {
	.ct_group_ops   = &overlays_ops,
	.ct_owner       = THIS_MODULE,
};

static struct configfs_group_operations of_cfs_ops = {
	/* empty - we don't allow anything to be created */
};

static struct config_item_type of_cfs_type = {
	.ct_group_ops   = &of_cfs_ops,
	.ct_owner       = THIS_MODULE,
};

static struct config_group of_cfs_overlay_group;

static struct configfs_subsystem of_cfs_subsys = {
	.su_group = {
		.cg_item = {
			.ci_namebuf = "device-tree",
			.ci_type = &of_cfs_type,
		},
	},
	.su_mutex = __MUTEX_INITIALIZER(of_cfs_subsys.su_mutex),
};

static int __init of_cfs_init(void)
{
	int ret;

	config_group_init(&of_cfs_subsys.su_group);
	config_group_init_type_name(&of_cfs_overlay_group, "overlays",
			&overlays_type);
	configfs_add_default_group(&of_cfs_overlay_group,
			&of_cfs_subsys.su_group);

	ret = configfs_register_subsystem(&of_cfs_subsys);
	if (ret)
		pr_err("OF: failed to register configfs subsystem: %d\n", ret);

	return ret;
}
late_initcall(of_cfs_init);
