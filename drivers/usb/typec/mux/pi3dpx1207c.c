// SPDX-License-Identifier: GPL-2.0-only
/* Diodes PI3DPX1207C USB 3 / DisplayPort redriver */

#include <drm/bridge/aux-bridge.h>

#include <linux/device-id/of.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_graph.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>

struct pi3dpx1207c {
	struct i2c_client *client;
	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	struct typec_switch *phy_sw;
	struct typec_mux *phy_mux;
	struct mutex lock;
	enum typec_orientation orientation;
	unsigned long mode;
};

/* The FydeTab rkr3 driver sends one nine-byte image, not register pairs. */
static int pi3dpx1207c_write(struct pi3dpx1207c *pi,
			    enum typec_orientation orientation, unsigned long mode)
{
	u8 data[] = { 0x13, 0x11, 0x20, 0, 0x00, 0xa7, 0xa7, 0xa7, 0xa7 };
	bool reverse = orientation == TYPEC_ORIENTATION_REVERSE;
	int ret;

	if (orientation == TYPEC_ORIENTATION_NONE)
		return 0;

	switch (mode) {
	case TYPEC_DP_STATE_C:
	case TYPEC_DP_STATE_E:
		/* rkr3 uses the same four-lane image in both orientations. */
		data[3] = 0x22;
		break;
	case TYPEC_DP_STATE_D:
		data[3] = reverse ? 0x82 : 0x62;
		break;
	default:
		/* Restore USB routing when leaving DP, as on rkr3. */
		data[3] = reverse ? 0x52 : 0x42;
		break;
	}

	ret = i2c_master_send(pi->client, (const char *)data, sizeof(data));
	if (ret < 0)
		return ret;

	return ret == sizeof(data) ? 0 : -EIO;
}

static int pi3dpx1207c_switch_set(struct typec_switch_dev *sw,
				 enum typec_orientation orientation)
{
	struct pi3dpx1207c *pi = typec_switch_get_drvdata(sw);
	int ret;

	guard(mutex)(&pi->lock);
	ret = typec_switch_set(pi->phy_sw, orientation);
	if (ret)
		return ret;

	if (orientation == TYPEC_ORIENTATION_NONE)
		pi->mode = TYPEC_STATE_USB;
	pi->orientation = orientation;

	return pi3dpx1207c_write(pi, orientation, pi->mode);
}

static int pi3dpx1207c_mux_set(struct typec_mux_dev *mux,
			      struct typec_mux_state *state)
{
	struct pi3dpx1207c *pi = typec_mux_get_drvdata(mux);
	unsigned long mode = state->mode;
	int ret;

	/* Non-modal USB states share numeric values with DP assignments. */
	if (!state->alt || mode < TYPEC_STATE_MODAL)
		mode = TYPEC_STATE_USB;
	else if (state->alt->svid != USB_TYPEC_DP_SID ||
		 (mode != TYPEC_DP_STATE_C && mode != TYPEC_DP_STATE_D &&
		  mode != TYPEC_DP_STATE_E))
		return -EOPNOTSUPP;

	guard(mutex)(&pi->lock);
	ret = pi3dpx1207c_write(pi, pi->orientation, mode);
	if (ret)
		return ret;

	pi->mode = mode;
	return typec_mux_set(pi->phy_mux, state);
}

/* A direct SBU link already puts the PHY in the connector's switch list. */
static bool pi3dpx1207c_direct_phy(struct device *dev)
{
	struct device_node *connector, *phy, *sbu;
	bool direct;

	connector = of_graph_get_remote_node(dev->of_node, 0, 0);
	if (!connector)
		return false;
	phy = of_graph_get_remote_node(dev->of_node, 1, 0);
	sbu = of_graph_get_remote_node(connector, 2, 0);
	direct = phy && phy == sbu;
	of_node_put(sbu);
	of_node_put(phy);
	of_node_put(connector);

	return direct;
}

static int pi3dpx1207c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_switch_desc sw = { };
	struct typec_mux_desc mux = { };
	struct pi3dpx1207c *pi;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	pi = devm_kzalloc(dev, sizeof(*pi), GFP_KERNEL);
	if (!pi)
		return -ENOMEM;

	pi->client = client;
	pi->mode = TYPEC_STATE_USB;
	mutex_init(&pi->lock);
	i2c_set_clientdata(client, pi);

	if (!pi3dpx1207c_direct_phy(dev)) {
		pi->phy_sw = fwnode_typec_switch_get(dev_fwnode(dev));
		if (IS_ERR(pi->phy_sw))
			return dev_err_probe(dev, PTR_ERR(pi->phy_sw), "PHY switch unavailable\n");

		pi->phy_mux = fwnode_typec_mux_get(dev_fwnode(dev));
		if (IS_ERR(pi->phy_mux)) {
			ret = dev_err_probe(dev, PTR_ERR(pi->phy_mux), "PHY mux unavailable\n");
			goto put_switch;
		}
	}

	ret = drm_aux_bridge_register(dev);
	if (ret)
		goto put_mux;

	sw.fwnode = dev_fwnode(dev);
	sw.drvdata = pi;
	sw.set = pi3dpx1207c_switch_set;
	pi->sw = typec_switch_register(dev, &sw);
	if (IS_ERR(pi->sw)) {
		ret = PTR_ERR(pi->sw);
		goto put_mux;
	}

	mux.fwnode = dev_fwnode(dev);
	mux.drvdata = pi;
	mux.set = pi3dpx1207c_mux_set;
	pi->mux = typec_mux_register(dev, &mux);
	if (IS_ERR(pi->mux)) {
		ret = PTR_ERR(pi->mux);
		goto unregister_switch;
	}

	return 0;

unregister_switch:
	typec_switch_unregister(pi->sw);
put_mux:
	typec_mux_put(pi->phy_mux);
put_switch:
	typec_switch_put(pi->phy_sw);
	return ret;
}

static void pi3dpx1207c_remove(struct i2c_client *client)
{
	struct pi3dpx1207c *pi = i2c_get_clientdata(client);

	typec_mux_unregister(pi->mux);
	typec_switch_unregister(pi->sw);
	typec_mux_put(pi->phy_mux);
	typec_switch_put(pi->phy_sw);
}

static const struct of_device_id pi3dpx1207c_of_match[] = {
	{ .compatible = "diodes,pi3dpx1207c" },
	{ }
};
MODULE_DEVICE_TABLE(of, pi3dpx1207c_of_match);

static struct i2c_driver pi3dpx1207c_driver = {
	.driver = {
		.name = "pi3dpx1207c",
		.of_match_table = pi3dpx1207c_of_match,
	},
	.probe = pi3dpx1207c_probe,
	.remove = pi3dpx1207c_remove,
};
module_i2c_driver(pi3dpx1207c_driver);

MODULE_DESCRIPTION("Diodes PI3DPX1207C USB Type-C redriver");
MODULE_LICENSE("GPL");
