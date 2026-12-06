// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Driver for Novatek NT11205 i2c touchscreen controller as found
 * on the Acer Iconia One 7 B1-750 tablet.
 *
 * Copyright (c) 2023 Hans de Goede <hdegoede@redhat.com>
 */

#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/module.h>
#include <linux/pm_wakeup.h>
#include <linux/unaligned.h>

#define NVT_TS_TOUCH_START		0x00
#define NVT_TS_TOUCH_SIZE		6

#define NVT_TS_PARAMETERS_START		0x78
/* These are offsets from NVT_TS_PARAMETERS_START */
#define NVT_TS_PARAMS_WIDTH		0x04
#define NVT_TS_PARAMS_HEIGHT		0x06
#define NVT_TS_PARAMS_MAX_TOUCH		0x09
#define NVT_TS_PARAMS_MAX_BUTTONS	0x0a
#define NVT_TS_PARAMS_IRQ_TYPE		0x0b
#define NVT_TS_PARAMS_CHIP_ID		0x0e
#define NVT_TS_PARAMS_SIZE		0x0f

#define NVT_TS_MAX_TOUCHES		10
#define NVT_TS_MAX_SIZE			4096

#define NVT_TS_TOUCH_INVALID		0xff
#define NVT_TS_TOUCH_SLOT_SHIFT		3
#define NVT_TS_TOUCH_TYPE_MASK		GENMASK(2, 0)
#define NVT_TS_TOUCH_NEW		1
#define NVT_TS_TOUCH_UPDATE		2
#define NVT_TS_TOUCH_RELEASE		3

#define NVT_TS_HOST_CMD			0x50
#define NVT_TS_CMD_GESTURE_MODE		0x13

/*
 * In gesture mode the first byte of a report holds the gesture id where a
 * touch report has the slot; id 30 is a function page with the gesture id
 * in the third byte.
 */
#define NVT_TS_GESTURE_DOUBLE_TAP	15
#define NVT_TS_GESTURE_FUNCPAGE		30
#define NVT_TS_FUNCPAGE_GESTURE		1

static const int nvt_ts_irq_type[4] = {
	IRQF_TRIGGER_RISING,
	IRQF_TRIGGER_FALLING,
	IRQF_TRIGGER_LOW,
	IRQF_TRIGGER_HIGH
};

struct nvt_ts_i2c_chip_data {
	u8 chip_id;
};

struct nvt_ts_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data regulators[2];
	struct touchscreen_properties prop;
	int max_touches;
	u8 buf[NVT_TS_TOUCH_SIZE * NVT_TS_MAX_TOUCHES];
	/*
	 * Sometimes Novatek touchscreen is paired together with Novatek panel,
	 * and they need to be powered together in sync.
	 */
	struct drm_panel_follower panel_follower;
	bool is_panel_follower;
	bool running;
	/*
	 * In panel follower mode with wakeup enabled, the controller is left
	 * in its wakeup gesture mode while the panel is off: it reports a
	 * double tap as KEY_POWER, which the desktop takes as a request to
	 * turn the display on.
	 */
	bool gesture_mode;
	bool gesture_irq_disabled;	/* in system sleep, see nvt_ts_suspend() */
};

static int nvt_ts_read_data(struct i2c_client *client, u8 reg, u8 *data, int count)
{
	struct i2c_msg msg[2] = {
		{
			.addr = client->addr,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = count,
			.buf = data,
		}
	};
	int ret;

	ret = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
	if (ret != ARRAY_SIZE(msg)) {
		dev_err(&client->dev, "Error reading from 0x%02x: %d\n", reg, ret);
		return (ret < 0) ? ret : -EIO;
	}

	return 0;
}

static int nvt_ts_write_cmd(struct i2c_client *client, u8 cmd)
{
	u8 buf[2] = { NVT_TS_HOST_CMD, cmd };
	int ret;

	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret != sizeof(buf)) {
		dev_err(&client->dev, "Error writing command 0x%02x: %d\n", cmd, ret);
		return (ret < 0) ? ret : -EIO;
	}

	return 0;
}

static void nvt_ts_report_gesture(struct nvt_ts_data *data)
{
	struct device *dev = &data->client->dev;
	u8 *buf = data->buf;
	int error, id;

	error = nvt_ts_read_data(data->client, NVT_TS_TOUCH_START, buf,
				 data->max_touches * NVT_TS_TOUCH_SIZE);
	if (error)
		return;

	id = buf[0] >> NVT_TS_TOUCH_SLOT_SHIFT;
	if (id == NVT_TS_GESTURE_FUNCPAGE && buf[1] == NVT_TS_FUNCPAGE_GESTURE)
		id = buf[2];

	if (id != NVT_TS_GESTURE_DOUBLE_TAP) {
		dev_dbg(dev, "ignoring gesture %d\n", id);
		return;
	}

	if (!device_may_wakeup(dev))
		return;

	/* Also aborts a system suspend in progress */
	pm_wakeup_event(dev, 0);

	input_report_key(data->input, KEY_POWER, 1);
	input_sync(data->input);
	input_report_key(data->input, KEY_POWER, 0);
	input_sync(data->input);
}

static irqreturn_t nvt_ts_irq(int irq, void *dev_id)
{
	struct nvt_ts_data *data = dev_id;
	struct device *dev = &data->client->dev;
	int i, error, slot, x, y;
	bool active;
	u8 *touch;

	if (!data->input)
		return IRQ_HANDLED;

	if (data->gesture_mode) {
		nvt_ts_report_gesture(data);
		return IRQ_HANDLED;
	}

	error = nvt_ts_read_data(data->client, NVT_TS_TOUCH_START, data->buf,
				 data->max_touches * NVT_TS_TOUCH_SIZE);
	if (error)
		return IRQ_HANDLED;

	for (i = 0; i < data->max_touches; i++) {
		touch = &data->buf[i * NVT_TS_TOUCH_SIZE];

		if (touch[0] == NVT_TS_TOUCH_INVALID)
			continue;

		slot = touch[0] >> NVT_TS_TOUCH_SLOT_SHIFT;
		if (slot < 1 || slot > data->max_touches) {
			dev_warn_once(dev, "slot %d out of range, ignoring\n", slot);
			continue;
		}

		switch (touch[0] & NVT_TS_TOUCH_TYPE_MASK) {
		case NVT_TS_TOUCH_NEW:
		case NVT_TS_TOUCH_UPDATE:
			active = true;
			break;
		case NVT_TS_TOUCH_RELEASE:
			active = false;
			break;
		default:
			dev_warn(dev, "slot %d unknown state %d\n", slot, touch[0] & 7);
			continue;
		}

		slot--;
		x = (touch[1] << 4) | (touch[3] >> 4);
		y = (touch[2] << 4) | (touch[3] & 0x0f);

		input_mt_slot(data->input, slot);
		input_mt_report_slot_state(data->input, MT_TOOL_FINGER, active);
		touchscreen_report_pos(data->input, &data->prop, x, y, true);
	}

	input_mt_sync_frame(data->input);
	input_sync(data->input);

	return IRQ_HANDLED;
}

static int nvt_ts_start(struct input_dev *dev)
{
	struct nvt_ts_data *data = input_get_drvdata(dev);
	int error;

	if (data->running)
		return 0;

	error = regulator_bulk_enable(ARRAY_SIZE(data->regulators), data->regulators);
	if (error) {
		dev_err(&data->client->dev, "failed to enable regulators\n");
		return error;
	}

	enable_irq(data->client->irq);
	gpiod_set_value_cansleep(data->reset_gpio, 0);
	msleep(100); // TODO: is it really needed? probably

	data->running = true;
	return 0;
}

static void nvt_ts_stop(struct input_dev *dev)
{
	struct nvt_ts_data *data = input_get_drvdata(dev);

	if (!data->running)
		return;

	disable_irq(data->client->irq);
	data->gesture_mode = false;
	gpiod_set_value_cansleep(data->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(data->regulators), data->regulators);

	data->running = false;
}

/*
 * Called with input->mutex held before the panel is turned off. Returns true
 * if the controller is in its wakeup gesture mode and needs the panel to keep
 * it powered.
 */
static bool nvt_ts_enter_gesture_mode(struct nvt_ts_data *data)
{
	struct i2c_client *client = data->client;
	int error;

	if (!data->running || !device_may_wakeup(&client->dev))
		return false;

	disable_irq(client->irq);

	error = nvt_ts_write_cmd(client, NVT_TS_CMD_GESTURE_MODE);
	if (!error) {
		data->gesture_mode = true;
		/* Release the contacts of the last report */
		input_mt_sync_frame(data->input);
		input_sync(data->input);
	}

	enable_irq(client->irq);

	return data->gesture_mode;
}

static int nvt_ts_suspend(struct device *dev)
{
	struct nvt_ts_data *data = i2c_get_clientdata(to_i2c_client(dev));

	if (data->is_panel_follower) {
		if (!data->input)
			return 0;

		guard(mutex)(&data->input->mutex);

		/*
		 * The panel is off. In gesture mode the interrupt stays a
		 * wakeup source (wakeup-source in DT, armed by the PM core);
		 * a gesture that wakes the system is handled when the
		 * interrupt is enabled again in nvt_ts_resume(), after the
		 * i2c bus has resumed.
		 */
		if (data->gesture_mode) {
			disable_irq(data->client->irq);
			data->gesture_irq_disabled = true;
		}

		return 0;
	}

	guard(mutex)(&data->input->mutex);

	if (input_device_enabled(data->input))
		nvt_ts_stop(data->input);

	return 0;
}

static int nvt_ts_resume(struct device *dev)
{
	struct nvt_ts_data *data = i2c_get_clientdata(to_i2c_client(dev));

	if (data->is_panel_follower) {
		if (!data->input)
			return 0;

		guard(mutex)(&data->input->mutex);

		if (data->gesture_irq_disabled) {
			data->gesture_irq_disabled = false;
			enable_irq(data->client->irq);
		}

		return 0;
	}

	guard(mutex)(&data->input->mutex);

	if (input_device_enabled(data->input))
		nvt_ts_start(data->input);

	return 0;
}

static int nvt_ts_initial_power_on_and_register_inputdev(struct nvt_ts_data *data)
{
	struct device *dev = &data->client->dev;
	int error, width, height, irq_type;
	const struct nvt_ts_i2c_chip_data *chip;
	struct input_dev *input;

	chip = device_get_match_data(dev);
	if (!chip)
		return -EINVAL;

	/*
	 * VCC is the analog voltage supply
	 * IOVCC is the digital voltage supply
	 */
	data->regulators[0].supply = "vcc";
	data->regulators[1].supply = "iovcc";
	error = devm_regulator_bulk_get(dev, ARRAY_SIZE(data->regulators), data->regulators);
	if (error) {
		dev_err(dev, "cannot get regulators: %d\n", error);
		return error;
	}

	error = regulator_bulk_enable(ARRAY_SIZE(data->regulators), data->regulators);
	if (error) {
		dev_err(dev, "failed to enable regulators: %d\n", error);
		return error;
	}

	data->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	error = PTR_ERR_OR_ZERO(data->reset_gpio);
	if (error) {
		regulator_bulk_disable(ARRAY_SIZE(data->regulators), data->regulators);
		dev_err(dev, "failed to request reset GPIO: %d\n", error);
		return error;
	}

	/* Wait for controller to come out of reset before params read */
	msleep(100);
	error = nvt_ts_read_data(data->client, NVT_TS_PARAMETERS_START,
				 data->buf, NVT_TS_PARAMS_SIZE);
	gpiod_set_value_cansleep(data->reset_gpio, 1); /* Put back in reset */
	regulator_bulk_disable(ARRAY_SIZE(data->regulators), data->regulators);
	if (error)
		return error;

	width  = get_unaligned_be16(&data->buf[NVT_TS_PARAMS_WIDTH]);
	height = get_unaligned_be16(&data->buf[NVT_TS_PARAMS_HEIGHT]);
	data->max_touches = data->buf[NVT_TS_PARAMS_MAX_TOUCH];
	irq_type = data->buf[NVT_TS_PARAMS_IRQ_TYPE];

	if (width > NVT_TS_MAX_SIZE || height >= NVT_TS_MAX_SIZE ||
	    data->max_touches > NVT_TS_MAX_TOUCHES ||
	    irq_type >= ARRAY_SIZE(nvt_ts_irq_type) ||
	    data->buf[NVT_TS_PARAMS_CHIP_ID] != chip->chip_id) {
		dev_err(dev, "Unsupported touchscreen parameters: %*ph\n",
			NVT_TS_PARAMS_SIZE, data->buf);
		return -EIO;
	}

	dev_dbg(dev, "Detected %dx%d touchscreen with %d max touches\n",
		width, height, data->max_touches);

	if (data->buf[NVT_TS_PARAMS_MAX_BUTTONS])
		dev_warn(dev, "Touchscreen buttons are not supported\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = data->client->name;
	input->id.bustype = BUS_I2C;
	input->open = nvt_ts_start;
	input->close = nvt_ts_stop;

	if (data->is_panel_follower && device_can_wakeup(dev))
		input_set_capability(input, EV_KEY, KEY_POWER);

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, width - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, height - 1, 0, 0);
	touchscreen_parse_properties(input, true, &data->prop);

	error = input_mt_init_slots(input, data->max_touches,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;

	data->input = input;
	input_set_drvdata(input, data);

	error = devm_request_threaded_irq(dev, data->client->irq, NULL,
					  nvt_ts_irq,
					  IRQF_ONESHOT | IRQF_NO_AUTOEN |
						nvt_ts_irq_type[irq_type],
					  data->client->name, data);
	if (error) {
		dev_err(dev, "failed to request irq: %d\n", error);
		return error;
	}

	error = input_register_device(input);
	if (error) {
		dev_err(dev, "failed to register input device: %d\n", error);
		return error;
	}

	return 0;
}

static int on_novatek_panel_prepared(struct drm_panel_follower *follower)
{
	struct nvt_ts_data *data = container_of(follower, struct nvt_ts_data, panel_follower);
	int ret;

	/* Is this the first power on? */
	if (!data->input) {
		ret = nvt_ts_initial_power_on_and_register_inputdev(data);
		if (ret)
			return ret;
	}

	guard(mutex)(&data->input->mutex);

	/* The panel has reset the controller, it is back in normal mode */
	if (data->gesture_mode) {
		disable_irq(data->client->irq);
		data->gesture_mode = false;
		enable_irq(data->client->irq);
		return 0;
	}

	if (input_device_enabled(data->input))
		nvt_ts_start(data->input);

	return 0;
}

static int on_novatek_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct nvt_ts_data *data = container_of(follower, struct nvt_ts_data, panel_follower);

	follower->keep_powered = false;

	/* The first power on failed */
	if (!data->input)
		return 0;

	guard(mutex)(&data->input->mutex);

	follower->keep_powered = nvt_ts_enter_gesture_mode(data);
	if (!follower->keep_powered)
		nvt_ts_stop(data->input);

	return 0;
}

static const struct drm_panel_follower_funcs nvt_ts_follower_funcs = {
	.panel_prepared = on_novatek_panel_prepared,
	.panel_unpreparing = on_novatek_panel_unpreparing,
};

static DEFINE_SIMPLE_DEV_PM_OPS(nvt_ts_pm_ops, nvt_ts_suspend, nvt_ts_resume);

static int nvt_ts_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nvt_ts_data *data;
	int error;

	if (!client->irq) {
		dev_err(dev, "Error no irq specified\n");
		return -EINVAL;
	}

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	i2c_set_clientdata(client, data);

	/* check if "panel = <&...>" is set in DT */
	if (drm_is_panel_follower(dev)) {
		/* register self as follower */
		dev_info(dev, "probing in follower mode\n"); // REMOVEME
		data->is_panel_follower = true;
		data->panel_follower.funcs = &nvt_ts_follower_funcs;
		error = drm_panel_add_follower(dev, &data->panel_follower);
		if (error)
			return dev_err_probe(dev, error, "failed to follow the panel\n");
		/*
		 * In this mode, we can't do anything more at this moment.
		 * Need to wait for callbacks from panel.
		 */
		return 0;
	}

	dev_info(dev, "probing in normal mode\n"); // REMOVEME
	return nvt_ts_initial_power_on_and_register_inputdev(data);
}

static void nvt_ts_remove(struct i2c_client *client)
{
	struct nvt_ts_data *data = i2c_get_clientdata(client);

	if (data->is_panel_follower) {
		/* No gesture mode on the way out */
		device_wakeup_disable(&client->dev);
		drm_panel_remove_follower(&data->panel_follower);
	}
}

static const struct nvt_ts_i2c_chip_data nvt_nt11205_ts_data = {
	.chip_id = 0x05,
};

static const struct nvt_ts_i2c_chip_data nvt_nt36672a_ts_data = {
	.chip_id = 0x08,
};

static const struct of_device_id nvt_ts_of_match[] = {
	{ .compatible = "novatek,nt11205-ts", .data = &nvt_nt11205_ts_data },
	{ .compatible = "novatek,nt36672a-ts", .data = &nvt_nt36672a_ts_data },
	{ }
};
MODULE_DEVICE_TABLE(of, nvt_ts_of_match);

static const struct i2c_device_id nvt_ts_i2c_id[] = {
	{ .name = "nt11205-ts", .driver_data = (unsigned long)&nvt_nt11205_ts_data },
	{ .name = "nt36672a-ts", .driver_data = (unsigned long)&nvt_nt36672a_ts_data },
	{ }
};
MODULE_DEVICE_TABLE(i2c, nvt_ts_i2c_id);

static struct i2c_driver nvt_ts_driver = {
	.driver = {
		.name	= "novatek-nvt-ts",
		.pm	= pm_sleep_ptr(&nvt_ts_pm_ops),
		.of_match_table = nvt_ts_of_match,
	},
	.probe = nvt_ts_probe,
	.remove = nvt_ts_remove,
	.id_table = nvt_ts_i2c_id,
};

module_i2c_driver(nvt_ts_driver);

MODULE_DESCRIPTION("Novatek NT11205 touchscreen driver");
MODULE_AUTHOR("Hans de Goede <hdegoede@redhat.com>");
MODULE_LICENSE("GPL");
