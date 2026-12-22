// SPDX-License-Identifier: GPL-2.0-only
/*
 * ASoC machine driver for the Samsung Galaxy Watch FE (lucky7, SM-R861):
 * Exynos5515 ABOX UAIF0 (I2S, ABOX is clock provider) <-> AUD9001X codec
 * of the S2MPW03 PMIC, driving the speaker and two digital microphones.
 *
 * Replaces Samsung's generic s5e5515_sound.c, which builds its DAI links
 * from the board DTBO and relies on the ABOX DSP firmware and topology.
 *
 * Copyright (c) 2026 Vicy-DE <maier_victor@web.de>
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <sound/soc.h>
#include <sound/soc-dapm.h>

static bool dummy_codec;
module_param(dummy_codec, bool, 0644);
MODULE_PARM_DESC(dummy_codec, "Debug: use a dummy codec instead of AUD9001X (tests the ABOX path alone; takes effect on driver rebind)");

static const struct snd_soc_dapm_widget lucky7_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Sub Mic", NULL),
};

static const struct snd_soc_dapm_route lucky7_routes[] = {
	{ "Speaker", NULL, "SPKOUTLN" },
	{ "IN1L", NULL, "Main Mic" },
	{ "IN2L", NULL, "Sub Mic" },
};

static int lucky7_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct snd_soc_dai_link_component *dlc;
	struct snd_soc_dai_link *link;
	struct snd_soc_card *card;
	int ret;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	link = devm_kzalloc(dev, sizeof(*link), GFP_KERNEL);
	/* cpu, codec, platform */
	dlc = devm_kcalloc(dev, 3, sizeof(*dlc), GFP_KERNEL);
	if (!card || !link || !dlc)
		return -ENOMEM;

	card->dev = dev;
	card->owner = THIS_MODULE;
	card->driver_name = "lucky7";
	card->name = "lucky7";
	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return ret;

	dlc[0].of_node = of_parse_phandle(np, "samsung,audio-cpu", 0);
	if (!dlc[0].of_node)
		return dev_err_probe(dev, -EINVAL,
				     "missing samsung,audio-cpu\n");
	dlc[2].of_node = dlc[0].of_node;

	link->name = "Primary";
	link->stream_name = "Primary";
	link->cpus = &dlc[0];
	link->num_cpus = 1;
	link->platforms = &dlc[2];
	link->num_platforms = 1;
	/* I2S, nothing inverted, like uaif0 in the stock device tree */
	link->dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			SND_SOC_DAIFMT_CBC_CFC;

	if (dummy_codec) {
		dev_warn(dev, "using a dummy codec, the speaker stays silent\n");
		link->codecs = &snd_soc_dummy_dlc;
		link->num_codecs = 1;
	} else {
		dlc[1].of_node = of_parse_phandle(np, "samsung,audio-codec", 0);
		if (!dlc[1].of_node) {
			of_node_put(dlc[0].of_node);
			return dev_err_probe(dev, -EINVAL,
					     "missing samsung,audio-codec\n");
		}
		dlc[1].dai_name = "aud9001x-aif";
		link->codecs = &dlc[1];
		link->num_codecs = 1;

		card->dapm_widgets = lucky7_widgets;
		card->num_dapm_widgets = ARRAY_SIZE(lucky7_widgets);
		card->dapm_routes = lucky7_routes;
		card->num_dapm_routes = ARRAY_SIZE(lucky7_routes);
		/*
		 * No pin switches on purpose: PulseAudio's generic
		 * "analog-output" path switches a control named "Speaker"
		 * off. Everything needed is on by default.
		 */
	}

	card->dai_link = link;
	card->num_links = 1;

	platform_set_drvdata(pdev, card);

	ret = devm_snd_soc_register_card(dev, card);
	if (ret) {
		of_node_put(dlc[0].of_node);
		of_node_put(dlc[1].of_node);
		return dev_err_probe(dev, ret, "failed to register card\n");
	}

	return 0;
}

static const struct of_device_id lucky7_of_match[] = {
	{ .compatible = "samsung,lucky7-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, lucky7_of_match);

static struct platform_driver lucky7_driver = {
	.driver = {
		.name = "lucky7-audio",
		.of_match_table = lucky7_of_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = lucky7_probe,
};
module_platform_driver(lucky7_driver);

MODULE_DESCRIPTION("ASoC machine driver for the Samsung Galaxy Watch FE");
MODULE_AUTHOR("Vicy-DE <maier_victor@web.de>");
MODULE_LICENSE("GPL");
