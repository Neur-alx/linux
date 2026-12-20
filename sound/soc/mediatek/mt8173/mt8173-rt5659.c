// SPDX-License-Identifier: GPL-2.0
/*
 * mt8173-rt5659.c  --  MT8173/MT8176 machine driver with RT5659 + TFA9891
 */

#include <linux/module.h>
#include <sound/soc.h>
#include <sound/jack.h>
#include "../../codecs/rt5659.h"

static const struct snd_soc_dapm_widget mt8173_rt5659_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_MIC("Int Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
};

static const struct snd_soc_dapm_route mt8173_rt5659_routes[] = {
	{"Speaker", NULL, "Left OUT"},
	{"Speaker", NULL, "Right OUT"},
	{"Headphone", NULL, "HPOL"},
	{"Headphone", NULL, "HPOR"},
	{"IN3P", NULL, "Int Mic"},
	{"IN3N", NULL, "Int Mic"},
	{"Int Mic", NULL, "MICBIAS2"},
	{"IN1P", NULL, "Headset Mic"},
	{"IN1N", NULL, "Headset Mic"},
};

static const struct snd_kcontrol_new mt8173_rt5659_controls[] = {
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Int Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

static struct snd_soc_jack_pin mt8173_rt5659_jack_pins[] = {
	{
		.pin	= "Headphone",
		.mask	= SND_JACK_HEADPHONE,
	},
	{
		.pin	= "Headset Mic",
		.mask	= SND_JACK_MICROPHONE,
	},
};

static struct snd_soc_jack mt8173_rt5659_jack;

static int mt8173_rt5659_set_clks(struct snd_soc_dai *codec_dai,
				  unsigned int rate)
{
	unsigned int mclk_clock = rate * 256;
	unsigned int sysclk = rate * 512;
	int ret;

	ret = snd_soc_dai_set_pll(codec_dai, 0, RT5659_PLL1_S_MCLK,
				  mclk_clock, sysclk);
	if (ret)
		return ret;

	return snd_soc_dai_set_sysclk(codec_dai, RT5659_SCLK_S_PLL1,
				      sysclk, SND_SOC_CLOCK_IN);
}

static int mt8173_rt5659_hw_params(struct snd_pcm_substream *substream,
				   struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai;
	int i, ret;

	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		ret = mt8173_rt5659_set_clks(codec_dai, params_rate(params));
		if (ret)
			return ret;
	}
	return 0;
}

static int mt8173_rt5659_fe_startup(struct snd_pcm_substream *substream)
{
	/* Lock FE links to 48 kHz so rt5659 sysclk always matches aif3/TFA9891 */
	return snd_pcm_hw_constraint_minmax(substream->runtime,
					    SNDRV_PCM_HW_PARAM_RATE,
					    48000, 48000);
}

static const struct snd_soc_ops mt8173_rt5659_fe_ops = {
	.startup = mt8173_rt5659_fe_startup,
};

static int mt8173_rt5659_spk_hw_params(struct snd_pcm_substream *substream,
				       struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return mt8173_rt5659_set_clks(cpu_dai, params_rate(params));
}

static const struct snd_soc_ops mt8173_rt5659_spk_ops = {
	.hw_params = mt8173_rt5659_spk_hw_params,
};

static const struct snd_soc_ops mt8173_rt5659_ops = {
	.hw_params = mt8173_rt5659_hw_params,
};

static int mt8173_rt5659_init(struct snd_soc_pcm_runtime *runtime)
{
	struct snd_soc_card *card = runtime->card;
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(runtime, 0);
	struct snd_soc_component *component = codec_dai->component;
	int ret;

	/* Switch RT5659 I2S3 port from GPIO mode to I2S3 for TFA9891 amps */
	snd_soc_component_update_bits(component, RT5659_GPIO_CTRL_2,
				      0x8000, 0x8000);

	ret = mt8173_rt5659_set_clks(codec_dai, 48000);
	if (ret)
		return ret;

	ret = snd_soc_card_jack_new_pins(card, "Headset Jack",
					 SND_JACK_HEADSET |
					 SND_JACK_BTN_0 | SND_JACK_BTN_1 |
					 SND_JACK_BTN_2 | SND_JACK_BTN_3,
					 &mt8173_rt5659_jack,
					 mt8173_rt5659_jack_pins,
					 ARRAY_SIZE(mt8173_rt5659_jack_pins));
	if (ret) {
		dev_err(card->dev, "Can't create Headset Jack: %d\n", ret);
		return ret;
	}

	return rt5659_set_jack_detect(component, &mt8173_rt5659_jack);
}

static const struct snd_soc_pcm_stream mt8173_rt5659_spk_params = {
	.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	.rate_min	= 48000,
	.rate_max	= 48000,
	.channels_min	= 2,
	.channels_max	= 2,
};

enum {
	DAI_LINK_PLAYBACK,
	DAI_LINK_CAPTURE,
	DAI_LINK_CODEC_I2S,
	DAI_LINK_SPEAKER,
};

SND_SOC_DAILINK_DEFS(playback,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture,
	DAILINK_COMP_ARRAY(COMP_CPU("VUL")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(codec,
	DAILINK_COMP_ARRAY(COMP_CPU("I2S")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "rt5659-aif1"),
			   COMP_CODEC(NULL, "rt5659-aif2")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(speaker,
	DAILINK_COMP_ARRAY(COMP_CPU("rt5659-aif3")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "tfa989x-hifi"),
			   COMP_CODEC(NULL, "tfa989x-hifi")));

static struct snd_soc_dai_link mt8173_rt5659_dais[] = {
	[DAI_LINK_PLAYBACK] = {
		.name = "rt5659 Playback",
		.stream_name = "rt5659 Playback",
		.trigger = {SND_SOC_DPCM_TRIGGER_POST, SND_SOC_DPCM_TRIGGER_POST},
		.dynamic = 1,
		.playback_only = 1,
		.ops = &mt8173_rt5659_fe_ops,
		SND_SOC_DAILINK_REG(playback),
	},
	[DAI_LINK_CAPTURE] = {
		.name = "rt5659 Capture",
		.stream_name = "rt5659 Capture",
		.trigger = {SND_SOC_DPCM_TRIGGER_POST, SND_SOC_DPCM_TRIGGER_POST},
		.dynamic = 1,
		.capture_only = 1,
		.ops = &mt8173_rt5659_fe_ops,
		SND_SOC_DAILINK_REG(capture),
	},
	[DAI_LINK_CODEC_I2S] = {
		.name = "Codec",
		.no_pcm = 1,
		.init = mt8173_rt5659_init,
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.ops = &mt8173_rt5659_ops,
		.ignore_pmdown_time = 1,
		SND_SOC_DAILINK_REG(codec),
	},
	[DAI_LINK_SPEAKER] = {
		.name = "Speaker",
		.stream_name = "Speaker",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.c2c_params = &mt8173_rt5659_spk_params,
		.num_c2c_params = 1,
		.ops = &mt8173_rt5659_spk_ops,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(speaker),
	},
};

static struct snd_soc_card mt8173_rt5659_card = {
	.name = "mtk-rt5659",
	.owner = THIS_MODULE,
	.dai_link = mt8173_rt5659_dais,
	.num_links = ARRAY_SIZE(mt8173_rt5659_dais),
	.controls = mt8173_rt5659_controls,
	.num_controls = ARRAY_SIZE(mt8173_rt5659_controls),
	.dapm_widgets = mt8173_rt5659_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt8173_rt5659_widgets),
	.dapm_routes = mt8173_rt5659_routes,
	.num_dapm_routes = ARRAY_SIZE(mt8173_rt5659_routes),
};

static int mt8173_rt5659_dev_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &mt8173_rt5659_card;
	struct device_node *platform_node, *rt5659_node, *spk_l, *spk_r;
	struct snd_soc_dai_link *dai_link;
	int i, ret;

	platform_node = of_parse_phandle(pdev->dev.of_node,
					 "mediatek,platform", 0);
	if (!platform_node)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "Property 'platform' missing or invalid\n");

	rt5659_node = of_parse_phandle(pdev->dev.of_node,
				       "mediatek,audio-codec", 0);
	spk_l = of_parse_phandle(pdev->dev.of_node,
				 "mediatek,audio-codec", 1);
	spk_r = of_parse_phandle(pdev->dev.of_node,
				 "mediatek,audio-codec", 2);
	if (!rt5659_node || !spk_l || !spk_r) {
		ret = dev_err_probe(&pdev->dev, -EINVAL,
				    "Property 'audio-codec' missing or invalid\n");
		goto put_nodes;
	}

	for_each_card_prelinks(card, i, dai_link) {
		if (dai_link->c2c_params || !dai_link->num_platforms ||
		    dai_link->platforms->name)
			continue;
		dai_link->platforms->of_node = platform_node;
	}

	mt8173_rt5659_dais[DAI_LINK_CODEC_I2S].codecs[0].of_node = rt5659_node;
	mt8173_rt5659_dais[DAI_LINK_CODEC_I2S].codecs[1].of_node = rt5659_node;
	mt8173_rt5659_dais[DAI_LINK_SPEAKER].cpus[0].of_node = rt5659_node;
	mt8173_rt5659_dais[DAI_LINK_SPEAKER].codecs[0].of_node = spk_l;
	mt8173_rt5659_dais[DAI_LINK_SPEAKER].codecs[1].of_node = spk_r;

	card->dev = &pdev->dev;
	ret = devm_snd_soc_register_card(&pdev->dev, card);

put_nodes:
	of_node_put(spk_r);
	of_node_put(spk_l);
	of_node_put(rt5659_node);
	of_node_put(platform_node);
	return ret;
}

static const struct of_device_id mt8173_rt5659_dt_match[] = {
	{ .compatible = "mediatek,mt8173-rt5659", },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8173_rt5659_dt_match);

static struct platform_driver mt8173_rt5659_driver = {
	.driver = {
		.name = "mtk-rt5659",
		.of_match_table = mt8173_rt5659_dt_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = mt8173_rt5659_dev_probe,
};
module_platform_driver(mt8173_rt5659_driver);

MODULE_DESCRIPTION("MT8173/MT8176 RT5659 + TFA9891 SoC machine driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:mtk-rt5659");
