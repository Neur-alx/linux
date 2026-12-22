// SPDX-License-Identifier: GPL-2.0
/*
 * mt8173-cappu.c -- sound card of the Xiaomi Mi Pad 3 (cappu)
 *
 * MT8173 AFE, a Realtek RT5659 codec and two NXP TFA9891 speaker amplifiers,
 * wired as in the stock 3.18 machine driver (mt_soc_audio_8173/mt8173_evb.c):
 *
 *   SoC I2S1 out, MCK = 256 fs  --> RT5659 AIF1    playback, SoC is clock provider
 *   SoC I2S2 in                 <-- RT5659 AIF2    capture, SoC is clock provider
 *   RT5659 AIF3, clock provider --> TFA9891 left (0x34) and right (0x37)
 *
 * The amplifiers do not hang off the SoC. The codec forwards the playback
 * stream to them through its third interface, so that link is a
 * codec-to-codec one, fixed at 48 kHz stereo S16 as in the stock driver.
 *
 * PCM devices: 0 is capture (VUL), 1 is playback (DL1). The order is not an
 * accident: the generic Android audio HAL takes card 0, device 0 for the
 * built-in microphone and cannot be told otherwise, while the device of the
 * speaker can be named in the audio policy file.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/rt5659.h>
#include <sound/soc.h>

#include "../../codecs/rt5659.h"

#define CAPPU_RATE	48000
#define CAPPU_MCLK	(CAPPU_RATE * 256)	/* 12.288 MHz from the I2S1 MCK pin */

/* "STO2 ADC Capture Volume": 0.375 dB steps, 0 dB at 0x2f, up to +30 dB at 0x7f */
#define CAPPU_STO2_ADC_VOL_0DB	0x2f

/* "DAC1 Playback Volume": 0.375 dB steps, 0 dB at 175; 143 is -12 dB */
#define CAPPU_DAC1_VOL_MAX	143

/*
 * Off until user space turns it on: the amplifiers run with their DSP
 * bypassed, that is without the speaker protection the stock firmware
 * provides. Whoever enables them is expected to have set the levels first.
 */
static const struct snd_kcontrol_new cappu_spk_amp_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_widget cappu_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_MIC("Int Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_SWITCH("Speaker Amp", SND_SOC_NOPM, 0, 0,
			    &cappu_spk_amp_switch),
};

static const struct snd_soc_dapm_route cappu_routes[] = {
	/* TFA9891 outputs */
	{"Speaker Amp", "Switch", "Left Spk OUT"},
	{"Speaker Amp", "Switch", "Right Spk OUT"},
	{"Speaker", NULL, "Speaker Amp"},

	/*
	 * The way the stock driver feeds AIF3: the stereo DAC mix goes through
	 * the PDM modulator and is looped back into the "stereo 2" ADC filter
	 * (its "Stereo2 ADC MIX" switch on a dummy register, rt5659.c of the
	 * vendor tree). Mainline has both ends but not the connection. Select
	 * with "IF3 ADC Mux" = "Stereo2_ADC_L/R"; "DAC_REF" is the alternative
	 * mainline already routes.
	 */
	{"Stereo2 ADC LR", NULL, "PDM L Playback"},
	{"Stereo2 ADC LR", NULL, "PDM R Playback"},
	{"Stereo2 ADC LR", NULL, "ADC Stereo2 Filter"},

	{"Headphone", NULL, "HPOL"},
	{"Headphone", NULL, "HPOR"},

	/* built-in microphone: IN3 with MICBIAS2; headset microphone: IN1 with MICBIAS1 */
	{"IN3P", NULL, "Int Mic"},
	{"IN3N", NULL, "Int Mic"},
	{"IN3P", NULL, "LDO2"},
	{"IN3P", NULL, "MICBIAS2"},
	{"IN1P", NULL, "Headset Mic"},
	{"IN1N", NULL, "Headset Mic"},
	{"IN1P", NULL, "LDO2"},
	{"IN1P", NULL, "MICBIAS1"},
};

static const struct snd_kcontrol_new cappu_controls[] = {
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Int Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

static struct snd_soc_jack cappu_jack;

/* headphones in: the speakers go quiet (nothing in user space switches routes yet) */
static struct snd_soc_jack_pin cappu_jack_pins[] = {
	{
		.pin	= "Headphone",
		.mask	= SND_JACK_HEADPHONE,
	},
	{
		.pin	= "Headset Mic",
		.mask	= SND_JACK_MICROPHONE,
	},
	{
		.pin	= "Speaker",
		.mask	= SND_JACK_HEADPHONE,
		.invert	= 1,
	},
};

/* everything behind the AFE runs at one rate: there is no rate converter on the way */
static int cappu_fe_startup(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	ret = snd_pcm_hw_constraint_single(runtime, SNDRV_PCM_HW_PARAM_RATE,
					   CAPPU_RATE);
	if (ret < 0)
		return ret;

	ret = snd_pcm_hw_constraint_single(runtime, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
	if (ret < 0)
		return ret;

	return 0;
}

static const struct snd_soc_ops cappu_fe_ops = {
	.startup = cappu_fe_startup,
};

static int cappu_codec_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai;
	int i, ret;

	/* the AFE puts 256 fs on the MCK pin (mt8173_afe_i2s_prepare) */
	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		ret = snd_soc_dai_set_sysclk(codec_dai, RT5659_SCLK_S_MCLK,
					     params_rate(params) * 256,
					     SND_SOC_CLOCK_IN);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct snd_soc_ops cappu_codec_ops = {
	.hw_params = cappu_codec_hw_params,
};

static int cappu_codec_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_card *card = rtd->card;
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_soc_component *component = codec_dai->component;
	u32 jd_src = RT5659_JD_NULL;
	int ret;

	/*
	 * Board settings the stock codec driver hard-codes (vendor rt5659.c):
	 * in rt5659_probe() "choose gpio function as I2S for I2S3 port" and,
	 * under "for I2S3(NXP)", three writes nothing else documents; ASRC_8
	 * comes from its init_list[]. Mainline has no control for any of them.
	 */
	snd_soc_component_update_bits(component, RT5659_GPIO_CTRL_2, 0x8000, 0x8000);
	snd_soc_component_update_bits(component, RT5659_MONO_ADC_MIXER,
				      RT5659_STO2_ADC_SRC_MASK,
				      RT5659_STO2_ADC_SRC_MASK);
	snd_soc_component_write(component, RT5659_TEST_MODE_CTRL_1, 0x1002);
	snd_soc_component_update_bits(component, RT5659_DUMMY_3, 0x0040, 0x0040);
	snd_soc_component_write(component, RT5659_ASRC_8, 0x0120);

	/*
	 * The codec-to-codec link runs the hw_params of AIF3 from DAPM, and
	 * that needs the system clock rate to be known.
	 */
	ret = snd_soc_dai_set_sysclk(codec_dai, RT5659_SCLK_S_MCLK, CAPPU_MCLK,
				     SND_SOC_CLOCK_IN);
	if (ret)
		return ret;

	/*
	 * No gain on the way to the amplifiers. (The 12 dB steps of "STO2 ADC
	 * Boost Gain Volume" cannot be limited to nothing this way; they are 0
	 * after reset and have to stay there.)
	 */
	ret = snd_soc_limit_volume(card, "STO2 ADC Capture Volume",
				   CAPPU_STO2_ADC_VOL_0DB);
	if (ret)
		dev_warn(card->dev, "STO2 ADC Capture Volume not limited: %d\n", ret);

	/*
	 * The route that carries sound on this kernel is the other one, "IF3
	 * ADC Mux" = "DAC_REF" (2026-11-26: a 1 kHz tone at -40 dBFS arrives at
	 * the built-in microphone at -42 dBFS over it, and not at all over the
	 * stock PDM loopback above). "DAC1 Playback Volume" sits before the
	 * tap: 32 steps less measured 11.9 dB less at the microphone, twice.
	 * It is the only thing between a full-scale sample and amplifiers that
	 * run without their protection, so it gets a ceiling here that user
	 * space cannot lift: 12 dB below full scale.
	 */
	ret = snd_soc_limit_volume(card, "DAC1 Playback Volume",
				   CAPPU_DAC1_VOL_MAX);
	if (ret)
		dev_warn(card->dev, "DAC1 Playback Volume not limited: %d\n", ret);

	ret = snd_soc_card_jack_new_pins(card, "Headset Jack",
					 SND_JACK_HEADSET |
					 SND_JACK_BTN_0 | SND_JACK_BTN_1 |
					 SND_JACK_BTN_2 | SND_JACK_BTN_3,
					 &cappu_jack, cappu_jack_pins,
					 ARRAY_SIZE(cappu_jack_pins));
	if (ret) {
		dev_err(card->dev, "Can't new Headset Jack %d\n", ret);
		return ret;
	}

	/*
	 * The codec only sets up its jack detection work for JD3; handing it
	 * a jack in any other case would queue work that was never
	 * initialised.
	 */
	of_property_read_u32(component->dev->of_node, "realtek,jd-src", &jd_src);
	if (jd_src != RT5659_JD3) {
		dev_warn(card->dev, "no realtek,jd-src = <1>: no jack detection\n");
		return 0;
	}

	return rt5659_set_jack_detect(component, &cappu_jack);
}

/* as nxp_tfa98xx_params in the stock machine driver */
static const struct snd_soc_pcm_stream cappu_amp_params = {
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rate_min = CAPPU_RATE,
	.rate_max = CAPPU_RATE,
	.channels_min = 2,
	.channels_max = 2,
};

enum {
	DAI_LINK_CAPTURE,
	DAI_LINK_PLAYBACK,
	DAI_LINK_CODEC_I2S,
	DAI_LINK_SPK_AMP,
};

SND_SOC_DAILINK_DEFS(capture,
	DAILINK_COMP_ARRAY(COMP_CPU("VUL")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(playback,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(codec,
	DAILINK_COMP_ARRAY(COMP_CPU("I2S")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "rt5659-aif1"),	/* playback */
			   COMP_CODEC(NULL, "rt5659-aif2")),	/* capture */
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEF(spk_amp_cpus,
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "rt5659-aif3")));
SND_SOC_DAILINK_DEF(spk_amp_codecs,
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "tfa989x-hifi"),	/* left */
			   COMP_CODEC(NULL, "tfa989x-hifi")));	/* right */

static struct snd_soc_dai_link cappu_dais[] = {
	/* Front End DAI links */
	[DAI_LINK_CAPTURE] = {
		.name = "Capture",
		.stream_name = "Capture",
		.trigger = {SND_SOC_DPCM_TRIGGER_POST, SND_SOC_DPCM_TRIGGER_POST},
		.dynamic = 1,
		.capture_only = 1,
		.ops = &cappu_fe_ops,
		SND_SOC_DAILINK_REG(capture),
	},
	[DAI_LINK_PLAYBACK] = {
		.name = "Playback",
		.stream_name = "Playback",
		.trigger = {SND_SOC_DPCM_TRIGGER_POST, SND_SOC_DPCM_TRIGGER_POST},
		.dynamic = 1,
		.playback_only = 1,
		.ops = &cappu_fe_ops,
		SND_SOC_DAILINK_REG(playback),
	},
	/* Back End DAI link */
	[DAI_LINK_CODEC_I2S] = {
		.name = "Codec",
		.no_pcm = 1,
		.init = cappu_codec_init,
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.ops = &cappu_codec_ops,
		.ignore_pmdown_time = 1,
		SND_SOC_DAILINK_REG(codec),
	},
	/*
	 * RT5659 AIF3 -> TFA9891 x2. The format is given from the amplifiers'
	 * point of view (clock consumers); the core flips it for the "CPU" end,
	 * which makes AIF3 the clock provider.
	 */
	[DAI_LINK_SPK_AMP] = {
		.name = "Speaker Amps",
		.stream_name = "Speaker Amps",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.c2c_params = &cappu_amp_params,
		.num_c2c_params = 1,
		SND_SOC_DAILINK_REG(spk_amp_cpus, spk_amp_codecs),
	},
};

static struct snd_soc_codec_conf cappu_codec_conf[] = {
	{
		.name_prefix = "Left Spk",
	},
	{
		.name_prefix = "Right Spk",
	},
};

static struct snd_soc_card cappu_card = {
	.name = "cappu",
	.owner = THIS_MODULE,
	.dai_link = cappu_dais,
	.num_links = ARRAY_SIZE(cappu_dais),
	.codec_conf = cappu_codec_conf,
	.num_configs = ARRAY_SIZE(cappu_codec_conf),
	.controls = cappu_controls,
	.num_controls = ARRAY_SIZE(cappu_controls),
	.dapm_widgets = cappu_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cappu_widgets),
	.dapm_routes = cappu_routes,
	.num_dapm_routes = ARRAY_SIZE(cappu_routes),
	.fully_routed = true,
};

static void cappu_put_nodes(void *data)
{
	struct device_node **nodes = data;
	int i;

	for (i = 0; i < 4; i++)
		of_node_put(nodes[i]);
}

static int cappu_dev_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &cappu_card;
	struct device *dev = &pdev->dev;
	struct device_node **nodes;
	struct device_node *platform_node, *codec_node, *amp_node[2];
	int ret;

	nodes = devm_kcalloc(dev, 4, sizeof(*nodes), GFP_KERNEL);
	if (!nodes)
		return -ENOMEM;

	nodes[0] = of_parse_phandle(dev->of_node, "mediatek,platform", 0);
	nodes[1] = of_parse_phandle(dev->of_node, "mediatek,audio-codec", 0);
	nodes[2] = of_parse_phandle(dev->of_node, "mediatek,speaker-amps", 0);
	nodes[3] = of_parse_phandle(dev->of_node, "mediatek,speaker-amps", 1);
	ret = devm_add_action_or_reset(dev, cappu_put_nodes, nodes);
	if (ret)
		return ret;

	platform_node = nodes[0];
	codec_node = nodes[1];
	amp_node[0] = nodes[2];
	amp_node[1] = nodes[3];
	if (!platform_node || !codec_node || !amp_node[0] || !amp_node[1])
		return dev_err_probe(dev, -EINVAL,
				     "mediatek,platform, mediatek,audio-codec or mediatek,speaker-amps missing or invalid\n");

	cappu_dais[DAI_LINK_CAPTURE].platforms->of_node = platform_node;
	cappu_dais[DAI_LINK_PLAYBACK].platforms->of_node = platform_node;
	cappu_dais[DAI_LINK_CODEC_I2S].platforms->of_node = platform_node;

	cappu_dais[DAI_LINK_CODEC_I2S].codecs[0].of_node = codec_node;
	cappu_dais[DAI_LINK_CODEC_I2S].codecs[1].of_node = codec_node;

	cappu_dais[DAI_LINK_SPK_AMP].cpus[0].of_node = codec_node;
	cappu_dais[DAI_LINK_SPK_AMP].codecs[0].of_node = amp_node[0];
	cappu_dais[DAI_LINK_SPK_AMP].codecs[1].of_node = amp_node[1];

	cappu_codec_conf[0].dlc.of_node = amp_node[0];
	cappu_codec_conf[1].dlc.of_node = amp_node[1];

	card->dev = dev;

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id cappu_dt_match[] = {
	{ .compatible = "xiaomi,cappu-sound", },
	{ }
};
MODULE_DEVICE_TABLE(of, cappu_dt_match);

static struct platform_driver cappu_driver = {
	.driver = {
		   .name = "mt8173-cappu",
		   .of_match_table = cappu_dt_match,
		   .pm = &snd_soc_pm_ops,
	},
	.probe = cappu_dev_probe,
};

module_platform_driver(cappu_driver);

MODULE_DESCRIPTION("Xiaomi Mi Pad 3 (cappu) sound card: MT8173 AFE, RT5659, TFA9891");
MODULE_LICENSE("GPL");
