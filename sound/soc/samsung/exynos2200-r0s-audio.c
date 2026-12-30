// SPDX-License-Identifier: GPL-2.0
//
// Galaxy S22 (r0s) sound card: two CS35L41 amps on ABOX UAIF1, and the
// digital microphones through the VTS serial LIF on UAIF6.
//
// The phone has no codec: the earpiece amp (I2C 0x41, stock's "Left",
// "cs35l40-rcv") and the loudspeaker amp (0x40, "Right", "cs35l40-bot") share
// one DSP_A TDM bus that ABOX clocks, two 32-bit slots at 48 kHz (BCLK
// 3.072 MHz): earpiece on slot 0, loudspeaker on slot 1, and the amps run
// their PLLs from BCLK, as stock's rainbow_prince.c sets them up.
//
// The amps play without Cirrus' speaker protection firmware (it is not
// loaded): the amps' own analog gain stays at its reset value and the
// "SPK"/"RCV" volumes are the amps' digital volumes.
//
// The microphones are PCM device 1: ABOX's own "abox-slif" DAI (the serial
// LIF and its DMIC decimators) is the codec, providing BCLK and the frame
// sync to UAIF6, as stock's DT link uaif6 has it (dsp_a, bitclock-
// inversion, codec vts_s_lif the clock master).

#include <linux/debugfs.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <sound/cs35l41.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

static int r0s_amp_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	unsigned int bclk = params_rate(params) * params_channels(params) *
			    params_physical_width(params);
	struct snd_soc_dai *dai;
	unsigned int slot;
	int i, ret;

	for_each_rtd_codec_dais(rtd, i, dai) {
		/* codec 0 = earpiece (slot 0), codec 1 = loudspeaker (slot 1) */
		slot = i;
		ret = snd_soc_component_set_sysclk(dai->component,
						   CS35L41_CLKID_SCLK, 0, bclk,
						   SND_SOC_CLOCK_IN);
		ret = ret ?: snd_soc_dai_set_sysclk(dai, CS35L41_CLKID_SCLK,
						    bclk, SND_SOC_CLOCK_IN);
		ret = ret ?: snd_soc_dai_set_channel_map(dai, 0, NULL, 1, &slot);
		if (ret) {
			dev_err(rtd->dev, "amp %d clock/slot setup: %d\n", i, ret);
			return ret;
		}
	}
	return 0;
}

/*
 * <card debugfs>/amps: the amps' power, clock, serial port and error state,
 * read only, and only from an amp that is awake (a suspended amp's regmap is
 * cache only). RAW_STATUS3 bit 1 is the PLL locked to BCLK.
 */
static const struct {
	unsigned int reg;
	const char *name;
} r0s_amp_regs[] = {
	{ CS35L41_DEVID, "DEVID" },
	{ CS35L41_REVID, "REVID" },
	{ CS35L41_PWR_CTRL1, "PWR_CTRL1" },
	{ CS35L41_PWR_CTRL2, "PWR_CTRL2" },
	{ CS35L41_PWR_CTRL3, "PWR_CTRL3" },
	{ CS35L41_PLL_CLK_CTRL, "PLL_CLK_CTRL" },
	{ CS35L41_GLOBAL_CLK_CTRL, "GLOBAL_CLK_CTRL" },
	{ CS35L41_SP_ENABLES, "SP_ENABLES" },
	{ CS35L41_SP_RATE_CTRL, "SP_RATE_CTRL" },
	{ CS35L41_SP_FORMAT, "SP_FORMAT" },
	{ CS35L41_SP_FRAME_RX_SLOT, "SP_FRAME_RX_SLOT" },
	{ CS35L41_SP_RX_WL, "SP_RX_WL" },
	{ CS35L41_DAC_PCM1_SRC, "DAC_PCM1_SRC" },
	{ CS35L41_AMP_DIG_VOL_CTRL, "AMP_DIG_VOL_CTRL" },
	{ CS35L41_AMP_GAIN_CTRL, "AMP_GAIN_CTRL" },
	{ CS35L41_IRQ1_STATUS1, "IRQ1_STATUS1" },
	{ CS35L41_IRQ1_RAW_STATUS1, "IRQ1_RAW_STATUS1" },
	{ CS35L41_IRQ1_RAW_STATUS3, "IRQ1_RAW_STATUS3" },
};

static int r0s_amps_show(struct seq_file *m, void *unused)
{
	struct snd_soc_card *card = m->private;
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dai *dai;
	unsigned int val;
	int i, j, ret;

	rtd = snd_soc_get_pcm_runtime(card, &card->dai_link[0]);
	if (!rtd)
		return -ENODEV;
	for_each_rtd_codec_dais(rtd, i, dai) {
		struct snd_soc_component *c = dai->component;
		struct regmap *map = dev_get_regmap(c->dev, NULL);

		seq_printf(m, "%s (%s):", c->name_prefix ?: "?", dev_name(c->dev));
		if (!map || pm_runtime_get_if_active(c->dev) <= 0) {
			seq_puts(m, " suspended, not read\n");
			continue;
		}
		for (j = 0; j < ARRAY_SIZE(r0s_amp_regs); j++) {
			ret = regmap_read(map, r0s_amp_regs[j].reg, &val);
			if (ret)
				seq_printf(m, " %s=err%d", r0s_amp_regs[j].name, ret);
			else
				seq_printf(m, " %s=%08x", r0s_amp_regs[j].name, val);
		}
		seq_putc(m, '\n');
		pm_runtime_put_autosuspend(c->dev);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(r0s_amps);

static const struct snd_soc_ops r0s_amp_ops = {
	.hw_params = r0s_amp_hw_params,
};

SND_SOC_DAILINK_DEFS(speaker,
	DAILINK_COMP_ARRAY(COMP_CPU("abox-uaif1")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "cs35l41-pcm"),
			   COMP_CODEC(NULL, "cs35l41-pcm")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(mic,
	DAILINK_COMP_ARRAY(COMP_CPU("abox-uaif6")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "abox-slif")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link r0s_dai_links[] = {
	{
		.name = "Speaker",
		.stream_name = "Speaker",
		/* stock: format = "dsp_a", no inversion; ABOX provides the clocks */
		.dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.playback_only = 1,
		.ops = &r0s_amp_ops,
		SND_SOC_DAILINK_REG(speaker),
	},
	{
		.name = "Mic",
		.stream_name = "Mic",
		/* stock: format = "dsp_a", bitclock-inversion; the LIF provides the clocks */
		.dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_IB_NF |
			   SND_SOC_DAIFMT_CBP_CFP,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(mic),
	},
};

static struct snd_soc_card r0s_card = {
	.name = "S22",
	.owner = THIS_MODULE,
	.dai_link = r0s_dai_links,
	.num_links = ARRAY_SIZE(r0s_dai_links),
};

static void r0s_put_link_nodes(struct snd_soc_dai_link *link)
{
	int i;

	of_node_put(link->cpus->of_node);
	link->cpus->of_node = NULL;
	link->platforms->of_node = NULL;
	for (i = 0; i < link->num_codecs; i++) {
		of_node_put(link->codecs[i].of_node);
		link->codecs[i].of_node = NULL;
	}
}

static void r0s_put_nodes(void *data)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(r0s_dai_links); i++)
		r0s_put_link_nodes(&r0s_dai_links[i]);
}

static int r0s_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_link *spk = &r0s_dai_links[0];
	struct snd_soc_dai_link *mic = &r0s_dai_links[1];
	struct device_node *np;
	int i, ret;

	np = of_parse_phandle(dev->of_node, "samsung,audio-cpu", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "missing samsung,audio-cpu\n");
	spk->cpus->of_node = np;
	spk->platforms->of_node = np;
	/* the mic link is all ABOX's: one reference each for its ends */
	mic->cpus->of_node = of_node_get(np);
	mic->codecs[0].of_node = of_node_get(np);
	mic->platforms->of_node = np;
	for (i = 0; i < spk->num_codecs; i++) {
		np = of_parse_phandle(dev->of_node, "samsung,speaker-amps", i);
		if (!np) {
			r0s_put_nodes(NULL);
			return dev_err_probe(dev, -EINVAL,
					     "missing samsung,speaker-amps %d\n",
					     i);
		}
		spk->codecs[i].of_node = np;
	}

	r0s_card.dev = dev;
	ret = devm_add_action_or_reset(dev, r0s_put_nodes, NULL);
	if (ret)
		return ret;
	ret = devm_snd_soc_register_card(dev, &r0s_card);
	if (ret)
		return ret;
	debugfs_create_file("amps", 0400, r0s_card.debugfs_card_root, &r0s_card,
			    &r0s_amps_fops);
	return 0;
}

static const struct of_device_id r0s_audio_of_match[] = {
	{ .compatible = "samsung,r0s-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, r0s_audio_of_match);

static struct platform_driver r0s_audio_driver = {
	.driver = {
		.name = "r0s-audio",
		.of_match_table = r0s_audio_of_match,
	},
	.probe = r0s_audio_probe,
};
module_platform_driver(r0s_audio_driver);

MODULE_DESCRIPTION("Galaxy S22 sound card (CS35L41 amps and the DMICs on ABOX)");
MODULE_LICENSE("GPL");
