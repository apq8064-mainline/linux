/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __APQ8064_SLIM_H
#define __APQ8064_SLIM_H

struct snd_soc_component_driver;
struct snd_soc_dai_driver;

#define APQ8064_SLIM_NUM_DAIS	2

extern const struct snd_soc_component_driver apq8064_slim_component;
extern struct snd_soc_dai_driver apq8064_slim_dais[APQ8064_SLIM_NUM_DAIS];

#endif
