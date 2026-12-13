/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef GAOKUN_ATH11K_OF_IRQ_H
#define GAOKUN_ATH11K_OF_IRQ_H
#include "lx_pci.h"
static inline int of_irq_count(struct device_node *node) { (void)node; return 0; }
static inline int of_irq_get(struct device_node *node, int i) { (void)node; (void)i; return -ENODEV; }
#endif
